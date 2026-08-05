//
// Xiaomi MIoT serial protocol - module (WiFi side) implementation
//
// The device MCU is the master. It polls us with "get_down\r" at roughly 5 Hz
// and we answer with exactly one CR-terminated ASCII line. 115200 8N1.
// Every unsolicited line the MCU sends must be acknowledged with "ok\r" -
// an unacked properties_changed is retransmitted in a hot loop
// (354 retransmissions in 6 seconds observed on real hardware).
//
// Dreame renames Xiaomi's MIIO_ prefix to DMIO_, so both spellings are accepted.
//

#include "../obk_config.h"
#if ENABLE_DRIVER_MIOTMCU

#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
#include "../quicktick.h"
// Commands register, execution API and cmd tokenizer
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
#include "../mqtt/new_mqtt.h"
#include "drv_miotMCU.h"
#include "drv_uart.h"
#include "drv_ntp.h"

// How many siid/piid -> channel mappings we can hold. MIoT allows 64 params
// per command, but our line buffer caps us long before that.
#define MIOTMCU_MAX_PROPS		16
// Tokens in one parsed line. A get_properties result is at most 4 tokens per
// property, so this only has to cover MIOTMCU_MAX_PROPS * 4 with headroom.
#define MIOTMCU_MAX_TOKENS		72

// Longest line we will reassemble. Most MIoT lines are short
// ("down set_properties 3 2 0"), but the schedule property is a single string
// holding every record concatenated, and writing it is one long line:
// "down set_properties 3 6 \"<10 hex chars per schedule>\"". At 128 bytes that
// capped us at ~10 schedules -- our limit, not the device's. MIoT allows 512
// per command, so use that.
#define MIOTMCU_LINE_SIZE		512
// UART ring buffer. Sized for the retransmission storm: ~60 lines/s of ~40
// bytes is ~2.4 kB/s, and we drain at 40 Hz, so 1024 is very comfortable.
#define MIOTMCU_RX_BUFFER_SIZE	1024

// MIoT is fixed at 115200 8N1. Kept as a variable for readability only -
// note that on BL602 HAL_UART_Init opens the fd once, so this cannot be
// changed at runtime.
static int g_baudRate = 115200;

// Line reassembly state, owned by MiotMCU_RunFrame
static char g_line[MIOTMCU_LINE_SIZE];
static int g_lineLen = 0;
// Set when a line exceeded the buffer; we then skip bytes until the next CR
static bool g_bLineOverflow = false;

// One pending "down ..." payload, sent on the next get_down poll. The MCU
// keeps only one request in flight, so a single slot is enough for now.
static char g_pendingDown[MIOTMCU_LINE_SIZE];
static bool g_bHasPendingDown = false;

// Counters, handy while reverse engineering
static int g_stat_linesReceived = 0;
static int g_stat_linesSent = 0;

// One siid/piid -> OpenBeken channel mapping.
typedef struct miotProp_s {
	int siid;
	int piid;
	int channel;
	// Raw MIoT value is divided by this before it reaches the channel, for
	// properties the device reports in tenths (portion size lives at both
	// 3/5 in grams and 3/4 in 0.1 g). 1 means no scaling.
	int divider;
	// Writing this channel sends "down set_properties". Off by default: a
	// read-only property that silently accepts writes is worse than one that
	// visibly cannot be written.
	bool writable;
} miotProp_t;

static miotProp_t g_props[MIOTMCU_MAX_PROPS];
static int g_propCount = 0;

// Actions have no state to read back, so they are a separate table: writing
// the channel invokes "down action <siid> <aiid> <piid> <value>". Dispense is
// 3/1/1 with the portion count as the value, tare is 6/1/1 with 0.
typedef struct miotAction_s {
	int siid;
	int aiid;
	int piid;
	int channel;
} miotAction_t;

static miotAction_t g_actions[MIOTMCU_MAX_PROPS];
static int g_actionCount = 0;

// Set while we are pushing MCU-sourced values into channels. Without this,
// CHANNEL_Set below re-enters us through onChannelChanged and we would send
// the value we just received straight back as a set_properties, on every
// single poll.
static bool g_bApplyingFromMcu = false;

// The (siid, piid) pairs of the get_properties currently in flight, in the
// order we asked for them. Parsing `result` REQUIRES this: see
// MiotMCU_MatchResult below.
static int g_queried[MIOTMCU_MAX_PROPS][2];
static int g_queriedCount = 0;

// Automatic polling. The MCU never volunteers a full state, it only answers
// what it is asked, so without this the channels would only ever update from
// the occasional properties_changed push.
static int g_pollIntervalSec = 10;
static int g_pollCounter = 0;

// Answer for the `net` housekeeping query. The MCU may refuse to run its
// schedules if it believes the module is offline, so this must report a
// connected state once WiFi is up.
static const char *MiotMCU_GetNetState() {
	return Main_IsConnectedToWiFi() ? "cloud" : "offline";
}

// Model string reported to the MCU. The real device answers
// "mova.feeder.q2401"; kept settable so this driver stays vendor-neutral.
static char g_model[32] = "mova.feeder.q2401";

//
// Splits a mutable string on spaces, in place. Returns the token count.
//
static int MiotMCU_Tokenize(char *s, char **out, int maxTok) {
	int n = 0;
	char *p = s;

	while (*p && n < maxTok) {
		while (*p == ' ')
			p++;
		if (!*p)
			break;
		out[n++] = p;
		while (*p && *p != ' ')
			p++;
		if (*p) {
			*p = 0;
			p++;
		}
	}
	return n;
}

//
// Matches a `result` payload against the pairs we asked for, with backtracking.
//
// This looks over-engineered until you hit the reason for it: in `result` the
// VALUE FIELD IS OPTIONAL, and its absence is positionally indistinguishable
// from the start of the next tuple.
//
//   query   get_properties 4 1  4 2  5 1  5 2
//   result             4 1 0 0  4 2 0 0  5 1 0  5 2 0
//                      |4 tok|  |4 tok|  |3tok|  |3tok|
//
// Parsing positionally silently desynchronises and yields plausible nonsense,
// which is far worse than failing. So we walk the tokens guided by the pairs
// that were actually requested, trying the 4-token form first and falling back
// to the 3-token form, and only accept a parse that consumes the whole line.
//
static bool MiotMCU_MatchResult(char **tok, int nTok, int i, int n,
		int *outCode, int *outHasVal, int *outVal) {
	int siid, piid;

	if (n == g_queriedCount)
		return (i == nTok);
	if (i + 3 > nTok)
		return false;

	siid = atoi(tok[i]);
	piid = atoi(tok[i + 1]);
	if (siid != g_queried[n][0] || piid != g_queried[n][1])
		return false;

	// Try the form WITH a value first.
	if (i + 3 < nTok) {
		if (MiotMCU_MatchResult(tok, nTok, i + 4, n + 1, outCode, outHasVal, outVal)) {
			outCode[n] = atoi(tok[i + 2]);
			outHasVal[n] = 1;
			outVal[n] = atoi(tok[i + 3]);
			return true;
		}
	}
	// ...then the form without one.
	if (MiotMCU_MatchResult(tok, nTok, i + 3, n + 1, outCode, outHasVal, outVal)) {
		outCode[n] = atoi(tok[i + 2]);
		outHasVal[n] = 0;
		outVal[n] = 0;
		return true;
	}
	return false;
}

//
// Pushes one decoded property value to its mapped channel, if it has one.
//
static void MiotMCU_ApplyValue(int siid, int piid, int value) {
	int i;

	for (i = 0; i < g_propCount; i++) {
		if (g_props[i].siid == siid && g_props[i].piid == piid) {
			if (g_props[i].divider > 1)
				value = value / g_props[i].divider;
			g_bApplyingFromMcu = true;
			CHANNEL_Set(g_props[i].channel, value, 0);
			g_bApplyingFromMcu = false;
			addLogAdv(LOG_DEBUG, LOG_FEATURE_TUYAMCU,
				"MiotMCU %i/%i -> channel %i = %i", siid, piid, g_props[i].channel, value);
			return;
		}
	}
}

//
// Asks the MCU for every mapped property. Records what we asked for, in order,
// because the `result` parser cannot work without it.
//
static void MiotMCU_PollProperties() {
	char line[MIOTMCU_LINE_SIZE];
	int i, len, add;

	if (g_propCount == 0)
		return;

	len = snprintf(line, sizeof(line), "down get_properties");
	g_queriedCount = 0;
	for (i = 0; i < g_propCount; i++) {
		add = snprintf(line + len, sizeof(line) - len, " %i %i",
			g_props[i].siid, g_props[i].piid);
		// Stop cleanly rather than emit a half-written pair, which would
		// desynchronise the result parser for every later property.
		if (add < 0 || len + add >= (int)sizeof(line))
			break;
		len += add;
		g_queried[g_queriedCount][0] = g_props[i].siid;
		g_queried[g_queriedCount][1] = g_props[i].piid;
		g_queriedCount++;
	}
	MiotMCU_QueueDown(line);
}

//
// Sends one CR-terminated line to the MCU. Everything we say goes through here.
//
static void MiotMCU_SendLine(const char *s) {
	const char *p = s;

	while (*p) {
		UART_SendByte(*p);
		p++;
	}
	UART_SendByte('\r');
	g_stat_linesSent++;
	addLogAdv(LOG_DEBUG, LOG_FEATURE_TUYAMCU, "MiotMCU TX: %s", s);
}

//
// Queues a "down ..." payload for the next poll. Worst case latency is one
// MCU poll interval, so about 200 ms.
//
void MiotMCU_QueueDown(const char *s) {
	snprintf(g_pendingDown, sizeof(g_pendingDown), "%s", s);
	g_bHasPendingDown = true;
}

//
// Handles one complete, CR-stripped line from the MCU.
//
// The contract is simple and must never be broken:
//   "get_down"       -> a queued "down ..." payload, otherwise "down none"
//   everything else  -> "ok"
// Failing to answer puts the MCU into a retransmission hot loop.
//
static void MiotMCU_ProcessLine(const char *line) {
	g_stat_linesReceived++;
	addLogAdv(LOG_DEBUG, LOG_FEATURE_TUYAMCU, "MiotMCU RX: %s", line);

	// The poll. This is by far the most common line.
	if (!strncmp(line, "get_down", 8)) {
		if (g_bHasPendingDown) {
			MiotMCU_SendLine(g_pendingDown);
			g_bHasPendingDown = false;
		}
		else {
			MiotMCU_SendLine("down none");
		}
		return;
	}

	// result <siid> <piid> <code> [value] ...   -- the answer to our poll
	if (!strncmp(line, "result ", 7)) {
		// static, not stack: MIOTMCU_LINE_SIZE is 512 and this driver runs on a
		// 276 KB part with modest task stacks. ProcessLine is called from one
		// place and is not reentrant, so sharing is safe.
		static char work[MIOTMCU_LINE_SIZE];
		static char *tok[MIOTMCU_MAX_TOKENS];
		int code[MIOTMCU_MAX_PROPS], hasVal[MIOTMCU_MAX_PROPS], val[MIOTMCU_MAX_PROPS];
		int nTok, i;

		MiotMCU_SendLine("ok");
		if (g_queriedCount == 0)
			return;		// unsolicited, or a reply to a raw miot_send

		snprintf(work, sizeof(work), "%s", line + 7);
		nTok = MiotMCU_Tokenize(work, tok, MIOTMCU_MAX_TOKENS);

		if (!MiotMCU_MatchResult(tok, nTok, 0, 0, code, hasVal, val)) {
			// Refusing to guess is deliberate: a positional parse here would
			// produce plausible but wrong channel values.
			addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
				"MiotMCU: result did not match the %i pairs queried: %s", g_queriedCount, line);
			g_queriedCount = 0;
			return;
		}
		for (i = 0; i < g_queriedCount; i++) {
			// code != 0 means the MCU rejected that property. -4003 in
			// particular means it does not exist on this model, which is
			// normal: the stock firmware is a shared build across devices.
			if (code[i] == 0 && hasVal[i]) {
				MiotMCU_ApplyValue(g_queried[i][0], g_queried[i][1], val[i]);
			}
			else if (code[i] != 0) {
				addLogAdv(LOG_DEBUG, LOG_FEATURE_TUYAMCU,
					"MiotMCU %i/%i returned code %i", g_queried[i][0], g_queried[i][1], code[i]);
			}
		}
		g_queriedCount = 0;
		return;
	}

	// properties_changed <siid> <piid> <value> ...  -- an unsolicited push.
	// Plain triples, so no ambiguity here.
	if (!strncmp(line, "properties_changed ", 19)) {
		static char work[MIOTMCU_LINE_SIZE];
		static char *tok[MIOTMCU_MAX_TOKENS];
		int nTok, i;

		MiotMCU_SendLine("ok");
		snprintf(work, sizeof(work), "%s", line + 19);
		nTok = MiotMCU_Tokenize(work, tok, MIOTMCU_MAX_TOKENS);
		for (i = 0; i + 2 < nTok; i += 3) {
			MiotMCU_ApplyValue(atoi(tok[i]), atoi(tok[i + 1]), atoi(tok[i + 2]));
		}
		return;
	}

	// event_occured <siid> <eiid> <piid> <value> ...
	// On this device siid 5 eiid 1 is the feed event, carrying trigger
	// (2 = app, 4 = button), portions and a timestamp.
	if (!strncmp(line, "event_occured ", 14)) {
		MiotMCU_SendLine("ok");
		addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU event: %s", line + 14);
		return;
	}

	// Housekeeping. `net` matters most: a MCU that believes the module is
	// offline may refuse to run its own schedules.
	if (!strcmp(line, "net")) {
		MiotMCU_SendLine(MiotMCU_GetNetState());
		return;
	}
	if (!strncmp(line, "time", 4)) {
		char tmp[48];
		// "<unix seconds> <utc offset seconds>", as the stock module answers.
		snprintf(tmp, sizeof(tmp), "%u %i",
			(unsigned int)NTP_GetCurrentTimeWithoutOffset(),
			(int)(NTP_GetCurrentTime() - NTP_GetCurrentTimeWithoutOffset()));
		MiotMCU_SendLine(tmp);
		return;
	}
	if (!strcmp(line, "model")) {
		MiotMCU_SendLine(g_model);
		return;
	}

	// Anything else still has to be acked promptly, or the MCU retransmits it
	// in a hot loop (354 times in 6 seconds, observed).
	MiotMCU_SendLine("ok");
}

//
// Driver quick tick. Runs every QUICK_TMR_DURATION (25 ms, so about 40 Hz),
// which is eight times the MCU poll rate. We drain the whole ring buffer each
// time so a burst of retransmissions cannot back up.
//
void MiotMCU_RunFrame() {
	byte b;

	while (UART_GetDataSize() > 0) {
		b = UART_GetByte(0);
		UART_ConsumeBytes(1);

		// LF is not part of the protocol, but be liberal in what we accept
		if (b == '\n') {
			continue;
		}
		if (b == '\r') {
			if (g_bLineOverflow) {
				// discard the truncated line, resync on the next one
				g_bLineOverflow = false;
			}
			else if (g_lineLen > 0) {
				g_line[g_lineLen] = 0;
				MiotMCU_ProcessLine(g_line);
			}
			g_lineLen = 0;
			continue;
		}
		if (g_bLineOverflow) {
			continue;
		}
		if (g_lineLen + 1 >= (int)sizeof(g_line)) {
			addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU, "MiotMCU line overflow, dropping");
			g_bLineOverflow = true;
			g_lineLen = 0;
			continue;
		}
		g_line[g_lineLen++] = (char)b;
	}
}

void MiotMCU_RunEverySecond() {
	addLogAdv(LOG_EXTRADEBUG, LOG_FEATURE_TUYAMCU,
		"MiotMCU rx=%i tx=%i pending=%i", g_stat_linesReceived, g_stat_linesSent, g_bHasPendingDown);

	// The MCU only ever answers what it is asked, so poll for the mapped
	// properties. Skip if something is already queued, so an operator command
	// issued from HA or the console is never displaced by a routine poll.
	if (g_pollIntervalSec > 0 && g_propCount > 0 && !g_bHasPendingDown) {
		g_pollCounter++;
		if (g_pollCounter >= g_pollIntervalSec) {
			g_pollCounter = 0;
			MiotMCU_PollProperties();
		}
	}
}

//
// Called by OpenBeken whenever a channel value changes, including from Home
// Assistant. This is what makes the device controllable rather than just
// observable.
//
void MiotMCU_OnChannelChanged(int ch, int val) {
	char tmp[MIOTMCU_LINE_SIZE];
	int i;

	// Our own poll results come back through here too. Sending them onwards
	// would turn every read into a write.
	if (g_bApplyingFromMcu)
		return;

	for (i = 0; i < g_actionCount; i++) {
		if (g_actions[i].channel == ch) {
			if (val == 0)
				return;			// our own reset below, or a no-op write
			snprintf(tmp, sizeof(tmp), "down action %i %i %i %i",
				g_actions[i].siid, g_actions[i].aiid, g_actions[i].piid, val);
			MiotMCU_QueueDown(tmp);
			addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU action from channel %i: %s", ch, tmp);
			// Actions are momentary, but CHANNEL_Set ignores a write that does
			// not change the value - so leaving the channel at N would make
			// "dispense N portions" work exactly once. Snap back to 0 so the
			// same request can be issued again.
			g_bApplyingFromMcu = true;
			CHANNEL_Set(ch, 0, CHANNEL_SET_FLAG_SILENT);
			g_bApplyingFromMcu = false;
			return;
		}
	}
	for (i = 0; i < g_propCount; i++) {
		if (g_props[i].channel == ch) {
			if (!g_props[i].writable)
				return;
			if (g_props[i].divider > 1)
				val = val * g_props[i].divider;
			snprintf(tmp, sizeof(tmp), "down set_properties %i %i %i",
				g_props[i].siid, g_props[i].piid, val);
			MiotMCU_QueueDown(tmp);
			addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU write from channel %i: %s", ch, tmp);
			return;
		}
	}
}

// linkMiotActionToChannel <siid> <aiid> <piid> <channel>
// Writing the channel invokes the action with the written value, so a HA
// number box for "portions" dispenses that many.
static commandResult_t MiotMCU_Cmd_LinkAction(const void* context, const char* cmd, const char* args, int cmdFlags) {
	int siid, aiid, piid, channel, i;

	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 4)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	siid = Tokenizer_GetArgInteger(0);
	aiid = Tokenizer_GetArgInteger(1);
	piid = Tokenizer_GetArgInteger(2);
	channel = Tokenizer_GetArgInteger(3);

	for (i = 0; i < g_actionCount; i++) {
		if (g_actions[i].channel == channel) {
			g_actions[i].siid = siid;
			g_actions[i].aiid = aiid;
			g_actions[i].piid = piid;
			return CMD_RES_OK;
		}
	}
	if (g_actionCount >= MIOTMCU_MAX_PROPS)
		return CMD_RES_ERROR;
	g_actions[g_actionCount].siid = siid;
	g_actions[g_actionCount].aiid = aiid;
	g_actions[g_actionCount].piid = piid;
	g_actions[g_actionCount].channel = channel;
	g_actionCount++;
	addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU,
		"MiotMCU: action %i/%i/%i on channel %i", siid, aiid, piid, channel);
	return CMD_RES_OK;
}

// linkMiotPropertyToChannel <siid> <piid> <channel> [divider] [writable]
// Mirrors linkTuyaMCUOutputToChannel, so the wiring lives in autoexec.bat
// rather than in C. `writable` defaults to 0.
static commandResult_t MiotMCU_Cmd_LinkProperty(const void* context, const char* cmd, const char* args, int cmdFlags) {
	int siid, piid, channel, divider, i;
	bool writable;

	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 3)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	siid = Tokenizer_GetArgInteger(0);
	piid = Tokenizer_GetArgInteger(1);
	channel = Tokenizer_GetArgInteger(2);
	divider = Tokenizer_GetArgIntegerDefault(3, 1);
	writable = Tokenizer_GetArgIntegerDefault(4, 0) ? true : false;
	if (divider < 1)
		divider = 1;

	// Re-linking an existing pair updates it rather than adding a duplicate,
	// so re-running autoexec.bat is idempotent.
	for (i = 0; i < g_propCount; i++) {
		if (g_props[i].siid == siid && g_props[i].piid == piid) {
			g_props[i].channel = channel;
			g_props[i].divider = divider;
			g_props[i].writable = writable;
			return CMD_RES_OK;
		}
	}
	if (g_propCount >= MIOTMCU_MAX_PROPS) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
			"MiotMCU: no room for another mapping (max %i)", MIOTMCU_MAX_PROPS);
		return CMD_RES_ERROR;
	}
	g_props[g_propCount].siid = siid;
	g_props[g_propCount].piid = piid;
	g_props[g_propCount].channel = channel;
	g_props[g_propCount].divider = divider;
	g_props[g_propCount].writable = writable;
	g_propCount++;

	addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU,
		"MiotMCU: mapped %i/%i -> channel %i (divider %i, writable %i)", siid, piid, channel, divider, (int)writable);
	return CMD_RES_OK;
}

// miot_pollInterval <seconds>   (0 disables automatic polling)
static commandResult_t MiotMCU_Cmd_PollInterval(const void* context, const char* cmd, const char* args, int cmdFlags) {
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 1)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	g_pollIntervalSec = Tokenizer_GetArgInteger(0);
	g_pollCounter = 0;
	return CMD_RES_OK;
}

// miot_send down action 3 1 1 2
// Queues a whole raw line verbatim. Main tool while reverse engineering.
static commandResult_t MiotMCU_Cmd_Send(const void* context, const char* cmd, const char* args, int cmdFlags) {
	if (!(*args)) {
		addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "miot_send: requires 1 argument (the whole down line)");
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	MiotMCU_QueueDown(args);
	return CMD_RES_OK;
}

// miot_action 3 1 1
// Builds "down action <siid> <aiid> <piid> <value>". This is the one that will
// trigger a dispense once the right siid/aiid are known.
static commandResult_t MiotMCU_Cmd_Action(const void* context, const char* cmd, const char* args, int cmdFlags) {
	char tmp[MIOTMCU_LINE_SIZE];
	int siid, aiid, piid, value;

	Tokenizer_TokenizeString(args, 0);
	// following check must be done after 'Tokenizer_TokenizeString',
	// so we know arguments count in Tokenizer. 'cmd' argument is
	// only for warning display
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 3)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	siid = Tokenizer_GetArgInteger(0);
	aiid = Tokenizer_GetArgInteger(1);
	piid = Tokenizer_GetArgInteger(2);
	value = Tokenizer_GetArgIntegerDefault(3, 1);

	snprintf(tmp, sizeof(tmp), "down action %i %i %i %i", siid, aiid, piid, value);
	MiotMCU_QueueDown(tmp);

	return CMD_RES_OK;
}

void MiotMCU_Shutdown() {
	addLogAdv(LOG_DEBUG, LOG_FEATURE_TUYAMCU, "MiotMCU_Shutdown() called");
	g_lineLen = 0;
	g_bLineOverflow = false;
	g_bHasPendingDown = false;
	g_queriedCount = 0;
	g_propCount = 0;
	g_actionCount = 0;
	g_pollCounter = 0;
	g_bApplyingFromMcu = false;
}

void MiotMCU_Init() {
	g_lineLen = 0;
	g_bLineOverflow = false;
	g_bHasPendingDown = false;
	g_queriedCount = 0;
	g_propCount = 0;
	g_actionCount = 0;
	g_pollCounter = 0;
	g_bApplyingFromMcu = false;

	// MIoT is 115200 8N1, no parity, no hardware flow control.
	// NOTE (BL602): HAL_UART_Init only opens the fd once, so this must be the
	// first UART_InitUART call and any later baud change is ignored.
	// Set config flag 26 (OBK_FLAG_USE_SECONDARY_UART) so we get /dev/ttyS1
	// and do not fight the log console on /dev/ttyS0.
	UART_InitUART(g_baudRate, 0, false);
	UART_InitReceiveRingBuffer(MIOTMCU_RX_BUFFER_SIZE);

	//cmddetail:{"name":"miot_send","args":"[RawLine]",
	//cmddetail:"descr":"Queues a raw MIoT down line, delivered to the MCU on its next get_down poll.",
	//cmddetail:"fn":"MiotMCU_Cmd_Send","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"miot_send down action 3 1 1 2"}
	CMD_RegisterCommand("miot_send", MiotMCU_Cmd_Send, NULL);
	//cmddetail:{"name":"miot_action","args":"[SIID] [AIID] [PIID] [Value]",
	//cmddetail:"descr":"Queues a MIoT action invocation, for example to dispense a portion.",
	//cmddetail:"fn":"MiotMCU_Cmd_Action","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"miot_action 3 1 1 1"}
	CMD_RegisterCommand("miot_action", MiotMCU_Cmd_Action, NULL);
	//cmddetail:{"name":"linkMiotPropertyToChannel","args":"[SIID] [PIID] [Channel] [Divider]",
	//cmddetail:"descr":"Maps a MIoT siid/piid property onto an OpenBeken channel. The channel still needs its own setChannelType - a channel left at the default type is silently never published and never discovered.",
	//cmddetail:"fn":"MiotMCU_Cmd_LinkProperty","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"linkMiotPropertyToChannel 4 1 3"}
	CMD_RegisterCommand("linkMiotPropertyToChannel", MiotMCU_Cmd_LinkProperty, NULL);
	//cmddetail:{"name":"miot_pollInterval","args":"[Seconds]",
	//cmddetail:"descr":"How often to poll the MCU for mapped properties. 0 disables polling, leaving only unsolicited properties_changed pushes.",
	//cmddetail:"fn":"MiotMCU_Cmd_PollInterval","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"miot_pollInterval 10"}
	CMD_RegisterCommand("miot_pollInterval", MiotMCU_Cmd_PollInterval, NULL);
	//cmddetail:{"name":"linkMiotActionToChannel","args":"[SIID] [AIID] [PIID] [Channel]",
	//cmddetail:"descr":"Invokes a MIoT action when the given channel is written, passing the written value. Use for dispense and tare.",
	//cmddetail:"fn":"MiotMCU_Cmd_LinkAction","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"linkMiotActionToChannel 3 1 1 8"}
	CMD_RegisterCommand("linkMiotActionToChannel", MiotMCU_Cmd_LinkAction, NULL);

	addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU started at %i baud", g_baudRate);
}

#endif // ENABLE_DRIVER_MIOTMCU
