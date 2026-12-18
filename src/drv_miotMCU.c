//
// Xiaomi MIoT serial protocol - module (WiFi side) implementation
//
// The device MCU is the master. It polls us with "get_down\r" at roughly 5 Hz
// and we answer with exactly one CR-terminated ASCII line. 115200 8N1.
// Every unsolicited line the MCU sends must be acknowledged with "ok\r" -
// an unacked properties_changed is retransmitted in a hot loop
// (354 retransmissions in 6 seconds observed on real hardware).
//
// Dreame renames Xiaomi's MIIO_ prefix to DMIO_. This driver sends neither: it
// reports its state only when the MCU asks with `net`.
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
// For the schedule's own Home Assistant discovery entry -- it cannot be a
// channel, so the driver builds its entity itself.
#include "../httpserver/hass.h"
#include "../cJSON/cJSON.h"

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

// Outbound queue of "down ..." payloads, one delivered per get_down poll.
//
// This was a single slot, which silently destroyed whatever was already queued:
// the MCU polls at ~5 Hz, so anything queued sits for up to 200 ms, and two
// Home Assistant writes landing in that window meant the first was lost while
// its caller had already been told CMD_RES_OK. Losing an operator's dispense
// without a word is not acceptable on a feeder.
//
// Each entry also carries the transaction state that belongs to it. Previously
// that state (g_queriedCount, the schedule phase) was set when a command was
// QUEUED, so a later command displacing it left the parser expecting a reply to
// something that was never sent -- a straight protocol desync.
#define MIOTMCU_TX_DEPTH		4

typedef enum miotTxKind_e {
	MIOT_TX_PLAIN = 0,		// nothing to track
	MIOT_TX_POLL,			// expect a result matching `queried`
	MIOT_TX_SCHED_WRITE,	// expect a bare result ack, then read back
	MIOT_TX_SCHED_READ,		// expect a result carrying the quoted schedule
	MIOT_TX_ACTION,			// moves the motor: expires, never queued twice
} miotTxKind_t;

typedef struct miotTx_s {
	char line[MIOTMCU_LINE_SIZE];
	miotTxKind_t kind;
	int queried[MIOTMCU_MAX_PROPS][2];
	int queriedCount;
	int queuedAt;			// g_secondsElapsed when queued
} miotTx_t;

// The MCU polls ~5 times a second, so an action still queued after this long
// means the link was stalled. Dispensing it late -- after the operator gave up
// and fed by hand or retried -- is an unwanted feeding. Drop it instead.
#define MIOTMCU_ACTION_EXPIRY_SEC	5

// The queue has producers in different tasks: the 1 s tick (polling), the quick
// tick (MQTT, repeating events, MCU replies) and the HTTP server. Unlocked, two
// producers could claim one slot yet count two, re-sending whatever stale entry
// sat in the next slot -- possibly an old dispense.
static SemaphoreHandle_t g_txMutex = 0;

static bool MiotMCU_TxLock(void) {
	return g_txMutex != 0 && xSemaphoreTake(g_txMutex, 100) == pdTRUE;
}
static void MiotMCU_TxUnlock(void) {
	xSemaphoreGive(g_txMutex);
}

static miotTx_t g_tx[MIOTMCU_TX_DEPTH];
static int g_txHead = 0, g_txTail = 0, g_txCount = 0;

// Forward declaration: the schedule write-ack handler queues the read-back
// before this is defined.
static bool MiotMCU_QueueDownEx(const char *s, miotTxKind_t kind,
		const int queried[][2], int queriedCount);

// Counters, handy while reverse engineering
static int g_stat_linesReceived = 0;
static int g_stat_linesSent = 0;

// One siid/piid -> OpenBeken channel mapping.
typedef struct miotProp_s {
	int siid;
	int piid;
	int channel;
	// Raw MIoT value is divided by this before it reaches the channel, for
	// properties the device reports in tenths. 1 means no scaling.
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
	// The argument to send. -1 means "whatever the channel was set to", which
	// suits dispense (the value IS the portion count). Tare is the opposite:
	// it is documented as `down action 6 1 1 0`, a fixed 0, and there was no
	// way to express that -- a toggle wrote 1, sending `6 1 1 1`, and writing 0
	// was swallowed by the momentary-reset guard. So tare could never actually
	// be sent: a control that silently did nothing.
	int fixedVal;
	int minVal;
	int maxVal;
} miotAction_t;

static miotAction_t g_actions[MIOTMCU_MAX_PROPS];
static int g_actionCount = 0;

// Set while we are pushing MCU-sourced values into channels. Without this,
// CHANNEL_Set below re-enters us through onChannelChanged and we would send
// the value we just received straight back as a set_properties, on every
// single poll.
static int g_applyingFromMcu = 0;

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

// Seconds remaining during which action channels are refused.
//
// Why: an MQTT command published *retained* is redelivered by the broker every
// time we (re)subscribe -- after every boot, broker restart (HA restarts it) or
// network outage. A retained "dispense" therefore dropped food on each of
// those. OpenBeken does not expose the retain flag to subscribers, so the
// driver cannot tell a replay from a fresh tap; the only reliable defence is to
// ignore actions in the window where replays arrive. Observed in the field:
// food dropped after HA reboots and network maintenance.
#define MIOTMCU_ACTION_HOLDOFF_SEC	20
static int g_actionHoldoff = MIOTMCU_ACTION_HOLDOFF_SEC;
static int g_mqttWasConnected = 0;
static int g_lastConnEvents = -1;

// Re-arm the holdoff on any MQTT (re)connect ATTEMPT. Called from the action
// path itself, not only from the 1 s tick: OpenBeken flips its "connected" flag
// in the main loop, but retained messages arrive via the network callback as
// soon as the subscription completes -- which can be before the next tick, so
// an edge check alone let a replay through after an outage longer than the
// holdoff. MQTT_GetConnectEvents() increments when the connect is attempted,
// i.e. strictly before the broker can redeliver anything.
static void MiotMCU_CheckReconnect(void) {
	int ev = MQTT_GetConnectEvents();
	if (ev != g_lastConnEvents) {
		g_lastConnEvents = ev;
		g_actionHoldoff = MIOTMCU_ACTION_HOLDOFF_SEC;
	}
}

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
// ---------------------------------------------------------------- schedules
//
// The device keeps its whole feeding schedule in ONE string property as
// fixed-width 5-byte records, hex encoded and concatenated with no delimiter:
//
//     FF 07 00 01 01   ->  every day, 07:00, 1 portion, enabled
//     |  |  |  |  +-- enabled (00 skipped, 01 active)
//     |  |  |  +----- portions
//     |  |  +-------- minute   (plain binary, NOT BCD)
//     |  +----------- hour     (plain binary: 0x12 = 18)
//     +-------------- day bitmask (0xFF = every day)
//
// Two things about this that are easy to get wrong:
//
//  * OpenBeken channels are integers, so a schedule string cannot be a channel.
//    It gets its own MQTT topic and its own discovery entry instead.
//  * THE DEVICE FIRES SCHEDULES ON UTC, confirmed by experiment - a schedule
//    written as 20:12 fired at 20:12 real UTC while the module was configured
//    for UTC+3. Whatever writes these must convert local time to UTC first.
//
// Exchanged with the outside world in a far friendlier form:
//
//     HH:MM,portions,days,enabled;HH:MM,portions,days,enabled;...
//     07:00,1,255,1;12:15,2,255,1
//
// with `days` in decimal (255 = every day) so a Home Assistant template can
// build it without hex fiddling.
//
// Must hold the decoded form of everything the device can store. A 512 byte
// MIoT line fits ~48 records; each decodes to at most 16 text bytes
// ("07:00,255,255,1;"), so size for that rather than the 256 that silently
// truncated at 18 records.
#define MIOTMCU_SCHED_MAX_TEXT	768

// Length limit announced to Home Assistant. Two separate ceilings apply:
//  - HA rejects a text entity whose `max` exceeds 255, the WHOLE entity, with
//    only a log line. Announcing 767 meant the entity silently never existed.
//  - lwIP's MQTT receive buffer is 256 bytes INCLUDING the topic. A longer
//    publish arrives in pieces, and OpenBeken runs each piece as its own
//    command -- so a long schedule would be replaced by just its last records.
// 180 clears both and still holds 12 records.
#define MIOTMCU_HASS_TEXT_MAX	180

// Largest portion count a schedule record may carry when WRITING. The dispense
// select stops at 6; this leaves headroom while refusing typos like "20".
#define MIOTMCU_SCHED_MAX_PORTIONS	10

// The MCU stores 30 records and does not check the bound. A 31st overwrites its
// own schedule count, so refuse it here. The MCU would still answer "0" (ok).
#define MIOTMCU_SCHED_MAX_RECORDS	30

// miot_send and miot_action skip every limit in this driver, so they stay off
// until `miot_allowRaw 1` is typed. Never persisted.
static int g_allowRaw = 0;

// Which event carries "a feed completed". 5/1 on this feeder.
static int g_feedSiid = 5;
static int g_feedEiid = 1;

static int g_schedSiid = 3;
static int g_schedPiid = 6;
// Which schedule transaction is actually ON THE WIRE. Set when the command is
// SENT, not when it is queued.
//
// This was a single "read pending" boolean armed at queue time, and it was
// wrong in a way that silently lost feeding schedules: a set_properties is
// acked by the MCU with a bare `result 3 6 0`, which matched the read handler,
// cleared the flag, found no quoted value and returned. The read-back never
// happened, so Home Assistant kept showing the OLD schedule. Editing from that
// stale text then wrote it back and deleted whatever had been added.
static miotTxKind_t g_schedPhase = MIOT_TX_PLAIN;
static char g_schedText[MIOTMCU_SCHED_MAX_TEXT] = "";
// Scratch for building discovery topics; static to keep it off the stack.
static char g_schedBuf[128];

static int MiotMCU_HexVal(char c) {
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	return -1;
}

//
// Packed hex -> "HH:MM,portions,days,enabled;..."
// Returns false if the hex is malformed, rather than emitting half a schedule.
//
static bool MiotMCU_DecodeSchedule(const char *hex, char *out, int outSize) {
	int len, i, n, pos = 0;
	int b[5], k, hi, lo;

	out[0] = 0;
	len = (int)strlen(hex);
	if (len == 0)
		return true;			// no schedules is a perfectly good answer
	if (len % 10)
		return false;			// not a whole number of 5-byte records

	n = len / 10;
	for (i = 0; i < n; i++) {
		for (k = 0; k < 5; k++) {
			hi = MiotMCU_HexVal(hex[i * 10 + k * 2]);
			lo = MiotMCU_HexVal(hex[i * 10 + k * 2 + 1]);
			if (hi < 0 || lo < 0)
				return false;
			b[k] = (hi << 4) | lo;
		}
		// b[0] days, b[1] hour, b[2] minute, b[3] portions, b[4] enabled.
		// Validate against the SAME ranges encode accepts, so a value we
		// publish can always be written back unchanged. Without this, an
		// enabled byte of 02 decodes as 2 and re-encodes as 1, quietly
		// rewriting the device's own data on the next round trip.
		if (b[1] > 23 || b[2] > 59 || b[3] < 1 || b[4] > 1) {
			addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
				"MiotMCU: device schedule record %i is out of range (%02X %02X %02X %02X %02X)",
				i, b[0], b[1], b[2], b[3], b[4]);
			return false;
		}
		pos += snprintf(out + pos, outSize - pos, "%s%02i:%02i,%i,%i,%i",
			i ? ";" : "", b[1], b[2], b[3], b[0], b[4]);
		if (pos >= outSize - 1)
			return false;
	}
	return true;
}

//
// "HH:MM,portions,days,enabled;..." -> packed hex.
//
// Reads a decimal integer, advancing *pp. Returns false if there is no digit.
// Deliberately hand-rolled: sscanf's %i treats a leading zero as octal, so
// "08:00" and "09:00" failed to parse at all, and its partial-match behaviour
// left fields half-assigned.
static bool MiotMCU_ParseInt(const char **pp, int *out) {
	const char *p = *pp;
	int v = 0, n = 0;

	while (*p >= '0' && *p <= '9') {
		v = v * 10 + (*p - '0');
		if (v > 100000)
			return false;			// absurd; bail rather than overflow
		p++; n++;
	}
	if (!n)
		return false;
	*out = v;
	*pp = p;
	return true;
}

//
// "HH:MM,portions[,days[,enabled]]" repeated, ';' separated -> packed hex.
//
// STRICT on purpose. The previous sscanf version accepted trailing garbage and,
// worse, silently substituted defaults when a field failed to parse:
//
//   "07:00,1,62"          -> days 62 DISCARDED, programmed as every day
//   "07:00,1,255,disabled"-> enabled defaulted to 1, arming a schedule the
//                            user had explicitly disabled
//
// Both turn a user's stated intent into extra feedings, which is the wrong way
// for a feeder to fail. Anything not fully understood is now rejected outright.
//
static bool MiotMCU_EncodeSchedule(const char *text, char *out, int outSize) {
	int hh, mm, portions, days, enabled;
	const char *p = text;
	int pos = 0;
	int records = 0, i;
	short minuteOf[MIOTMCU_SCHED_MAX_RECORDS];
	byte daysOf[MIOTMCU_SCHED_MAX_RECORDS];

	out[0] = 0;
	while (*p) {
		while (*p == ' ' || *p == ';')
			p++;
		if (!*p)
			break;

		days = 255;			// documented default: every day
		enabled = 1;		// documented default: active

		if (!MiotMCU_ParseInt(&p, &hh)) return false;
		if (*p++ != ':')    return false;
		if (!MiotMCU_ParseInt(&p, &mm)) return false;
		if (*p++ != ',')    return false;
		if (!MiotMCU_ParseInt(&p, &portions)) return false;
		if (*p == ',') {
			p++;
			if (!MiotMCU_ParseInt(&p, &days)) return false;
			if (*p == ',') {
				p++;
				if (!MiotMCU_ParseInt(&p, &enabled)) return false;
			}
		}
		// Nothing but a separator may follow a record. This is what rejects
		// "07:00,1junk" and "07:00,1,255,disabled" instead of guessing.
		while (*p == ' ')
			p++;
		if (*p && *p != ';')
			return false;

		if (hh < 0 || hh > 23 || mm < 0 || mm > 59)
			return false;
		if (portions < 1 || portions > MIOTMCU_SCHED_MAX_PORTIONS)
			return false;		// 0 portions is not a schedule, it is a mistake
		if (days < 0 || days > 255 || !(days & 127))
			return false;		// bit 7 is ignored, so 0 and 128 never fire
		if (enabled != 0 && enabled != 1)
			return false;
		if (pos + 10 >= outSize)
			return false;
		if (records >= MIOTMCU_SCHED_MAX_RECORDS)
			return false;
		// Two records in the same minute of the same day: the MCU fires only
		// the first, so the second meal would silently never happen.
		for (i = 0; i < records; i++) {
			if (minuteOf[i] == hh * 60 + mm && (daysOf[i] & days & 127))
				return false;
		}
		minuteOf[records] = hh * 60 + mm;
		daysOf[records] = days;
		records++;

		pos += snprintf(out + pos, outSize - pos, "%02X%02X%02X%02X%02X",
			days, hh, mm, portions, enabled);
	}
	return true;
}

// Publishes the decoded schedule so Home Assistant sees the device's real state.
static void MiotMCU_PublishSchedule() {
	// Retained: otherwise Home Assistant shows an empty schedule after any HA
	// restart until someone happens to re-read it from the device.
	MQTT_PublishMain_StringString("schedule", g_schedText, OBK_PUBLISH_FLAG_RETAIN);
	// HA drops a text state longer than the entity's max, leaving the entity
	// showing a stale value. Say so here, where someone will look.
	if ((int)strlen(g_schedText) > MIOTMCU_HASS_TEXT_MAX)
		addLogAdv(LOG_WARN, LOG_FEATURE_TUYAMCU,
			"MiotMCU: schedule is %i chars; Home Assistant's text entity shows at most %i",
			(int)strlen(g_schedText), MIOTMCU_HASS_TEXT_MAX);
}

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
			g_applyingFromMcu++;
			CHANNEL_Set(g_props[i].channel, value, 0);
			g_applyingFromMcu--;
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
	static char line[MIOTMCU_LINE_SIZE];
	static int pendingPairs[MIOTMCU_MAX_PROPS][2];
	int i, len, add, pending;

	if (g_propCount == 0)
		return;

	len = snprintf(line, sizeof(line), "down get_properties");
	pending = 0;
	for (i = 0; i < g_propCount; i++) {
		add = snprintf(line + len, sizeof(line) - len, " %i %i",
			g_props[i].siid, g_props[i].piid);
		// Stop cleanly rather than emit a half-written pair, which would
		// desynchronise the result parser for every later property.
		if (add < 0 || len + add >= (int)sizeof(line))
			break;
		len += add;
		pendingPairs[pending][0] = g_props[i].siid;
		pendingPairs[pending][1] = g_props[i].piid;
		pending++;
	}
	MiotMCU_QueueDownEx(line, MIOT_TX_POLL, pendingPairs, pending);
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
// Queues a "down ..." payload for a future poll. Worst case latency is one MCU
// poll interval per queued entry, so about 200 ms each.
//
// Returns false, and queues NOTHING, if the queue is full or the line does not
// fit. Both used to be silent: an over-long line was truncated by snprintf and
// then sent as though complete, which for a raw miot_send could mean a
// different command reaching the MCU than the operator typed.
//
static bool MiotMCU_QueueDownEx(const char *s, miotTxKind_t kind,
		const int queried[][2], int queriedCount) {
	miotTx_t *e;
	int i;

	if ((int)strlen(s) + 1 > MIOTMCU_LINE_SIZE) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
			"MiotMCU: line of %i bytes exceeds the %i byte MIoT limit, refusing to send a truncated command",
			(int)strlen(s), MIOTMCU_LINE_SIZE - 1);
		return false;
	}
	if (!MiotMCU_TxLock()) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU, "MiotMCU: queue busy, dropping: %s", s);
		return false;
	}
	if (kind == MIOT_TX_ACTION) {
		for (i = 0; i < g_txCount; i++) {
			if (g_tx[(g_txHead + i) % MIOTMCU_TX_DEPTH].kind == MIOT_TX_ACTION) {
				MiotMCU_TxUnlock();
				addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
					"MiotMCU: an action is already waiting, refusing: %s", s);
				return false;
			}
		}
	}
	if (g_txCount >= MIOTMCU_TX_DEPTH) {
		MiotMCU_TxUnlock();
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
			"MiotMCU: outbound queue full (%i), dropping: %s", MIOTMCU_TX_DEPTH, s);
		return false;
	}
	e = &g_tx[g_txTail];
	snprintf(e->line, sizeof(e->line), "%s", s);
	e->kind = kind;
	e->queuedAt = g_secondsElapsed;
	e->queriedCount = 0;
	if (queried && queriedCount > 0) {
		if (queriedCount > MIOTMCU_MAX_PROPS)
			queriedCount = MIOTMCU_MAX_PROPS;
		for (i = 0; i < queriedCount; i++) {
			e->queried[i][0] = queried[i][0];
			e->queried[i][1] = queried[i][1];
		}
		e->queriedCount = queriedCount;
	}
	g_txTail = (g_txTail + 1) % MIOTMCU_TX_DEPTH;
	g_txCount++;
	MiotMCU_TxUnlock();
	return true;
}

bool MiotMCU_QueueDown(const char *s) {
	return MiotMCU_QueueDownEx(s,
		strncmp(s, "down action", 11) ? MIOT_TX_PLAIN : MIOT_TX_ACTION, NULL, 0);
}

// Takes the next entry that is still valid to send, discarding expired actions.
static bool MiotMCU_Dequeue(miotTx_t *out) {
	bool got = false;
	int expired = 0;

	if (!MiotMCU_TxLock())
		return false;			// answer "down none"; the MCU polls again shortly
	while (g_txCount > 0 && !got) {
		miotTx_t *e = &g_tx[g_txHead];
		if (e->kind == MIOT_TX_ACTION
				&& g_secondsElapsed - e->queuedAt > MIOTMCU_ACTION_EXPIRY_SEC) {
			expired++;
		}
		else {
			*out = *e;
			got = true;
		}
		g_txHead = (g_txHead + 1) % MIOTMCU_TX_DEPTH;
		g_txCount--;
	}
	MiotMCU_TxUnlock();
	if (expired)
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
			"MiotMCU: dropped %i action(s) older than %is", expired, MIOTMCU_ACTION_EXPIRY_SEC);
	return got;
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
	// EXACT match, deliberately. This was strncmp(line, "get_down", 8), which
	// matches any line merely *starting* with those 8 bytes -- so a corrupted
	// or unexpected line ("get_downX", or a framing glitch that happens to
	// begin that way) would release whatever action is queued. On a device
	// that dispenses food into a real animal's bowl, an unrecognised line must
	// fail closed and hold the queue, never fire it.
	if (!strcmp(line, "get_down")) {
		// static: 600+ bytes is too much for the quick tick's 2 KB stack, and
		// ProcessLine runs in that one task only.
		static miotTx_t next;
		if (MiotMCU_Dequeue(&next)) {
			miotTx_t *e = &next;
			int i;

			// Bind the transaction state to what we are ACTUALLY sending, now.
			if (e->kind == MIOT_TX_POLL) {
				for (i = 0; i < e->queriedCount; i++) {
					g_queried[i][0] = e->queried[i][0];
					g_queried[i][1] = e->queried[i][1];
				}
				g_queriedCount = e->queriedCount;
			}
			if (e->kind == MIOT_TX_SCHED_READ || e->kind == MIOT_TX_SCHED_WRITE)
				g_schedPhase = e->kind;

			MiotMCU_SendLine(e->line);
		}
		else {
			MiotMCU_SendLine("down none");
		}
		return;
	}

	// The schedule read comes back as `result <siid> <piid> <code> "<hex>"`.
	// It must be intercepted before the property parser, which would reject it:
	// the schedule is never part of a polled property list, so no expected pair
	// would match.
	if (g_schedPhase != MIOT_TX_PLAIN && !strncmp(line, "result ", 7)) {
		int siid = 0, piid = 0, code = 0;
		const char *q1, *q2;

		if (sscanf(line + 7, "%d %d %d", &siid, &piid, &code) >= 2
				&& siid == g_schedSiid && piid == g_schedPiid) {
			MiotMCU_SendLine("ok");

			// The write is acked with a bare `result <siid> <piid> 0`. Only NOW
			// is it safe to ask for the value back -- queueing the read
			// alongside the write would have needed two slots and, before the
			// queue existed, simply destroyed the write.
			if (g_schedPhase == MIOT_TX_SCHED_WRITE) {
				char rd[64];
				g_schedPhase = MIOT_TX_PLAIN;
				if (code != 0) {
					addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
						"MiotMCU: device rejected the schedule write, code %i", code);
					return;
				}
				snprintf(rd, sizeof(rd), "down get_properties %i %i", g_schedSiid, g_schedPiid);
				MiotMCU_QueueDownEx(rd, MIOT_TX_SCHED_READ, NULL, 0);
				return;
			}
			g_schedPhase = MIOT_TX_PLAIN;
			if (code != 0) {
				addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
					"MiotMCU: schedule read failed, code %i", code);
				return;
			}
			q1 = strchr(line, '"');
			q2 = q1 ? strrchr(line, '"') : NULL;
			if (q1 && q2 && q2 > q1) {
				static char hex[MIOTMCU_SCHED_MAX_TEXT];
				// Decode aside, commit only if whole: a partial decode left in
				// g_schedText could later be published as the device's state.
				static char text[MIOTMCU_SCHED_MAX_TEXT];
				int n = (int)(q2 - q1 - 1);
				if (n >= (int)sizeof(hex))
					n = (int)sizeof(hex) - 1;
				memcpy(hex, q1 + 1, n);
				hex[n] = 0;
				if (MiotMCU_DecodeSchedule(hex, text, sizeof(text))) {
					strcpy(g_schedText, text);
					addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU schedule: %s", g_schedText);
					MiotMCU_PublishSchedule();
				}
				else {
					addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
						"MiotMCU: schedule hex not a whole number of 5-byte records: %s", hex);
				}
			}
			return;
		}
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
		static char work[MIOTMCU_LINE_SIZE];
		static char *tok[MIOTMCU_MAX_TOKENS];
		int nTok, i, siid = 0, eiid = 0, trigger = 0, portions = 0;
		unsigned int ts = 0;

		MiotMCU_SendLine("ok");
		addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU event: %s", line + 14);

		// A feed event is the single most useful thing on this link: it says a
		// feed HAPPENED and who caused it. It used to be logged and dropped,
		// which left Home Assistant unable to see a repeat feed at all --
		// CHANNEL_Set returns early when a value is unchanged, so two
		// consecutive 1-portion feeds never move `last portions` and never
		// publish, and any automation watching that entity misses the second.
		//
		// event_occured <siid> <eiid> <piid> <val> ...
		snprintf(work, sizeof(work), "%s", line + 14);
		nTok = MiotMCU_Tokenize(work, tok, MIOTMCU_MAX_TOKENS);
		if (nTok >= 2) {
			siid = atoi(tok[0]);
			eiid = atoi(tok[1]);
			for (i = 2; i + 1 < nTok; i += 2) {
				int piid = atoi(tok[i]);
				if (piid == 1) trigger = atoi(tok[i + 1]);
				else if (piid == 2) portions = atoi(tok[i + 1]);
				else if (piid == 3) ts = (unsigned int)strtoul(tok[i + 1], NULL, 10);
			}
		}
		if (siid == g_feedSiid && eiid == g_feedEiid) {
			const char *src =
				trigger == 2 ? "app" :
				trigger == 3 ? "schedule" :
				trigger == 4 ? "button" : "unknown";
			// NB: the device's own timestamp is NOT wall clock -- it comes back
			// offset by the configured timezone. Passed through for reference
			// only; consumers should use arrival time.
			snprintf(g_schedBuf, sizeof(g_schedBuf),
				"{\"event_type\":\"fed\",\"trigger\":\"%s\",\"portions\":%i,\"device_ts\":%u}",
				src, portions, ts);
			MQTT_PublishMain_StringString("feed", g_schedBuf, 0);
		}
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
		// Before NTP sync answer "0 0". The MCU rejects any epoch before 2024,
		// keeps the clock it had and asks again. Do not answer "ok": the MCU's
		// parser scans for a space, and without one it can loop forever (seen
		// in emulation of the stock firmware).
		if (!NTP_IsTimeSynced()) {
			MiotMCU_SendLine("0 0");
			return;
		}
		// "<unix seconds> <utc offset seconds>", as the stock module answers.
		snprintf(tmp, sizeof(tmp), "%u %i",
			(unsigned int)NTP_GetCurrentTimeWithoutOffset(),
			NTP_GetTimesZoneOfsSeconds());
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
	{
		int up = Main_HasMQTTConnected() ? 1 : 0;
		if (up && !g_mqttWasConnected) {
			// fresh (re)connect: retained /set messages are about to replay
			g_actionHoldoff = MIOTMCU_ACTION_HOLDOFF_SEC;
		}
		g_mqttWasConnected = up;
		MiotMCU_CheckReconnect();
		if (g_actionHoldoff > 0)
			g_actionHoldoff--;
	}
	addLogAdv(LOG_EXTRADEBUG, LOG_FEATURE_TUYAMCU,
		"MiotMCU rx=%i tx=%i queued=%i", g_stat_linesReceived, g_stat_linesSent, g_txCount);

	// The MCU only ever answers what it is asked, so poll for the mapped
	// properties. Skip if something is already queued, so an operator command
	// issued from HA or the console is never displaced by a routine poll.
	if (g_pollIntervalSec > 0 && g_propCount > 0 && g_txCount == 0) {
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
	// Counter, not a flag: a nested CHANNEL_Set would otherwise clear the
	// outer guard on the way out and expose the rest of the update as a write.
	if (g_applyingFromMcu > 0)
		return;

	for (i = 0; i < g_actionCount; i++) {
		if (g_actions[i].channel == ch) {
			int arg;

			if (val == 0)
				return;			// our own reset below, or a no-op write
			MiotMCU_CheckReconnect();
			if (g_actionHoldoff > 0) {
				addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
					"MiotMCU: refusing action on channel %i (value %i) %is after boot/MQTT reconnect -- most likely a retained MQTT command being replayed",
					ch, val, MIOTMCU_ACTION_HOLDOFF_SEC - g_actionHoldoff);
				g_applyingFromMcu++;
				CHANNEL_Set(ch, 0, CHANNEL_SET_FLAG_SILENT);
				g_applyingFromMcu--;
				return;
			}
			arg = (g_actions[i].fixedVal >= 0) ? g_actions[i].fixedVal : val;
			// Bound it. Without this, any stale or malformed channel value --
			// including negatives -- was formatted straight into a dispense
			// request, and how the MCU reads an out-of-range portion count is
			// not something to find out on a live animal's bowl.
			if (arg < g_actions[i].minVal || arg > g_actions[i].maxVal) {
				addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
					"MiotMCU: refusing action %i/%i with argument %i, outside the allowed %i..%i",
					g_actions[i].siid, g_actions[i].aiid, arg,
					g_actions[i].minVal, g_actions[i].maxVal);
				g_applyingFromMcu++;
				CHANNEL_Set(ch, 0, CHANNEL_SET_FLAG_SILENT);
				g_applyingFromMcu--;
				return;
			}
			snprintf(tmp, sizeof(tmp), "down action %i %i %i %i",
				g_actions[i].siid, g_actions[i].aiid, g_actions[i].piid, arg);
			MiotMCU_QueueDown(tmp);
			addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU action from channel %i: %s", ch, tmp);
			// Actions are momentary, but CHANNEL_Set ignores a write that does
			// not change the value - so leaving the channel at N would make
			// "dispense N portions" work exactly once. Snap back to 0 so the
			// same request can be issued again.
			g_applyingFromMcu++;
			CHANNEL_Set(ch, 0, CHANNEL_SET_FLAG_SILENT);
			g_applyingFromMcu--;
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
	int siid, aiid, piid, channel, i, fixedVal, minVal, maxVal;

	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 4)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	siid = Tokenizer_GetArgInteger(0);
	aiid = Tokenizer_GetArgInteger(1);
	piid = Tokenizer_GetArgInteger(2);
	channel = Tokenizer_GetArgInteger(3);
	fixedVal = Tokenizer_GetArgIntegerDefault(4, -1);
	minVal = Tokenizer_GetArgIntegerDefault(5, 0);
	maxVal = Tokenizer_GetArgIntegerDefault(6, 255);

	// siid 6 aiid 2 resets settings and erases every schedule.
	if (siid == 6 && aiid == 2) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU, "MiotMCU: refusing to map 6/2, it erases all schedules");
		return CMD_RES_BAD_ARGUMENT;
	}
	// siid 3 actions release food and the MCU has no upper limit of its own.
	if (siid == 3) {
		if (fixedVal > MIOTMCU_SCHED_MAX_PORTIONS) {
			addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU, "MiotMCU: refusing to map more than %i portions",
				MIOTMCU_SCHED_MAX_PORTIONS);
			return CMD_RES_BAD_ARGUMENT;
		}
		if (minVal < 1)
			minVal = 1;
		if (maxVal > MIOTMCU_SCHED_MAX_PORTIONS)
			maxVal = MIOTMCU_SCHED_MAX_PORTIONS;
	}

	for (i = 0; i < g_actionCount; i++) {
		if (g_actions[i].channel == channel) {
			g_actions[i].siid = siid;
			g_actions[i].aiid = aiid;
			g_actions[i].piid = piid;
			g_actions[i].fixedVal = fixedVal;
			g_actions[i].minVal = minVal;
			g_actions[i].maxVal = maxVal;
			return CMD_RES_OK;
		}
	}
	if (g_actionCount >= MIOTMCU_MAX_PROPS)
		return CMD_RES_ERROR;
	g_actions[g_actionCount].siid = siid;
	g_actions[g_actionCount].aiid = aiid;
	g_actions[g_actionCount].piid = piid;
	g_actions[g_actionCount].channel = channel;
	g_actions[g_actionCount].fixedVal = fixedVal;
	g_actions[g_actionCount].minVal = minVal;
	g_actions[g_actionCount].maxVal = maxVal;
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

// miot_scheduleGet -- ask the device for its schedule; the reply is decoded and
// published to <clientId>/schedule/get
static commandResult_t MiotMCU_Cmd_ScheduleGet(const void* context, const char* cmd, const char* args, int cmdFlags) {
	char tmp[64];

	snprintf(tmp, sizeof(tmp), "down get_properties %i %i", g_schedSiid, g_schedPiid);
	if (!MiotMCU_QueueDownEx(tmp, MIOT_TX_SCHED_READ, NULL, 0))
		return CMD_RES_ERROR;
	return CMD_RES_OK;
}

// miot_scheduleSet HH:MM,portions,days,enabled;...
// Times are UTC -- the device fires schedules on UTC regardless of the module's
// configured timezone. Writing replaces the entire list. An EMPTY list is
// refused: an empty calendar or a template error upstream must not stop the pet
// being fed. To really clear it: miot_scheduleSet clear
static commandResult_t MiotMCU_Cmd_ScheduleSet(const void* context, const char* cmd, const char* args, int cmdFlags) {
	// Not static: HTTP and MQTT can both be in here at once.
	char hex[MIOTMCU_SCHED_MAX_RECORDS * 10 + 1];
	char tmp[sizeof(hex) + 48];
	bool clear;

	if (!args)
		args = "";
	// A retained schedule command is replayed on reconnect like any other and
	// would restore an obsolete list.
	if (cmdFlags & COMMAND_FLAG_SOURCE_MQTT) {
		MiotMCU_CheckReconnect();
		if (g_actionHoldoff > 0) {
			addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
				"MiotMCU: refusing schedule write right after boot/MQTT reconnect");
			MiotMCU_PublishSchedule();
			return CMD_RES_ERROR;
		}
	}
	clear = !strcmp(args, "clear");
	if (!MiotMCU_EncodeSchedule(clear ? "" : args, hex, sizeof(hex))
			|| (!hex[0] && !clear)) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
			"MiotMCU: refusing empty or invalid schedule '%s'; expected HH:MM,portions[,days[,enabled]] separated by ;", args);
		// Re-publish what the device actually holds. Without this the Home
		// Assistant text entity keeps showing the rejected text, so a typo
		// looks like it was accepted while the device kept its old list.
		MiotMCU_PublishSchedule();
		return CMD_RES_BAD_ARGUMENT;
	}
	if ((int)strlen(hex) + 32 >= (int)sizeof(tmp)) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU, "MiotMCU: schedule too long for one MIoT line");
		return CMD_RES_BAD_ARGUMENT;
	}
	snprintf(tmp, sizeof(tmp), "down set_properties %i %i \"%s\"", g_schedSiid, g_schedPiid, hex);
	// MIOT_TX_SCHED_WRITE, so the ack triggers a read-back and we publish what
	// the device actually stored rather than what we hoped it stored.
	if (!MiotMCU_QueueDownEx(tmp, MIOT_TX_SCHED_WRITE, NULL, 0))
		return CMD_RES_ERROR;
	addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU schedule write: %s", hex);
	return CMD_RES_OK;
}

// miot_scheduleProperty <siid> <piid>   (defaults to 3 6, this feeder's)
static commandResult_t MiotMCU_Cmd_ScheduleProperty(const void* context, const char* cmd, const char* args, int cmdFlags) {
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 2)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	g_schedSiid = Tokenizer_GetArgInteger(0);
	g_schedPiid = Tokenizer_GetArgInteger(1);
	return CMD_RES_OK;
}

//
// Home Assistant discovery for the schedule. It cannot be a channel (channels
// are ints), so it gets its own `text` entity wired straight to the driver's
// own command topic: whatever HA writes becomes the argument to
// miot_scheduleSet.
//
void MiotMCU_OnHassDiscovery(const char *topic) {
	HassDeviceInfo *info;
	char uniq[HASS_UNIQUE_ID_SIZE];

	// Borrow a relay's device block so the entity lands under the same HA
	// device as every channel, then override it into a text entity.
	info = hass_init_device_info(RELAY, 0, "1", "0", 0, "Schedule");
	if (info == NULL)
		return;

	// "(UTC)" in the name is not decoration: the device fires schedules on UTC
	// while the module runs a local timezone offset, and nothing else in the UI
	// says so.
	cJSON_ReplaceItemInObject(info->root, "name", cJSON_CreateString("Schedule (UTC)"));
	snprintf(uniq, sizeof(uniq), "%s_schedule", info->unique_id);
	cJSON_ReplaceItemInObject(info->root, "uniq_id", cJSON_CreateString(uniq));
	snprintf(info->channel, sizeof(info->channel), "text/%s/config", uniq);

	snprintf(g_schedBuf, sizeof(g_schedBuf), "%s/schedule/get", CFG_GetMQTTClientId());
	cJSON_AddStringToObject(info->root, "stat_t", g_schedBuf);
	snprintf(g_schedBuf, sizeof(g_schedBuf), "cmnd/%s/miot_scheduleSet", CFG_GetMQTTClientId());
	cJSON_AddStringToObject(info->root, "cmd_t", g_schedBuf);
	cJSON_AddNumberToObject(info->root, "max", MIOTMCU_HASS_TEXT_MAX);
	// Config, not a primary control: one string replaces the entire list, so a
	// stray keystroke wipes every feeding. Keep it out of the main card.
	cJSON_AddStringToObject(info->root, "ent_cat", "config");

	MQTT_QueuePublish(topic, info->channel, hass_build_discovery_json(info), OBK_PUBLISH_FLAG_RETAIN);
	hass_free_device_info(info);

	// The feed event, as a Home Assistant `event` entity. This is the only
	// thing on the link that reliably fires once per feed AND says who caused
	// it (app / the device's own schedule / the physical button). Channels
	// cannot express it: CHANNEL_Set suppresses an unchanged value, so two
	// identical feeds in a row publish nothing at all.
	info = hass_init_device_info(RELAY, 0, "1", "0", 0, "Feed");
	if (info == NULL)
		return;
	cJSON_ReplaceItemInObject(info->root, "name", cJSON_CreateString("Feed"));
	snprintf(uniq, sizeof(uniq), "%s_feed", info->unique_id);
	cJSON_ReplaceItemInObject(info->root, "uniq_id", cJSON_CreateString(uniq));
	snprintf(info->channel, sizeof(info->channel), "event/%s/config", uniq);
	snprintf(g_schedBuf, sizeof(g_schedBuf), "%s/feed/get", CFG_GetMQTTClientId());
	cJSON_AddStringToObject(info->root, "stat_t", g_schedBuf);
	{
		cJSON *types = cJSON_CreateArray();
		cJSON_AddItemToArray(types, cJSON_CreateString("fed"));
		cJSON_AddItemToObject(info->root, "evt_typ", types);
	}
	MQTT_QueuePublish(topic, info->channel, hass_build_discovery_json(info), OBK_PUBLISH_FLAG_RETAIN);
	hass_free_device_info(info);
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

// miot_allowRaw <0|1>
static commandResult_t MiotMCU_Cmd_AllowRaw(const void* context, const char* cmd, const char* args, int cmdFlags) {
	if (cmdFlags & COMMAND_FLAG_SOURCE_MQTT) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU, "%s is not accepted over MQTT", cmd);
		return CMD_RES_ERROR;
	}
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 1)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	g_allowRaw = Tokenizer_GetArgInteger(0) == 1;
	return CMD_RES_OK;
}

// True when a raw command may run. Never over MQTT: raw commands bypass the
// channel limits and the replay holdoff, so one retained message would dispense
// on every reconnect.
static bool MiotMCU_RawAllowed(const char *cmd, int cmdFlags) {
	if (cmdFlags & COMMAND_FLAG_SOURCE_MQTT) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU, "%s is not accepted over MQTT", cmd);
		return false;
	}
	if (!g_allowRaw) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU,
			"%s is off: it can dispense any amount or erase schedules. Enable with miot_allowRaw 1", cmd);
		return false;
	}
	return true;
}

// miot_send down action 3 1 1 2
// Queues a whole raw line verbatim. Main tool while reverse engineering.
static commandResult_t MiotMCU_Cmd_Send(const void* context, const char* cmd, const char* args, int cmdFlags) {
	if (!MiotMCU_RawAllowed(cmd, cmdFlags))
		return CMD_RES_ERROR;
	if (!(*args)) {
		addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "miot_send: requires 1 argument (the whole down line)");
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	// Drops the MCU into its bootloader, waiting for an image.
	if (strstr(args, "update_fw")) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_TUYAMCU, "miot_send: update_fw is never sent");
		return CMD_RES_BAD_ARGUMENT;
	}
	return MiotMCU_QueueDown(args) ? CMD_RES_OK : CMD_RES_ERROR;
}

// miot_action 3 1 1
// Builds "down action <siid> <aiid> <piid> <value>". This is the one that will
// trigger a dispense once the right siid/aiid are known.
static commandResult_t MiotMCU_Cmd_Action(const void* context, const char* cmd, const char* args, int cmdFlags) {
	char tmp[MIOTMCU_LINE_SIZE];
	int siid, aiid, piid, value;

	if (!MiotMCU_RawAllowed(cmd, cmdFlags))
		return CMD_RES_ERROR;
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
	return MiotMCU_QueueDown(tmp) ? CMD_RES_OK : CMD_RES_ERROR;
}

void MiotMCU_Shutdown() {
	addLogAdv(LOG_DEBUG, LOG_FEATURE_TUYAMCU, "MiotMCU_Shutdown() called");
	g_lineLen = 0;
	g_bLineOverflow = false;
	g_txHead = g_txTail = g_txCount = 0;
	g_queriedCount = 0;
	g_propCount = 0;
	g_actionCount = 0;
	g_pollCounter = 0;
	g_applyingFromMcu = 0;
	// Left set across a restart, a stale schedule phase makes the next ordinary
	// property result get swallowed by the schedule handler.
	g_schedPhase = MIOT_TX_PLAIN;
	g_schedText[0] = 0;
}

void MiotMCU_Init() {
	if (g_txMutex == 0)
		g_txMutex = xSemaphoreCreateMutex();
	g_allowRaw = 0;
	g_actionHoldoff = MIOTMCU_ACTION_HOLDOFF_SEC;
	g_mqttWasConnected = 0;
	g_lastConnEvents = -1;
	g_lineLen = 0;
	g_bLineOverflow = false;
	g_txHead = g_txTail = g_txCount = 0;
	g_queriedCount = 0;
	g_propCount = 0;
	g_actionCount = 0;
	g_pollCounter = 0;
	g_applyingFromMcu = 0;
	// Left set across a restart, a stale schedule phase makes the next ordinary
	// property result get swallowed by the schedule handler.
	g_schedPhase = MIOT_TX_PLAIN;
	g_schedText[0] = 0;

	// MIoT is 115200 8N1, no parity, no hardware flow control.
	// NOTE (BL602): HAL_UART_Init only opens the fd once, so this must be the
	// first UART_InitUART call and any later baud change is ignored.
	// Set config flag 26 (OBK_FLAG_USE_SECONDARY_UART) so we get /dev/ttyS1
	// and do not fight the log console on /dev/ttyS0.
	UART_InitUART(g_baudRate, 0, false);
	UART_InitReceiveRingBuffer(MIOTMCU_RX_BUFFER_SIZE);

	//cmddetail:{"name":"miot_allowRaw","args":"[0or1]",
	//cmddetail:"descr":"Enables miot_send and miot_action until the next restart. They bypass all portion limits.",
	//cmddetail:"fn":"MiotMCU_Cmd_AllowRaw","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"miot_allowRaw 1"}
	CMD_RegisterCommand("miot_allowRaw", MiotMCU_Cmd_AllowRaw, NULL);
	//cmddetail:{"name":"miot_send","args":"[RawLine]",
	//cmddetail:"descr":"Queues a raw MIoT down line, delivered to the MCU on its next get_down poll. Off until miot_allowRaw 1.",
	//cmddetail:"fn":"MiotMCU_Cmd_Send","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"miot_send down action 3 1 1 2"}
	CMD_RegisterCommand("miot_send", MiotMCU_Cmd_Send, NULL);
	//cmddetail:{"name":"miot_action","args":"[SIID] [AIID] [PIID] [Value]",
	//cmddetail:"descr":"Queues a MIoT action invocation, for example to dispense a portion. Off until miot_allowRaw 1.",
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
	//cmddetail:{"name":"linkMiotActionToChannel","args":"[SIID] [AIID] [PIID] [Channel] [FixedValue] [Min] [Max]",
	//cmddetail:"descr":"Invokes a MIoT action when the given channel is written, passing the written value. Use for dispense and tare. FixedValue -1 passes the written value; set Min and Max too. Food actions are capped at 10 portions, and 6/2 (erase all schedules) is refused.",
	//cmddetail:"fn":"MiotMCU_Cmd_LinkAction","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"linkMiotActionToChannel 3 1 1 8 -1 1 6"}
	CMD_RegisterCommand("linkMiotActionToChannel", MiotMCU_Cmd_LinkAction, NULL);
	//cmddetail:{"name":"miot_scheduleGet","args":"",
	//cmddetail:"descr":"Reads the device schedule and publishes it, decoded, to <clientId>/schedule/get.",
	//cmddetail:"fn":"MiotMCU_Cmd_ScheduleGet","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"miot_scheduleGet"}
	CMD_RegisterCommand("miot_scheduleGet", MiotMCU_Cmd_ScheduleGet, NULL);
	//cmddetail:{"name":"miot_scheduleSet","args":"[HH:MM,portions,days,enabled;...]",
	//cmddetail:"descr":"Replaces the whole device schedule. Times are UTC - the device fires schedules on UTC whatever the module timezone. days is a decimal bitmask, 255 = every day. At most 30 records. An empty list is refused; use clear to erase all schedules.",
	//cmddetail:"fn":"MiotMCU_Cmd_ScheduleSet","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"miot_scheduleSet 07:00,1,255,1;18:30,2,255,1"}
	CMD_RegisterCommand("miot_scheduleSet", MiotMCU_Cmd_ScheduleSet, NULL);
	//cmddetail:{"name":"miot_scheduleProperty","args":"[SIID] [PIID]",
	//cmddetail:"descr":"Which property holds the packed schedule list. Defaults to 3 6, as on the MOVA PF10 Pro.",
	//cmddetail:"fn":"MiotMCU_Cmd_ScheduleProperty","file":"driver/drv_miotMCU.c","requires":"",
	//cmddetail:"examples":"miot_scheduleProperty 3 6"}
	CMD_RegisterCommand("miot_scheduleProperty", MiotMCU_Cmd_ScheduleProperty, NULL);

	addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU started at %i baud", g_baudRate);
}

#endif // ENABLE_DRIVER_MIOTMCU
