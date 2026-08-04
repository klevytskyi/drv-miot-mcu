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

// Longest line we will reassemble. Real MIoT lines are short
// ("down set_properties 3 2 0"), 128 leaves plenty of headroom.
#define MIOTMCU_LINE_SIZE		128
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

	// TODO parse and route to OBK channels via CHANNEL_Set. Note that a
	// channel left at ChType_Default is silently never published AND never
	// discovered, so every mapped channel needs an explicit CHANNEL_SetType:
	//   result <siid> <piid> <code> [value] ...
	//   properties_changed <siid> <piid> <value> ...
	//   event_occured <siid> <eiid> <piid> <value> ...
	// Beware: in "result" the value field is OPTIONAL, and its absence is
	// positionally indistinguishable from the start of the next tuple. Parse
	// guided by the pairs that were requested, not positionally.
	// TODO housekeeping needs real answers rather than a bare "ok":
	//   net         -> "cloud" / "local" / "uap" / "unprov" / "offline"
	//   time posix  -> "<unix seconds> <tz offset seconds>"
	//   model       -> "<miot model string>"
	//   version     -> "<firmware version>"
	//   mac         -> "<12 hex digits>"
	// Reporting anything other than a connected state may make the MCU refuse
	// to run its schedules, so "net" must not be left as a bare ack.
	// Until those exist, ack everything so the MCU stops retransmitting.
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
}

void MiotMCU_Init() {
	g_lineLen = 0;
	g_bLineOverflow = false;
	g_bHasPendingDown = false;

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

	addLogAdv(LOG_INFO, LOG_FEATURE_TUYAMCU, "MiotMCU started at %i baud", g_baudRate);
}

#endif // ENABLE_DRIVER_MIOTMCU
