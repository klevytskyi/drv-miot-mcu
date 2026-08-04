#!/usr/bin/env bash
# Re-point the BL602 secondary UART (/dev/ttyS1) at the GPIOs a given board
# actually uses for its MCU link.
#
# WHY THIS IS NEEDED
#
# OpenBeken's HAL_UART_Init takes txOverride/rxOverride arguments, but the BL602
# implementation ignores them completely -- it only chooses between /dev/ttyS0
# and /dev/ttyS1, and their pins come from the SDK's device tree, not from code:
#
#     bfl_main.c:  vfs_uart_init(fdt, offset, uart_node, 2);
#
# The stock device tree gives:
#
#     ttyS0   rx=7  tx=16   (BL602 default UART0, 2000000 baud)
#     ttyS1   rx=3  tx=4    (115200 baud)
#
# A vendor that muxes its MCU link onto other GPIOs -- which BL602 allows, since
# any peripheral can reach any pin -- leaves OpenBeken unable to talk to it at
# all. Editing the device tree is the fix; no HAL patching required.
#
# On the MOVA PF10 Pro (Dreame AFF155) the module's UART reaches the N32G435 on
# module pads 9 and 10, which are GPIO12 and GPIO1:
#
#     module transmits on GPIO12 (pad 9)  -> MCU PB7 = USART1_RX   => tx = 12
#     module receives  on GPIO1  (pad 10) <- MCU PB6 = USART1_TX   => rx = 1
#
# Hence the defaults below. Baud is already 115200 in the stock tree.
#
#   ./patches/bl602-uart-pins.sh /path/to/OpenBK7231T_App [rx] [tx]
#   ./patches/bl602-uart-pins.sh --restore /path/to/OpenBK7231T_App
#
set -euo pipefail

RESTORE=0
if [ "${1:-}" = "--restore" ]; then RESTORE=1; shift; fi
OBK="${1:-}"
RX="${2:-1}"
TX="${3:-12}"

SDK="$OBK/sdk/OpenBL602"
if [ -z "$OBK" ] || [ ! -d "$SDK" ]; then
	echo "usage: $0 [--restore] /path/to/OpenBK7231T_App [rx] [tx]" >&2
	echo "  (that path must contain sdk/OpenBL602)" >&2
	exit 1
fi

# The build uses the 40M device tree. Patch every copy that matches, since the
# SDK ships the same file in several places and which one is consumed depends on
# the app directory.
# NOTE: no mapfile/readarray here -- macOS ships bash 3.2, which lacks both.
DTS_LIST=$(find "$SDK" -name "bl_factory_params_IoTKitA_40M.dts" 2>/dev/null)
if [ -z "$DTS_LIST" ]; then
	echo "no 40M device tree found under $SDK" >&2
	exit 1
fi

echo "$DTS_LIST" | while IFS= read -r f; do
	[ -n "$f" ] || continue
	if [ "$RESTORE" = "1" ]; then
		if [ -f "$f.orig" ]; then
			mv "$f.orig" "$f"
			echo "restored $f"
		fi
		continue
	fi
	[ -f "$f.orig" ] || cp "$f" "$f.orig"
	python3 - "$f" "$RX" "$TX" <<'PY'
import re, sys
path, rx, tx = sys.argv[1], sys.argv[2], sys.argv[3]
t = open(path).read()
# Narrow to the ttyS1 node so ttyS0 (the log console) is left alone
m = re.search(r'(uart@4000A100\s*\{.*?pin\s*\{)(.*?)(\})', t, re.S)
if not m:
    sys.exit(f"could not find the ttyS1 pin block in {path}")
block = re.sub(r'rx\s*=\s*<\d+>', f'rx = <{rx}>', m.group(2))
block = re.sub(r'tx\s*=\s*<\d+>', f'tx = <{tx}>', block)
open(path, 'w').write(t[:m.start(2)] + block + t[m.end(2):])
print(f"patched {path}: ttyS1 rx=<{rx}> tx=<{tx}>")
PY
done

if [ "$RESTORE" = "0" ]; then
	echo
	echo "ttyS1 now points at rx=GPIO$RX tx=GPIO$TX."
	echo "Remember 'SetFlag 26 1' on the device so the driver uses ttyS1,"
	echo "and rebuild -- the device tree is compiled into the flash image."
fi
