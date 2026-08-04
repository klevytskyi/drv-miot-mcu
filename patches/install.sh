#!/usr/bin/env bash
# Inject drv_miotMCU into an OpenBeken checkout.
#
# Idempotent: safe to re-run after editing the driver, which is the normal
# iteration loop. Only the source copy actually changes on a re-run.
#
#   ./patches/install.sh /path/to/OpenBK7231T_App
#   ./patches/install.sh --uninstall /path/to/OpenBK7231T_App
#
set -euo pipefail

UNINSTALL=0
if [ "${1:-}" = "--uninstall" ]; then UNINSTALL=1; shift; fi
OBK="${1:-}"

if [ -z "$OBK" ] || [ ! -f "$OBK/src/driver/drv_main.c" ]; then
	echo "usage: $0 [--uninstall] /path/to/OpenBK7231T_App" >&2
	echo "  (that path must contain src/driver/drv_main.c)" >&2
	exit 1
fi

HERE="$(cd "$(dirname "$0")/.." && pwd)"
CFG="$OBK/src/obk_config.h"
MAIN="$OBK/src/driver/drv_main.c"

if [ "$UNINSTALL" = "1" ]; then
	rm -f "$OBK/src/driver/drv_miotMCU.c" "$OBK/src/driver/drv_miotMCU.h"
	# Drop our block from drv_main.c and the define from obk_config.h
	python3 - "$MAIN" "$CFG" <<'PY'
import re, sys
main, cfg = sys.argv[1], sys.argv[2]
t = open(main).read()
t = t.replace('#include "drv_miotMCU.h"\n', '')
t = re.sub(r'#if ENABLE_DRIVER_MIOTMCU\n.*?#endif\n', '', t, flags=re.S)
open(main, 'w').write(t)
c = open(cfg).read().replace('#define ENABLE_DRIVER_MIOTMCU 1\n', '')
open(cfg, 'w').write(c)
PY
	echo "uninstalled from $OBK"
	exit 0
fi

# 1. sources -- always overwritten, this is the iteration path
cp "$HERE/src/drv_miotMCU.c" "$HERE/src/drv_miotMCU.h" "$OBK/src/driver/"
echo "copied sources"

# 2 and 3. config define and registration, both idempotent
python3 - "$MAIN" "$CFG" <<'PY'
import re, sys
main, cfg = sys.argv[1], sys.argv[2]

ENTRY = '''#if ENABLE_DRIVER_MIOTMCU
	//drvdetail:{"name":"MiotMCU",
	//drvdetail:"title":"Xiaomi MIoT MCU",
	//drvdetail:"descr":"Implements the module (WiFi) half of the Xiaomi MIoT serial protocol - 115200 8N1, plain ASCII, CR terminated. The device MCU is the master and polls with get_down at about 5Hz; this driver answers it and bridges MIoT properties to OpenBeken channels.",
	//drvdetail:"requires":""}
	{ "MiotMCU",                             // Driver Name
	MiotMCU_Init,                            // Init
	MiotMCU_RunEverySecond,                  // onEverySecond
	NULL,                                    // appendInformationToHTTPIndexPage
	MiotMCU_RunFrame,                        // runQuickTick
	MiotMCU_Shutdown,                        // stopFunction
	NULL,                                    // onChannelChanged
	NULL,                                    // onHassDiscovery
	false,                                   // loaded
	},
#endif
'''

t = open(main).read()
changed = False
if '#include "drv_miotMCU.h"' not in t:
    # Anchor on any existing driver include so we land in the right block
    m = re.search(r'#include "drv_\w+\.h"\n', t)
    if not m:
        sys.exit("could not find a driver include to anchor on in drv_main.c")
    t = t[:m.end()] + '#include "drv_miotMCU.h"\n' + t[m.end():]
    changed = True
if 'ENABLE_DRIVER_MIOTMCU' not in t:
    # Insert as the FIRST entry, immediately after the table opens.
    # Not before the closing brace: the last entry in this table has no
    # trailing comma, so appending after it produces "} {" and fails to
    # compile. Every entry carries its own trailing comma, so going first
    # is always valid.
    m = re.search(r'driver_t g_drivers\[\] = \{\n', t)
    if not m:
        sys.exit("could not locate the driver table in drv_main.c -- add the "
                 "entry by hand, see patches/README.md")
    t = t[:m.end()] + ENTRY + t[m.end():]
    changed = True
if changed:
    open(main, 'w').write(t)
    print("registered in drv_main.c")
else:
    print("drv_main.c already registered, left alone")

c = open(cfg).read()
if 'ENABLE_DRIVER_MIOTMCU' in c:
    print("obk_config.h already has the define, left alone")
else:
    m = re.search(r'#elif PLATFORM_BL602\n', c)
    if not m:
        sys.exit("could not find the PLATFORM_BL602 block in obk_config.h")
    c = c[:m.end()] + '#define ENABLE_DRIVER_MIOTMCU 1\n' + c[m.end():]
    open(cfg, 'w').write(c)
    print("enabled for BL602 in obk_config.h")
PY

echo
echo "done. build with:  ./docker/build.sh --src $OBK"
