#!/usr/bin/env bash
# Fix OpenBeken's BL602 UART receive callback, which DISCARDS any read that
# returns exactly 64 bytes (it needs the last byte of its buffer for a NUL used
# only by a log line). A five-record MIoT schedule reply is already 66 bytes.
#   ./patches/bl602-uart-read64.sh /path/to/OpenBK7231T_App      (idempotent)
set -euo pipefail
F=$(find "${1:?usage: $0 /path/to/OpenBK7231T_App}/src" -name hal_uart_bl602.c | head -1)
[ -n "$F" ] || { echo "hal_uart_bl602.c not found" >&2; exit 1; }
python3 - "$F" <<'PY'
import sys
p = sys.argv[1]; s = open(p).read()
i = s.find('static void console_cb_read(')
if i < 0:
    sys.exit('console_cb_read not found, not patched')
j = s.index('\n}', i)
head, s, tail = s[:i], s[i:j], s[j:]
if 'char buffer[64 + 1];' in s:
    print('already patched'); sys.exit(0)
for a, b in (('char buffer[64];', 'char buffer[64 + 1];'),
             ('ret = aos_read(fd, buffer, sizeof(buffer));', 'ret = aos_read(fd, buffer, sizeof(buffer) - 1);')):
    if s.count(a) != 1:
        sys.exit('unexpected source, not patched: ' + a)
    s = s.replace(a, b)
open(p, 'w').write(head + s + tail); print('patched', p)
PY
