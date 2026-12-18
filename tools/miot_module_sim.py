#!/usr/bin/env python3
"""Impersonate the X-C13SG module and drive the feeder's MCU directly.

The MCU is the master: it polls `get_down` roughly five times a second and acts on
whatever the module answers. Answer those polls ourselves and we control the feeder
over the same channel the vendor's cloud uses -- with no firmware written and no
flash written.

This is the cheapest way to validate everything before committing to an OpenBeken
driver: if a dispense works from here, the protocol understanding is correct and the
firmware becomes a port of logic already proven on hardware.

WIRING
------
Park the real module in ROM download mode first: hold GPIO8 (pad 2) high through
10k and power-cycle. The ROM uses only UART0 on pads 6/7, so pads 9 and 10 go
high-impedance and we can drive them without contention.

    adapter RX  <- module pad 10   (MCU transmits: polls)
    adapter TX  -> module pad 9    (MCU receives: our answers)
    adapter GND -> board ground
    adapter set to 3.3V

Driving pad 9 while the real module is *running* would put two outputs in
opposition. Confirm the module is parked before connecting TX.

USAGE
-----
    ./miot_module_sim.py -p PORT --monitor                 answer polls, log everything
    ./miot_module_sim.py -p PORT --get 2 1 4 1             read properties
    ./miot_module_sim.py -p PORT --enumerate               map the whole siid/piid space
    ./miot_module_sim.py -p PORT --set 3 2 0               write a property (light off)
    ./miot_module_sim.py -p PORT --dispense 1 --i-mean-it  DISPENSES REAL FOOD

Requires pyserial. See docs/protocol/miot-serial.md and docs/protocol/device-map.md.
"""

import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is required:  pip install pyserial")

# Identity we present to the MCU. Values captured from the stock module so the
# MCU sees exactly what it expects.
MODEL = "mova.feeder.q2401"
VERSION = '["product id":10526,"version":1.6.10_1031]'
MAC = "020000000001"          # placeholder; the MCU only echoes it
TZ_OFFSET = 10800             # UTC+3, as the stock module reported

CR = b"\r"


class MiotModule:
    """The module half of the MIoT serial protocol."""

    def __init__(self, port, baud=115200, verbose=True, net_state="cloud"):
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.verbose = verbose
        self.net_state = net_state
        self.queue = []            # downstream commands awaiting a get_down
        self.results = []          # `result ...` lines received
        self.events = []           # properties_changed / event_occured received
        self._buf = bytearray()
        self._drain()

    def _drain(self):
        """Discard anything buffered so we start on a clean frame boundary."""
        self.ser.reset_input_buffer()
        deadline = time.monotonic() + 1.0
        last = time.monotonic()
        while time.monotonic() < deadline:
            if self.ser.read(4096):
                last = time.monotonic()
            elif time.monotonic() - last > 0.05:
                break

    def _log(self, direction, text):
        if self.verbose:
            print(f"  {direction} {text}", flush=True)

    def _send(self, text):
        self.ser.write(text.encode() + CR)
        self.ser.flush()
        self._log("->", text)

    def _readline(self, timeout=0.3):
        """Read one CR-terminated line from the MCU, or None on timeout."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = self.ser.read(256)
            if chunk:
                self._buf.extend(chunk)
                if CR in self._buf:
                    line, _, rest = bytes(self._buf).partition(CR)
                    self._buf = bytearray(rest)
                    return line.decode("ascii", "replace").strip()
        return None

    # -- the poll loop -----------------------------------------------------

    def pump(self, seconds):
        """Service the MCU for a while, answering whatever it asks."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            line = self._readline(timeout=0.1)
            if line:
                self.handle(line)

    def handle(self, line):
        """Answer one MCU request. This is the whole module half."""
        self._log("<-", line)
        head = line.split(" ", 1)[0]

        if head == "get_down":
            # The poll. Hand over a queued command, or say nothing is pending.
            self._send(self.queue.pop(0) if self.queue else "down none")

        elif head == "result":
            # Outcome of a downstream command we issued.
            self.results.append(line)
            self._send("ok")

        elif head in ("properties_changed", "event_occured"):
            # Unsolicited state push -- the live telemetry an integration wants.
            self.events.append(line)
            self._send("ok")

        elif head == "net":
            # Report a plausible network state. A feeder whose MCU believes it is
            # offline may refuse to run its schedules.
            self._send(self.net_state)

        elif head == "time":
            if "posix" in line:
                self._send(f"{int(time.time())} {TZ_OFFSET}")
            else:
                self._send(time.strftime("%Y-%m-%d %H:%M:%S"))

        elif head == "model":
            self._send(MODEL)
        elif head == "version":
            self._send(VERSION)
        elif head == "mac":
            self._send(MAC)
        elif head == "mcu_version":
            self._send("ok")
        elif head in ("error", "ble_config"):
            self._send("ok")
        else:
            # Unknown request: acknowledge rather than stall the MCU, and record
            # it -- an unrecognised command is a finding, not a nuisance.
            self._log("??", f"unhandled: {line!r}")
            self._send("ok")

    # -- issuing commands --------------------------------------------------

    def request(self, down_cmd, wait=4.0):
        """Queue a downstream command and return the `result` it produces."""
        before = len(self.results)
        self.queue.append(down_cmd)
        end = time.monotonic() + wait
        while time.monotonic() < end:
            line = self._readline(timeout=0.1)
            if line:
                self.handle(line)
            if len(self.results) > before:
                return self.results[-1]
        return None

    def announce_online(self):
        """Tell the MCU the network came up, as the stock module does at boot."""
        for state in ("offline", "local", "cloud"):
            self.queue.append(f"down DMIO_net_change {state}")
        self.pump(2.0)


def parse_result(line, expected=None):
    """`result <siid> <piid> <code> [value] ...` -> [(siid, piid, code, value)].

    The value field is **optional**, and its absence is positionally
    indistinguishable from the start of the next tuple. Real example:

        query   get_properties 4 1  4 2  5 1  5 2
        result             4 1 0 0  4 2 0 0  5 1 0  5 2 0
                           └ 4 ──┘  └ 4 ──┘  └ 3 ┘  └ 3 ┘

    So parse guided by the (siid, piid) pairs we asked for, backtracking when a
    reading fails to consume the line exactly. Without `expected`, fall back to
    assuming every tuple carries a value.
    """
    if not line or not line.startswith("result"):
        return []
    t = line.split()[1:]

    if expected:
        def rec(i, n):
            if n == len(expected):
                return [] if i == len(t) else None
            if i + 3 > len(t):
                return None
            try:
                siid, piid, code = int(t[i]), int(t[i + 1]), int(t[i + 2])
            except ValueError:
                return None
            if (siid, piid) != tuple(expected[n]):
                return None
            if i + 3 < len(t):                       # try consuming a value
                rest = rec(i + 4, n + 1)
                if rest is not None:
                    return [(siid, piid, code, t[i + 3])] + rest
            rest = rec(i + 3, n + 1)                 # try without one
            if rest is not None:
                return [(siid, piid, code, None)] + rest
            return None
        return rec(0, 0) or []

    out, i = [], 0
    while i + 3 <= len(t):
        try:
            siid, piid, code = int(t[i]), int(t[i + 1]), int(t[i + 2])
        except ValueError:
            break
        out.append((siid, piid, code, t[i + 3] if i + 3 < len(t) else None))
        i += 4
    return out


def cmd_enumerate(m, max_siid, max_piid, batch):
    """Sweep the property space. -4003 means the property does not exist."""
    print(f"\nsweeping siid 1-{max_siid} x piid 1-{max_piid} "
          f"({batch} pairs per query)\n")
    found = []
    pairs = [(s, p) for s in range(1, max_siid + 1)
             for p in range(1, max_piid + 1)]
    for i in range(0, len(pairs), batch):
        chunk = pairs[i:i + batch]
        args = " ".join(f"{s} {p}" for s, p in chunk)
        res = m.request(f"down get_properties {args}", wait=3.0)
        for siid, piid, code, val in parse_result(res, expected=chunk):
            if code == 0:
                found.append((siid, piid, val))
                print(f"   siid {siid:>2} piid {piid:>2}  = {val}")
    print(f"\n{len(found)} properties exist:")
    by_s = {}
    for s, p, v in found:
        by_s.setdefault(s, []).append((p, v))
    for s in sorted(by_s):
        print(f"   siid {s}: " + ", ".join(f"p{p}={v}" for p, v in sorted(by_s[s])))
    return found


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", required=True, help="serial device")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-q", "--quiet", action="store_true", help="suppress traffic log")
    ap.add_argument("--monitor", type=float, nargs="?", const=30.0, metavar="SEC",
                    help="answer polls and log, doing nothing else")
    ap.add_argument("--get", type=int, nargs="+", metavar="N",
                    help="read properties: siid piid [siid piid ...]")
    ap.add_argument("--set", type=str, nargs=3, metavar=("SIID", "PIID", "VALUE"),
                    help="write one property")
    ap.add_argument("--action", type=int, nargs="+", metavar="N",
                    help="invoke: siid aiid [piid value ...]")
    ap.add_argument("--dispense", type=int, metavar="PORTIONS",
                    help="dispense N portions (needs --i-mean-it)")
    ap.add_argument("--i-mean-it", action="store_true",
                    help="confirm releasing food or replacing schedules")
    ap.add_argument("--enumerate", action="store_true",
                    help="map the whole siid/piid space")
    ap.add_argument("--max-siid", type=int, default=10)
    ap.add_argument("--max-piid", type=int, default=20)
    ap.add_argument("--batch", type=int, default=8, help="pairs per get_properties")
    args = ap.parse_args()

    # 3/1 and 3/2 both release food; the MCU itself has no upper limit.
    portions = args.dispense
    if args.action and args.action[:2] in ([3, 1], [3, 2]):
        if len(args.action) != 4:
            sys.exit("food actions need exactly: siid aiid piid portions")
        portions = args.action[3]
    if portions is not None:
        if not args.i_mean_it:
            sys.exit("this releases real food into the bowl. "
                     "Add --i-mean-it if that is what you want.")
        if not 1 <= portions <= 10:
            sys.exit("portions must be 1-10")
    if args.action and args.action[:2] == [6, 2] and not args.i_mean_it:
        sys.exit("6/2 resets the feeder and can erase every schedule. Add --i-mean-it.")
    if args.set and args.set[:2] == ["3", "6"]:
        if not args.i_mean_it:
            sys.exit("3/6 replaces every schedule. Add --i-mean-it.")
        raw = args.set[2].strip('"')
        if len(raw) % 10 or len(raw) > 300 or any(c not in "0123456789ABCDEF" for c in raw):
            sys.exit("3/6 takes 0-30 records of 10 uppercase hex digits")

    m = MiotModule(args.port, args.baud, verbose=not args.quiet)
    print(f"impersonating the module on {args.port} @ {args.baud}", flush=True)

    # Settle in and let the MCU see a healthy, online peer.
    m.pump(1.0)
    m.announce_online()

    if args.monitor is not None:
        print(f"\nmonitoring {args.monitor:.0f}s -- press the feed button, "
              f"watch the events\n")
        m.pump(args.monitor)

    elif args.get:
        if len(args.get) % 2:
            sys.exit("--get needs pairs: siid piid [siid piid ...]")
        args_s = " ".join(str(x) for x in args.get)
        pairs = list(zip(args.get[0::2], args.get[1::2]))
        res = m.request(f"down get_properties {args_s}")
        print(f"\n{res}")
        for s, p, c, v in parse_result(res, expected=pairs):
            note = "" if c == 0 else f"  <-- error {c}"
            print(f"   siid {s} piid {p} = {v}{note}")

    elif args.set:
        s, p, v = args.set
        res = m.request(f"down set_properties {s} {p} {v}")
        print(f"\n{res}")

    elif args.action:
        a = " ".join(str(x) for x in args.action)
        res = m.request(f"down action {a}")
        print(f"\n{res}")

    elif args.dispense is not None:
        print(f"\ndispensing {args.dispense} portion(s)...")
        res = m.request(f"down action 3 1 1 {args.dispense}", wait=8.0)
        print(f"\nresult: {res}")
        m.pump(6.0)          # collect the properties_changed / event that follow
        print("\nstate pushed by the MCU afterwards:")
        for e in m.events[-10:]:
            print(f"   {e}")

    elif args.enumerate:
        cmd_enumerate(m, args.max_siid, args.max_piid, args.batch)

    else:
        ap.error("pick one of --monitor / --get / --set / --action / "
                 "--dispense / --enumerate")

    if m.events and args.monitor is not None:
        print(f"\n{len(m.events)} state push(es) seen:")
        for e in m.events:
            print(f"   {e}")


if __name__ == "__main__":
    main()
