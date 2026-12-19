[![Stand With Ukraine](https://raw.githubusercontent.com/vshymanskyy/StandWithUkraine/main/banner-direct-single.svg)](https://stand-with-ukraine.pp.ua)

# drv_miotMCU — Xiaomi MIoT serial protocol for OpenBeken

An OpenBeken driver implementing the **module (Wi-Fi) half of the Xiaomi MIoT serial
protocol**, so a device's own MCU can be driven locally instead of through the
vendor's cloud.

> **Status: working on hardware.** Properties map to channels, actions fire, the
> feeding schedule is readable and writable, and feed events reach Home Assistant
> with their trigger source. Developed against a MOVA PF10 Pro; see
> [What's left](#whats-left).

**Upstream status (December 2026):** OpenBeken has no merged MIoT driver. A general one
is proposed in
[OpenBK7231T_App#2352](https://github.com/openshwprojects/OpenBK7231T_App/pull/2352),
aimed at a Xiaomi fan. It does not cover actions, string properties or mapped events,
which this driver does. The aim is to contribute those rather than keep two drivers.

## The protocol

Plain ASCII, `\r`-terminated, 115200 8N1. **The MCU is the master**: it polls, the
module answers. Cloud commands therefore arrive as *replies* to the MCU's own polling
rather than as pushes.

```
MCU -> module   get_down                          poll, ~5 Hz
module -> MCU   down none                         nothing pending
module -> MCU   down action 3 1 1 2               invoke an action
module -> MCU   down get_properties 2 1 4 1       read properties
module -> MCU   down set_properties 3 2 0         write a property
MCU -> module   result <siid> <piid> <code> [value] ...
MCU -> module   properties_changed <siid> <piid> <value> ...
MCU -> module   event_occured <siid> <eiid> <piid> <value> ...
MCU -> module   net / time posix / model / version / mac      housekeeping
```

Dreame renames Xiaomi's `MIIO_` prefix to `DMIO_`. The driver sends neither; it reports its
state when the MCU asks with `net`.

### Two things that will bite an implementer

**The MCU retransmits unacknowledged pushes in a hot loop.** With nothing answering,
one `properties_changed` was resent **354 times in 6 seconds**. Every line must be
acked with `ok` promptly. This never appears in stock captures, because the real
module always answers — it only shows up once *you* are the module.

**In `result`, the value field is optional**, and its absence is positionally
indistinguishable from the start of the next tuple:

```
query   get_properties 4 1  4 2  5 1  5 2
result             4 1 0 0  4 2 0 0  5 1 0  5 2 0
                   └ 4 ──┘  └ 4 ──┘  └ 3 ┘  └ 3 ┘
```

Parsing positionally silently desynchronises and yields plausible nonsense. Parse
guided by the pairs that were requested, with backtracking.

## Repository layout

```
src/       drv_miotMCU.c / .h — the driver
patches/   install.sh — inject into an OpenBeken checkout (idempotent)
docker/    Dockerfile + build.sh — reproducible BL602 build, no system installs
tools/     miot_module_sim.py — the same protocol in Python, as a reference
docs/      build notes
```

## Quick start

```bash
OBK=/path/to/OpenBK7231T_App
git clone https://github.com/openshwprojects/OpenBK7231T_App.git "$OBK"
# The SDK (~1.5 GB) must exist before the pin and flash-chip patches run.
git -C "$OBK" submodule update --init --depth 1 sdk/OpenBL602

./patches/install.sh "$OBK"
./patches/bl602-uart-read64.sh "$OBK"
./patches/bl602-uart-pins.sh "$OBK"       # MOVA PF10 Pro pins; check your device
./docker/build.sh --src "$OBK" --clean-build
```

The default flash chip is `5e4015`, as on the PF10 Pro. Use `--flash-id` for another.
Opening the feeder, backing up the module and the first flash are covered in
[`mova-pf10-pro`](https://github.com/klevytskyi/mova-pf10-pro).

> **Tested on:** OpenBeken commit `c9d9cd89`. The version running on both feeders is
> the one before the 30-record limit, the `0 0` time reply and `miot_allowRaw` were
> added. Those changes, and the mapping and schedule checks
> added with them, compile but have not run on hardware yet.

On the device:

```
SetFlag 26 1        # use /dev/ttyS1, else the driver fights the log console
reboot
startDriver MiotMCU
```

`bl602-uart-read64.sh` fixes an OpenBeken bug: its BL602 UART callback throws away
any read of exactly 64 bytes, which a long schedule reply can produce.

### Safety rules in the driver

This hardware drops food in front of an animal, so doubtful commands are refused:

- Dispense and tare are ignored for 20 s after boot and after every MQTT reconnect,
  when retained messages replay. MQTT schedule writes are refused in that window too.
- A queued action is dropped after 5 s, and a second one is refused while one waits.
- `miot_send` and `miot_action` bypass these limits, so they are off until
  `miot_allowRaw 1`, reset on restart, and never work over MQTT.
- Mapped food actions are capped at 10 portions, and the action that erases all
  schedules cannot be mapped.
- Schedules that would never fire, or that overlap in the same minute, are refused.
- `down update_fw`, which puts the MCU into its bootloader, is never sent.
- Schedules hold at most 30 records of 1-10 portions. A 31st would corrupt the MCU's
  schedule count. An empty or invalid list is refused;
  `miot_scheduleSet clear` is the only way to erase it.

### Updating firmware over the network (BL602)

**OTA works on BL602, but not the way the UI suggests.** The `/ota_exec?host=<url>`
route -- the "enter a URL" box -- is a no-op here: `OTA_RequestDownloadFromHTTP` has
branches for BEKEN, ECR6600, W600/W800, XRADIO and REALTEK_NEW, and **none for
BL602**, so the request is logged and then silently does nothing. That failure mode
costs an hour if you assume the URL box works.

The path that does work is a plain **POST of the `.bin.xz.ota` payload**, which is
what the page's own uploader does:

```bash
curl -X POST --data-binary @OpenBL602_<ver>_OTA.bin.xz.ota http://<device>/api/ota
curl "http://<device>/index?restart=1"
```

A successful upload answers `{"size":<bytes>}`. Verify afterwards that the build
string actually changed -- that is the only proof the new image is running:

```bash
curl -s http://<device>/index | grep -oE 'dev_[a-z0-9_]+'
```

Verified on hardware: `dev_ctl2_172201` -> `dev_ota_000110`, with config, LittleFS
and the MQTT session all intact afterwards. Note the FW partition is dual-slot
(`addr0=0x010000`, `addr1=0x0d8000`), so a failed OTA falls back rather than
bricking.

### Making it survive a reboot

`startDriver` is not persistent. Put [`device/autoexec.bat`](device/autoexec.bat)
into the device's LittleFS and OpenBeken runs it at every boot:

```bash
curl -X POST --data-binary @device/autoexec.bat http://<device>/api/lfs/autoexec.bat
curl http://<device>/api/lfs/autoexec.bat        # read back to verify
```

A successful write answers `{"fname":"autoexec.bat","size":<bytes>}`. Check that it matches the file. A 404 on the read
means the build has no LittleFS.

The last line of that file restarts the module after 10 minutes without an MQTT
connection. This recovers a module that is running but disconnected, not one that
has frozen or lost power. While a broker is down, the module restarts about every
10 minutes; schedules stored in the MCU do not depend on MQTT. **Delete the line if
you do not use MQTT**, or the module will restart every 10 minutes.

> **A software `reboot` re-samples GPIO8.** If your boot-mode line is still wired,
> hold it low across the reboot or the module comes back in the ROM downloader
> instead of on the network.

Test with no hardware attached:

```
uartFakeHex 67 65 74 5F 64 6F 77 6E 0D      # "get_down\r"  -> expect "down none"
```

Clean up the Docker image when you're done — a single tag, nothing dangling:

```bash
./docker/build.sh --clean
```

## The Python reference

[`tools/miot_module_sim.py`](tools/miot_module_sim.py) implements the same module half
on a laptop, driving the MCU over a USB-UART adapter. It was used to **prove the
protocol on real hardware before any C was written** — commanding a dispense, reading
the bowl weight, taring the scale and enumerating the whole property space.

Worth keeping as an oracle: when the driver misbehaves, compare against a
known-working implementation of the same exchange.

## The UART pins will probably not be where OpenBeken expects

**This bites any BL602 device whose vendor muxed the MCU link off the default pins**,
which BL602 encourages since any peripheral can reach any GPIO.

`HAL_UART_Init` accepts `txOverride`/`rxOverride`, but **the BL602 implementation
ignores them entirely** — it only picks between `/dev/ttyS0` and `/dev/ttyS1`, whose
pins come from the SDK's *device tree*:

```
bfl_main.c:  vfs_uart_init(fdt, offset, uart_node, 2);
```

Stock tree:

| Device | rx | tx | baud |
|---|---|---|---|
| ttyS0 | GPIO7 | GPIO16 | 2000000 |
| ttyS1 | GPIO3 | GPIO4 | 115200 |

If neither matches your board, the driver will run happily and never see a byte.

`patches/bl602-uart-pins.sh` rewrites the ttyS1 node. Defaults suit the reference
device (`rx=1 tx=12`); pass your own as arguments. The device tree is compiled into
the flash image, so rebuild after changing it.

```bash
./patches/bl602-uart-pins.sh /path/to/OpenBK7231T_App [rx] [tx]
./patches/bl602-uart-pins.sh --restore /path/to/OpenBK7231T_App
```

Making `HAL_UART_Init` honour its own override arguments on BL602 would be a
worthwhile upstream fix — the signature already promises it.

## Changing a channel's type orphans its old Home Assistant entity

OpenBeken never deletes the previous discovery config when a channel changes
type, and the old topic is retained. The stale entity keeps working, because it
still points at the same live `~/<n>/get` topic — so it looks like a duplicate
that half-works rather than an obvious leftover.

Two of these appeared here: a `text` dispense box superseded by a `select`, and a
`ReadOnly` indicator light superseded by a `Toggle`.

They can only be cleared in the broker, by publishing an empty **retained**
payload to the old topic. Note the unique_id uses `CFG_GetDeviceName()` — the
*friendly* name with spaces replaced by underscores — not the short name:

```yaml
# Home Assistant, Developer Tools -> Actions
action: mqtt.publish
data:
  topic: homeassistant/text/MOVA_PF10_Pro_sensor_8/config
  payload: ""
  retain: true
```

## Two build traps that cost a day

Both produce an image that flashes and SHA256-verifies perfectly and then never runs.
Neither announces itself.

**The build silently reuses stale artifacts.** Without `--clean-build` the SDK will
repackage a previous compile — new `APP_VERSION`, same binary. This was caught only
because `USER_SW_VER` is compiled in: the image carried the *previous* build's version
string and zero occurrences of the current one, meaning the driver under development
had never been compiled in at all. Cheap check after every build:

```bash
strings -a OpenBL602_<ver>.bin | grep -c <ver>     # must be > 0
```

**The SDK emits one whole-flash image per flash chip, and shipping the wrong one fails
silently.** Images are named by JEDEC id; stock covers only GigaDevice and Winbond.
Flash a Winbond image onto a Zbit part and boot2 comes up but the app never does — no
console, no AP, indistinguishable from a dead module. Patching the boot header gets it
past the loader's validation and changes nothing, because boot2 and the app carry
their own flash support.

Teaching the SDK a new chip takes **two** edits; doing only the first changes nothing:

1. `image_conf/bl602/flash_select/<part>_<id>.conf` — chip parameters. Confs for ~65
   parts already ship under `tools/flash_tool/utils/flash/bl602/`, just not where
   image generation looks.
2. `image_conf/bl602/eflash_loader_cfg.conf`, key `flash_id` — the comma-separated
   list `flash_build.py` actually iterates. `flash_select/` is consulted **only** for
   ids in this list.

`docker/build.sh --flash-id ID` does both (default `5e4015`, the Zbit ZB25Q16B on the
reference module) and refuses to export a mismatched image rather than shipping one
that fails silently.

## Platform notes (BL602)

- `HAL_UART_Init` opens the fd **once**, so the baud rate cannot be changed at
  runtime. Init at 115200 and leave it.
- The log console is `ttyS0` at **2000000** baud on GPIO7/GPIO16. Marginal over
  flying leads — expect corrupted lines; fine for confirming health, not for a
  console session.
- Config flag **26** (`OBK_FLAG_USE_SECONDARY_UART`) selects `/dev/ttyS1` over
  `/dev/ttyS0`. Without it the driver collides with the log console.
- The quick tick runs at ~40 Hz, eight times the MCU's poll rate, so worst-case reply
  latency is ~25 ms — comfortably inside the retransmission window.
- The SDK ships its own **x86_64** RISC-V toolchain and links prebuilt `.a` blobs, so
  the Docker build is pinned to `linux/amd64` and runs emulated on Apple Silicon.

## What's left

- Set the MCU clock promptly after a restart.
- Expose the individual fault bits.
- Compare a schedule read-back with what was requested. Today it is only published.
- Contribute the general parts upstream.

## Reference device

Developed against a **MOVA PF10 Pro** pet feeder (internally Dreame AFF155,
`mova.feeder.q2401`) with an X-C13SG module (TG7100C, a BL602 clone). The full
reverse-engineering record — teardown, protocol captures, device map — lives in
[`mova-pf10-pro`](https://github.com/klevytskyi/mova-pf10-pro).

## License

MIT, for the files in this repository. A firmware image you build also contains
OpenBeken, the Bouffalo SDK and other third-party code under their own terms, so no
binaries are distributed here.
