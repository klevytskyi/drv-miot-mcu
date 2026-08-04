# OpenBeken BL602 build in Docker

Reproducible BL602 firmware builds for [OpenBK7231T_App](https://github.com/openshwprojects/OpenBK7231T_App)
with no toolchain installed on the host. Two files: `Dockerfile` and `build.sh`.

## Quick start

```sh
./build.sh --clone                    # clone OpenBeken, build the image, build firmware
./build.sh                            # rebuild after editing src/ (fast, SDK is cached)
./build.sh --variant berry            # the other BL602 row in upstream CI
./build.sh --src ~/code/OpenBK7231T_App --out ~/fw --version 1.0.0-miot
./build.sh --shell                    # poke around inside the container
```

Artifacts land in `artifacts/<APP_VERSION>/`:

| File | What it is |
|---|---|
| `OpenBL602_<ver>.bin` | application image — this is what OpenBeken publishes as *the* BL602 release binary |
| `OpenBL602_<ver>_OTA.bin` | uncompressed OTA payload |
| `OpenBL602_<ver>_OTA.bin.xz` | xz-compressed OTA payload |
| `OpenBL602_<ver>_OTA.bin.xz.ota` | xz payload + OTA header — the one the device's OTA endpoint wants |
| `OpenBL602_<ver>_whole_flash.bin` | boot2 + partition table + app, for flashing a blank/bricked module. `make bins` produces it but upstream never copies it out; this wrapper does |

## Cleanup

Exactly one image tag is created. To remove it:

```sh
docker rmi obk-bl602-builder:1
# or
./build.sh --clean
```

To also delete the ~1.5 GB SDK checkout inside your source tree and prune the
shared BuildKit cache:

```sh
./build.sh --clean --all
```

Disk cost, measured: **148 MB stored layers / 419 MB unpacked** for the image,
plus **~1.5 GB** for `<src>/sdk/OpenBL602` (a shallow submodule checkout that
lives in your source tree, not in the image). BuildKit keeps intermediate layers
in its build cache rather than as dangling images, so nothing else is left named
behind — `docker images | grep obk-bl602` should return nothing after cleanup.

## How it works

The image is deliberately thin: it has **no RISC-V compiler**. The OpenBL602 SDK
ships its own prebuilt `riscv64-unknown-elf-gcc 10.2.0` under
`toolchain/riscv/Linux/bin`, and `make_scripts_riscv/toolchain.mk` picks it up
via `uname`. The image only supplies a glibc host able to run those x86_64
binaries, plus `git`, `make`, and the Python modules
(`fdt`, `toml`, `configobj`, `pycryptodomex`) that `image_conf/flash_build.py`
imports to assemble the boot/partition/OTA images.

Inside, it runs the same command upstream CI runs:

```sh
make APP_VERSION=<ver> APP_NAME=OpenBL602 VARIANT="<variant>" OpenBL602
```

## Gotchas

- **The image is `linux/amd64`.** The bundled toolchain and the prebuilt SDK
  blobs (`libwifi.a`, the bl602 PHY libs) are x86_64-linux ELF. On Apple Silicon
  it runs under emulation — slower, but it is the only combination upstream
  tests. Upstream's own `docker/README.md` says the same.
- **The source mount path is fixed at `/OpenBK7231T_App`.** OpenBeken's Makefile
  writes absolute symlinks (`$(pwd)/src` → `sdk/.../shared/src`) into the SDK
  tree. Keeping the path constant keeps them valid across runs. They will look
  broken when you browse the checkout from the host — that is expected, and it
  also means you cannot mix container builds with host builds of the same tree.
- **Do not run OpenBeken's top-level `make clean`.** In its BL602 line the
  `clean` target forgets to pass `clean` to the SDK's make, so `make clean`
  actually starts a full BL602 build. Use `./build.sh --clean-build`, which
  removes `sdk/OpenBL602/customer_app/bl602_sharedApp/build_out` directly.
- The first run downloads the SDK submodule (~1.5 GB). Later runs reuse it.
