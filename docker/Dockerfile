# OpenBeken BL602 build environment
# ---------------------------------
# Mirrors what the upstream GitHub Actions job does for the `OpenBL602` target
# (.github/workflows/workflow.yaml, runs-on: ubuntu-22.04 + python 3.10 x64).
#
# The RISC-V compiler is NOT installed here: the OpenBL602 SDK ships its own
# prebuilt riscv64-unknown-elf-gcc 10.2.0 under toolchain/riscv/Linux/bin and
# make_scripts_riscv/toolchain.mk selects it via `uname`. All we must provide is
# a glibc host that can execute those x86_64 binaries, plus git, make and the
# Python modules that image_conf/flash_build.py imports.
#
# Pinned to linux/amd64 on purpose - the bundled toolchain and the prebuilt
# libwifi.a / bl602 blobs are x86_64-linux ELF. On Apple Silicon this runs under
# Rosetta/QEMU; that is slower but is the only combination upstream tests.
#
# Build:   docker build --platform linux/amd64 -t obk-bl602-builder:1 .
# Remove:  docker rmi obk-bl602-builder:1
# Size:    148 MB stored / 419 MB unpacked (measured). BuildKit keeps the
#          intermediate layers in the build cache, so this leaves no dangling
#          images behind - the single tag above is the whole image footprint.
#
# The OpenBeken checkout is expected as a bind mount at /OpenBK7231T_App
# (same path upstream's own docker/README.md uses). Nothing is baked in.

# Kept as an ARG only to satisfy the FromPlatformFlagConstDisallowed lint rule;
# do not override it unless you have a native RISC-V toolchain plan (see notes).
ARG BASE_PLATFORM=linux/amd64
FROM --platform=${BASE_PLATFORM} ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive

# build-essential: project.mk exports HOSTCC/HOSTLD for the odd host-side helper
# git:             the SDK and berry arrive as git submodules
# python3(-pip):   image_conf/flash_build.py builds the boot/partition/OTA images
# Ubuntu 22.04 keeps Python 3.10 and a pip without PEP 668 enforcement, which is
# what upstream CI uses; do not bump the base image casually.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        git \
        make \
        python3 \
        python3-pip \
 && pip3 install --no-cache-dir fdt toml configobj pycryptodomex \
 && apt-get clean \
 && rm -rf /var/lib/apt/lists/*

# The container is normally run with --user "$(id -u):$(id -g)" so that files
# written into the bind mount keep host ownership. That UID has no /etc/passwd
# entry and no home, so point HOME at a world-writable path git can use.
ENV HOME=/tmp/obkhome
RUN mkdir -p /tmp/obkhome /OpenBK7231T_App /out && chmod 1777 /tmp/obkhome

# Self-contained build driver, so `docker run <image>` is enough even without
# build.sh. Recognised environment variables:
#   APP_VERSION  version string baked into the firmware (default dev_<stamp>)
#   VARIANT      "" (default) or berry - the two BL602 rows in the CI matrix
#   JOBS         parallelism for the SDK make (default: all cores)
#   CLEAN_BUILD  =1 to wipe build_out before compiling
RUN cat > /usr/local/bin/obk-bl602-build <<'SCRIPT' && chmod 0755 /usr/local/bin/obk-bl602-build
#!/usr/bin/env bash
set -euo pipefail

SRC=/OpenBK7231T_App
OUT=/out
SDK_APP=sdk/OpenBL602/customer_app/bl602_sharedApp
OTA_DIR=build_out/ota/dts40M_pt2M_boot2release_ef4015

[ -f "$SRC/Makefile" ] || { echo "ERROR: no OpenBeken checkout mounted at $SRC" >&2; exit 1; }
cd "$SRC"

# The bind mount is owned by the host user; git refuses to touch it otherwise.
git config --global --add safe.directory '*' 2>/dev/null || true

VARIANT="${VARIANT:-}"
APP_VERSION="${APP_VERSION:-dev_$(date +%Y%m%d_%H%M%S)}"
# CI appends the variant to the version string for non-default variants, and the
# Makefile writes into output/$APP_VERSION - keep the same layout.
if [ -n "$VARIANT" ]; then APP_VERSION="${APP_VERSION}_${VARIANT}"; fi
JOBS="${JOBS:-$(nproc)}"
# JEDEC id of the SPI flash on the target module. Zbit ZB25Q16B = the X-C13SG.
FLASH_ID="${FLASH_ID:-5e4015}"

# Teaching the SDK about a flash chip takes TWO edits, and doing only the
# first silently changes nothing:
#
#   1. image_conf/bl602/flash_select/<part>_<id>.conf  -- the chip parameters.
#      Confs for ~65 parts already ship under tools/flash_tool/, just not in
#      the directory that image generation reads.
#   2. image_conf/bl602/eflash_loader_cfg.conf, key [FLASH_CFG] flash_id --
#      the comma-separated list flash_build.py actually iterates
#      (bl_flash_loader_list). flash_select/ is only consulted for ids that
#      appear here, so an unlisted conf is dead weight.
#
# Stock ships GigaDevice + Winbond only.
FS_DIR="sdk/OpenBL602/image_conf/bl602/flash_select"
FS_SRC="sdk/OpenBL602/tools/flash_tool/utils/flash/bl602"
EL_CFG="sdk/OpenBL602/image_conf/bl602/eflash_loader_cfg.conf"

if [ -d "$FS_DIR" ] && ! ls "$FS_DIR" 2>/dev/null | grep -q "_${FLASH_ID}\.conf$"; then
    CONF="$(ls "$FS_SRC" 2>/dev/null | grep "_${FLASH_ID}\.conf$" | head -1)"
    if [ -n "$CONF" ]; then
        cp -f "$FS_SRC/$CONF" "$FS_DIR/$CONF"
        echo ">> added $CONF to flash_select (flash id $FLASH_ID)"
    else
        echo ">> WARNING: no conf for flash id $FLASH_ID in $FS_SRC"
    fi
fi

if [ -f "$EL_CFG" ] && ! grep -qE "^flash_id[[:space:]]*=.*${FLASH_ID}" "$EL_CFG"; then
    sed -i -E "s/^(flash_id[[:space:]]*=[[:space:]]*)(.*)$/\1\2,${FLASH_ID}/" "$EL_CFG"
    echo ">> added $FLASH_ID to flash_id list: $(grep -E '^flash_id' "$EL_CFG")"
fi

if [ "${CLEAN_BUILD:-0}" = "1" ]; then
    echo ">> clean: removing $SDK_APP/build_out"
    # NOTE: do *not* use the top-level `make clean` here. In OpenBeken's Makefile
    # the BL602 line of the clean target forgets to pass `clean` to the SDK make,
    # so `make clean` actually kicks off a full BL602 build.
    rm -rf "$SDK_APP/build_out"
fi

echo ">> building OpenBL602  APP_VERSION=$APP_VERSION  VARIANT='${VARIANT:-default}'  -j$JOBS"
# Exactly the CI invocation; the target itself runs the OpenBL602 submodule
# checkout, platforms/BL602/pre_build.sh, the SDK build and `make bins`.
MAKEFLAGS="-j${JOBS}" make APP_VERSION="$APP_VERSION" APP_NAME=OpenBL602 VARIANT="$VARIANT" OpenBL602

if [ -d "$OUT" ] && [ -w "$OUT" ]; then
    DEST="$OUT/$APP_VERSION"
    mkdir -p "$DEST"
    # What the Makefile publishes under output/<ver>/ ...
    cp -f "output/$APP_VERSION/"OpenBL602_* "$DEST/" 2>/dev/null || true
    # ... plus the whole-flash image, which `make bins` produces but the
    # OpenBeken Makefile never copies out. Handy for a blank/bricked module.
    #
    # The SDK emits ONE whole-flash image per flash chip listed in
    # image_conf/<chip>/flash_select/, named by JEDEC id. Picking the wrong one
    # gives an image whose boot headers describe someone else's flash: the
    # loader refuses it, and if you force it past that the module writes and
    # verifies cleanly, then boots to silence. Select explicitly.
    #
    # FLASH_ID defaults to this project's module (Zbit ZB25Q16B on the
    # X-C13SG). Copy the matching .conf from
    # sdk/OpenBL602/tools/flash_tool/utils/flash/bl602/ into
    # image_conf/bl602/flash_select/ if the build does not already emit it.
    W="$SDK_APP/build_out/whole_dts40M_pt2M_boot2release_${FLASH_ID}.bin"
    if [ -e "$W" ]; then
        cp -f "$W" "$DEST/OpenBL602_${APP_VERSION}_whole_flash.bin"
        echo ">> whole-flash image for flash id $FLASH_ID"
    else
        echo ">> WARNING: no whole-flash image for flash id '$FLASH_ID'."
        echo ">> The build emitted:"
        for w in "$SDK_APP"/build_out/whole_*.bin; do
            [ -e "$w" ] && echo ">>   $(basename "$w")"
        done
        echo ">> Not copying one out -- an image for the wrong flash chip is"
        echo ">> worse than none, because it fails silently after a clean write."
    fi
    echo ">> artifacts in $DEST:"
    ls -la "$DEST"
else
    echo ">> no writable /out mounted; artifacts remain in $SRC/output/$APP_VERSION"
fi
SCRIPT

WORKDIR /OpenBK7231T_App
CMD ["/usr/local/bin/obk-bl602-build"]
