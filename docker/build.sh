#!/usr/bin/env bash
#
# build.sh - build OpenBeken for BL602 inside a throwaway Docker container.
#
# Nothing is installed on the host. Exactly one image tag is created
# (obk-bl602-builder:1) and `./build.sh --clean` removes it again.
#
set -euo pipefail

IMAGE="obk-bl602-builder:1"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PLATFORM="linux/amd64"          # the SDK toolchain is x86_64-linux only
MOUNT="/OpenBK7231T_App"        # fixed in-container path; see note in usage
REPO_URL="https://github.com/openshwprojects/OpenBK7231T_App.git"

SRC="${OBK_SRC:-$HERE/OpenBK7231T_App}"
OUT="${OBK_OUT:-$HERE/artifacts}"
APP_VERSION=""
VARIANT=""
JOBS=""
CLEAN_BUILD=0
FLASH_ID="${FLASH_ID:-5e4015}"   # Zbit ZB25Q16B on the X-C13SG module
DO_SHELL=0
DO_CLONE=0
DO_CHECK=0
DO_CLEAN=0
CLEAN_ALL=0

usage() {
cat <<'EOF'
Usage: ./build.sh [options]

Build:
  --src DIR        OpenBeken checkout to build (default: ./OpenBK7231T_App,
                   override with $OBK_SRC). Mounted read-write.
  --out DIR        where artifacts are copied (default: ./artifacts, $OBK_OUT)
  --clone          git clone OpenBK7231T_App into --src if it is not there yet
  --version VER    APP_VERSION string (default: dev_<timestamp>)
  --variant NAME   "" (default) or "berry" - the two BL602 rows in upstream CI
  --flash-id ID    JEDEC id of the module's SPI flash (default 5e4015, the Zbit
                   ZB25Q16B on the X-C13SG). The SDK emits one whole-flash image
                   per chip; exporting the wrong one yields an image that writes
                   and verifies cleanly, then boots to silence.
  --jobs N         parallel jobs for the outer make. Note the OpenBeken Makefile
                   hardcodes `-j $(nproc)` for the SDK build itself, so to really
                   throttle it, limit the container instead (docker --cpus).
  --clean-build    wipe the SDK build_out before compiling (does NOT re-clone
                   the SDK, so it stays fast)
  --shell          drop into an interactive shell in the container instead

Housekeeping:
  --check          validate the Dockerfile only (docker build --check)
  --clean          docker rmi obk-bl602-builder:1   (that is the whole footprint)
  --clean --all    additionally delete the ~1.5 GB SDK checkout under --src and
                   prune the shared BuildKit cache

Artifacts land in <out>/<APP_VERSION>/:
  OpenBL602_<ver>.bin                 application image (what OpenBeken releases)
  OpenBL602_<ver>_OTA.bin[.xz][.xz.ota]  OTA payloads, .xz.ota is the one the
                                      device's OTA endpoint expects
  OpenBL602_<ver>_whole_flash.bin     boot2 + partition table + app, i.e. the
                                      full-flash image for a blank module

Disk cost (measured):
  image            148 MB as stored layers / 419 MB unpacked rootfs
                   (amd64 ubuntu:22.04 + build-essential + 4 python modules)
  SDK checkout     ~1.5 GB inside <src>/sdk/OpenBL602 - shallow, fetched once,
                   NOT part of the image; this is the bulk of the footprint
  BuildKit cache   a few hundred MB, shared with your other docker builds

Notes:
  * The source is always mounted at /OpenBK7231T_App because OpenBeken's Makefile
    bakes absolute symlinks ($(pwd)/src -> sdk/.../shared/src) into the SDK tree.
    Keeping the path fixed means those symlinks stay valid across runs. They will
    look broken when browsing the checkout from the host - that is expected.
  * The image is linux/amd64. On Apple Silicon it runs under emulation, which is
    what upstream's own docker/README.md recommends too.
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --src)         SRC="$2"; shift 2 ;;
        --out)         OUT="$2"; shift 2 ;;
        --version)     APP_VERSION="$2"; shift 2 ;;
        --variant)     VARIANT="$2"; shift 2 ;;
        --jobs|-j)     JOBS="$2"; shift 2 ;;
        --flash-id)    FLASH_ID="$2"; shift 2 ;;
        --clone)       DO_CLONE=1; shift ;;
        --clean-build) CLEAN_BUILD=1; shift ;;
        --shell)       DO_SHELL=1; shift ;;
        --check)       DO_CHECK=1; shift ;;
        --clean)       DO_CLEAN=1; shift ;;
        --all)         CLEAN_ALL=1; shift ;;
        -h|--help)     usage; exit 0 ;;
        *)             echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

command -v docker >/dev/null 2>&1 || { echo "ERROR: docker not found in PATH" >&2; exit 1; }

# ---------------------------------------------------------------- cleanup ----
if [ "$DO_CLEAN" = "1" ]; then
    echo ">> removing image $IMAGE"
    docker rmi "$IMAGE" 2>/dev/null || echo "   (not present)"
    # BuildKit keeps intermediate layers in the build cache rather than as
    # dangling images, so there is normally nothing else named to remove.
    dangling="$(docker images -f dangling=true -q 2>/dev/null || true)"
    [ -n "$dangling" ] && echo ">> note: unrelated dangling images exist; 'docker image prune' clears them"
    if [ "$CLEAN_ALL" = "1" ]; then
        if [ -d "$SRC/sdk/OpenBL602" ]; then
            echo ">> removing SDK checkout $SRC/sdk/OpenBL602"
            rm -rf "$SRC/sdk/OpenBL602" "$SRC/.git/modules/sdk/OpenBL602"
        fi
        echo ">> pruning BuildKit cache (shared with your other builds)"
        docker builder prune -af >/dev/null
    fi
    echo ">> done. Verify with: docker images | grep obk-bl602"
    exit 0
fi

# ------------------------------------------------------- dockerfile check ----
if [ "$DO_CHECK" = "1" ]; then
    echo ">> docker build --check"
    docker build --check --platform "$PLATFORM" "$HERE"
    exit $?
fi

# ------------------------------------------------------------- get source ----
if [ ! -f "$SRC/Makefile" ]; then
    if [ "$DO_CLONE" = "1" ]; then
        echo ">> cloning OpenBeken into $SRC"
        git clone "$REPO_URL" "$SRC"
    else
        echo "ERROR: no OpenBeken checkout at $SRC" >&2
        echo "       pass --src /path/to/OpenBK7231T_App, or add --clone" >&2
        exit 1
    fi
fi
SRC="$(cd "$SRC" && pwd)"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"

# -------------------------------------------------------------- the image ----
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo ">> building $IMAGE (one-off, a few minutes)"
    docker build --platform "$PLATFORM" -t "$IMAGE" "$HERE"
fi

# ---------------------------------------------------------------- the run ----
RUN_ARGS=(
    --rm
    --platform "$PLATFORM"
    --user "$(id -u):$(id -g)"
    -v "$SRC:$MOUNT"
    -v "$OUT:/out"
    -e "CLEAN_BUILD=$CLEAN_BUILD"
)
[ -n "$APP_VERSION" ] && RUN_ARGS+=(-e "APP_VERSION=$APP_VERSION")
[ -n "$VARIANT" ]     && RUN_ARGS+=(-e "VARIANT=$VARIANT")
[ -n "$JOBS" ]        && RUN_ARGS+=(-e "JOBS=$JOBS")
[ -n "$FLASH_ID" ]    && RUN_ARGS+=(-e "FLASH_ID=$FLASH_ID")

if [ "$DO_SHELL" = "1" ]; then
    exec docker run -it "${RUN_ARGS[@]}" "$IMAGE" bash
fi

docker run "${RUN_ARGS[@]}" "$IMAGE"

echo
echo ">> artifacts under $OUT"
echo ">> when finished, remove the image with:  docker rmi $IMAGE"
