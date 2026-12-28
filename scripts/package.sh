#!/usr/bin/env bash
# UniXNU-peridot-unified official packaging entrypoint.
# Builds and packages Xiaomi Poco F6 / Redmi Turbo 3 (peridot, SM8635) images
# using the in-tree UniXNU CLI across the unified V57AP 16K / D17AP 16K / D17AP 4K matrix.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: scripts/package.sh [OPTIONS] [-- EXTRA_UNIXNU_ARGS...]

Options:
  --os <PROFILE>          OS profile: ios-27.0.1-24A446-v57ap (default) or ios-27.0.1-24A446
  --page-size <16k|4k>    CPU page size: 16k (default) or 4k (D17AP only)
  --config <DEFCONFIG>    Override defconfig name under configs/
  --unixnu <PATH>         Path to UniXNU checkout (default: repository root ".")
  --uefi <PATH>           Path to Mu-Silicium checkout (forwarded to unixnu)
  --dry-run               Print resolved paths, defconfig, and command without building
  -h, --help              Show this help text and exit

Examples:
  scripts/package.sh                                                   # V57AP 16K mainline
  scripts/package.sh --os ios-27.0.1-24A446 --page-size 16k            # D17AP 16K legacy
  scripts/package.sh --os ios-27.0.1-24A446 --page-size 4k             # D17AP 4K backup
EOF
}

DEVICE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
OS_PROFILE="${PERIDOT_OS_PROFILE:-ios-27.0.1-24A446-v57ap}"
PAGE_SIZE_RAW="${UNIXNU_PAGE_SIZE:-16k}"
DEFCONFIG_OVERRIDE="${UNIXNU_DEFCONFIG:-}"
UNIXNU_ARG="${UNIXNU_ROOT:-}"
UEFI_ARG="${UNIXNU_UEFI:-}"
DRY_RUN=0
EXTRA_ARGS=()

while [ $# -gt 0 ]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --os) [ $# -ge 2 ] || { echo "error: --os requires a value" >&2; exit 2; }; OS_PROFILE="$2"; shift 2 ;;
    --os=*) OS_PROFILE="${1#*=}"; shift ;;
    --page-size) [ $# -ge 2 ] || { echo "error: --page-size requires 16k or 4k" >&2; exit 2; }; PAGE_SIZE_RAW="$2"; shift 2 ;;
    --page-size=*) PAGE_SIZE_RAW="${1#*=}"; shift ;;
    --config) [ $# -ge 2 ] || { echo "error: --config requires a value" >&2; exit 2; }; DEFCONFIG_OVERRIDE="$2"; shift 2 ;;
    --config=*) DEFCONFIG_OVERRIDE="${1#*=}"; shift ;;
    --unixnu) [ $# -ge 2 ] || { echo "error: --unixnu requires a path" >&2; exit 2; }; UNIXNU_ARG="$2"; shift 2 ;;
    --unixnu=*) UNIXNU_ARG="${1#*=}"; shift ;;
    --uefi) [ $# -ge 2 ] || { echo "error: --uefi requires a path" >&2; exit 2; }; UEFI_ARG="$2"; shift 2 ;;
    --uefi=*) UEFI_ARG="${1#*=}"; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    --) shift; EXTRA_ARGS+=("$@"); break ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

case "$PAGE_SIZE_RAW" in
  16k|16K|16384) PAGE_SIZE_LABEL="16k"; PAGE_SIZE_BYTES="16384" ;;
  4k|4K|4096)    PAGE_SIZE_LABEL="4k";  PAGE_SIZE_BYTES="4096" ;;
  *) echo "error: unsupported --page-size '$PAGE_SIZE_RAW' (expected 16k or 4k)" >&2; exit 2 ;;
esac

if [ -n "$DEFCONFIG_OVERRIDE" ]; then
  DEFCONFIG="$DEFCONFIG_OVERRIDE"
else
  case "${OS_PROFILE}:${PAGE_SIZE_LABEL}" in
    ios-27.0.1-24A446-v57ap:16k) DEFCONFIG="peridot_defconfig" ;;
    ios-27.0.1-24A446-v57ap:4k)
      echo "error: ios-27.0.1-24A446-v57ap is native 16 KiB only; use --os ios-27.0.1-24A446 --page-size 4k for D17AP 4K" >&2
      exit 2
      ;;
    ios-27.0.1-24A446:16k)       DEFCONFIG="peridot_d17ap_16k_defconfig" ;;
    ios-27.0.1-24A446:4k)        DEFCONFIG="peridot_d17ap_4k_defconfig" ;;
    *)
      echo "error: unsupported os/page-size combo '${OS_PROFILE}' / '${PAGE_SIZE_LABEL}' (pass --config to override)" >&2
      exit 2
      ;;
  esac
fi

[ -f "$DEVICE/configs/$DEFCONFIG" ] || { echo "error: defconfig not found: $DEVICE/configs/$DEFCONFIG" >&2; exit 1; }

if [ -n "$UNIXNU_ARG" ]; then
  UNIXNU="$UNIXNU_ARG"
else
  UNIXNU=$(python3 - "$DEVICE/board.toml" <<'PY'
import sys, tomllib
pkg = tomllib.load(open(sys.argv[1], 'rb')).get('package', {})
print(pkg.get('unixnu', '.'))
PY
  )
fi
case "$UNIXNU" in
  /*) ROOT="$UNIXNU" ;;
  *)  ROOT=$(cd "$DEVICE/$UNIXNU" && pwd) ;;
esac
[ -f "$ROOT/unixnu" ] || { echo "error: UniXNU entrypoint not found at $ROOT/unixnu" >&2; exit 1; }

export UNIXNU_PAGE_SIZE="$PAGE_SIZE_BYTES"
export UNIXNU_DEFCONFIG="$DEFCONFIG"
export UNIXNU_OS_PROFILE="$OS_PROFILE"

RELEASE_ARGS=(release -D "$DEVICE" --os "$OS_PROFILE")
[ -n "$UEFI_ARG" ] && RELEASE_ARGS+=(--uefi "$UEFI_ARG")
[ ${#EXTRA_ARGS[@]} -gt 0 ] && RELEASE_ARGS+=("${EXTRA_ARGS[@]}")

if [ "$DRY_RUN" = 1 ]; then
  echo "device:        $DEVICE"
  echo "unixnu:        $ROOT"
  echo "os:            $OS_PROFILE"
  echo "page_size:     $PAGE_SIZE_LABEL ($PAGE_SIZE_BYTES bytes)"
  echo "defconfig:     $DEFCONFIG"
  echo "command:       UNIXNU_PAGE_SIZE=$PAGE_SIZE_BYTES UNIXNU_DEFCONFIG=$DEFCONFIG python3 $ROOT/unixnu ${RELEASE_ARGS[*]}"
  exit 0
fi

python3 "$ROOT/unixnu" "${RELEASE_ARGS[@]}"
