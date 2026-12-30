#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0
# Build the AIC8800 modules for the board's running kernel.
#
#   driver/build.sh [make variables...]      e.g. driver/build.sh CONFIG_AIC_SMAC=y
#   -> work/driver/aic8800/aic8800_fdrv/aic8800_smac.ko (and aic8800_bsp.ko; without
#      CONFIG_AIC_SMAC=y the vendor's FullMAC driver, aic8800_fdrv.ko)
#
#   driver/build.sh --prepare DIR [--no-ours]
#       only prepare the source tree into DIR (for writing patches, see
#       driver/mkpatch.sh); --no-ours leaves out driver/patches and driver/smac
#
# The source is the vendor tree at the pinned rev (scripts/fetch-vendor.sh)
# prepared so: CRLF to LF, the packager's debian/patches/series (kernel API,
# firmware path), EXTRA_PATCHES if there are any, then ours from
# driver/patches/ and our added sources from driver/smac/.
#
# The kernel is an external module build's (M=): KDIR is a kernel configured and
# built for the board, the one it is running. KDIR and what else is yours alone
# comes from the environment or from work/board/env (tools/board.env.example).
set -euo pipefail

here=$(cd "$(dirname "$0")/.." && pwd)
kdir=${KDIR:-}                              # the environment's goes before the file's
[[ -f $here/work/board/env ]] && . "$here/work/board/env"
kdir=${kdir:-${KDIR:-}}
vendor=$here/work/vendor/aic8800
out=$here/work/driver

[[ -f $vendor/.rev ]] || { echo "run scripts/fetch-vendor.sh first" >&2; exit 1; }

# prepare DEST OURS: the aic8800 driver directory, patched, at DEST
prepare() {
    local dest=$1 ours=$2 tree
    tree=$(mktemp -d "$out/tree.XXXXXX")
    cp -r "$vendor/." "$tree/"
    find "$tree" -type f \( -name '*.[ch]' -o -name Makefile -o -name Kconfig -o -name '*.patch' -o -name '*.mk' \) \
        -exec sed -i 's/\r$//' {} +
    while read -r p; do
        [[ -n $p && $p != \#* ]] && patch -p1 --fuzz=0 -s -d "$tree" < "$tree/debian/patches/$p"
    done < "$tree/debian/patches/series"
    shopt -s nullglob
    if [[ -n ${EXTRA_PATCHES:-} ]]; then
        for p in "$EXTRA_PATCHES"/*.patch; do
            patch -p1 --fuzz=0 -s -d "$tree" < "$p"
        done
    fi
    rm -rf "$dest"
    cp -r "$tree/src/SDIO/driver_fw/driver/aic8800" "$dest"
    rm -rf "$tree"
    if [[ $ours == yes ]]; then
        for p in "$here"/driver/patches/*.patch; do
            patch -p1 --fuzz=0 -s -d "$dest" < "$p"
        done
        for f in "$here"/driver/smac/*.[ch]; do
            cp "$f" "$dest/aic8800_fdrv/"
        done
        # the interface of our firmware (fw/); the firmware itself is built by
        # fw/build.sh and reaches the chip as its image file, not through us
        cp "$here/fw/abi.h" "$dest/aic8800_fdrv/aicfw_abi.h"
    fi
}

mkdir -p "$out"
if [[ ${1:-} == --prepare ]]; then
    ours=yes
    [[ ${3:-} == --no-ours ]] && ours=no
    prepare "$2" "$ours"
    echo "prepared $2 (our patches: $ours)"
    exit 0
fi

[[ -f $kdir/include/config/kernel.release ]] || { echo "KDIR: no built kernel at \"$kdir\" (tools/board.env.example)" >&2; exit 1; }
src=$out/aic8800
prepare "$src" yes

echo "kernel: $(cat "$kdir/include/config/kernel.release") ($(sed -n 's/^#define UTS_VERSION "\(.*\)"/\1/p' "$kdir/include/generated/utsversion.h"))"
# shellcheck disable=SC2086
${KRUN:-} make -C "$kdir" ARCH=arm64 \
    CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}" -j"$(nproc)" \
    RUSTC=no-rustc BINDGEN=no-bindgen PAHOLE=no-pahole \
    M="$src" CONFIG_AIC8800_BTLPM_SUPPORT= "$@" modules
( cd "$here" && stat -c '%s %n' work/driver/aic8800/aic8800_bsp/aic8800_bsp.ko work/driver/aic8800/aic8800_fdrv/aic8800_*.ko )
