#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0
# Maintain our changes to the vendor driver as one patch.
#
#   driver/mkpatch.sh edit     prepare work/driver/base (vendor tree as the board builds it) and
#                              work/driver/edit (the same with our current patch applied): edit there
#   driver/mkpatch.sh save     write the difference base -> edit to driver/patches/0001-smac-hooks.patch
#
# The patch is relative to the `aic8800` driver directory (aic8800_bsp/,
# aic8800_fdrv/), which is where driver/build.sh applies it with -p1. Files we
# add whole live in driver/smac/ instead and are not part of the patch.
set -euo pipefail

here=$(cd "$(dirname "$0")/.." && pwd)
out=$here/work/driver
patch=$here/driver/patches/0001-smac-hooks.patch

case ${1:-} in
edit)
    "$here/driver/build.sh" --prepare "$out/base" --no-ours
    rm -rf "$out/edit"
    cp -r "$out/base" "$out/edit"
    if [[ -f $patch ]]; then
        patch -p1 --fuzz=0 -s -d "$out/edit" < "$patch"
    fi
    echo "edit in $out/edit, then: driver/mkpatch.sh save"
    ;;
save)
    mkdir -p "$(dirname "$patch")"
    # diff exits 1 when there are differences; paths become a/... and b/...,
    # and the timestamps go so that the patch only changes when its content does
    ( cd "$out" && diff -ruN -x '*.o' -x '*.ko' -x '*.cmd' -x '*.mod*' -x '*.orig' -x '*.rej' base edit || true ) |
        sed -E -e 's#^diff -ruN .* base/(\S+) edit/(\S+)$#diff -ruN a/\1 b/\2#' \
               -e 's#^--- base/(\S+)\s.*$#--- a/\1#' \
               -e 's#^\+\+\+ edit/(\S+)\s.*$#+++ b/\1#' > "$patch"
    echo "$(grep -c '^diff ' "$patch") files changed -> $patch"
    ;;
*)
    sed -n '3,11p' "$0" >&2
    exit 2
    ;;
esac
