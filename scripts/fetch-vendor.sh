#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Fetch the vendor's driver, whose bus layer ours is built on, and its firmware,
# for the chip's tables (fw/build.rs), at a pinned rev, into work/vendor/ (not
# committed).
#
#   scripts/fetch-vendor.sh
#
# radxa-pkg/aic8800 packages the vendor's driver with fixes for current kernels:
# aic8800_bsp + aic8800_fdrv (GPLv2) and the AICsemi firmware blobs for the AIC8800D80.
set -euo pipefail

here=$(cd "$(dirname "$0")/.." && pwd)
out=$here/work/vendor
mkdir -p "$out"

fetch() { # name url rev
    local name=$1 url=$2 rev=$3 repo=$out/$1.git tree=$out/$1
    [[ -d $repo ]] || { git init -q --bare "$repo" && git -C "$repo" remote add origin "$url"; }
    git -C "$repo" cat-file -e "$rev^{commit}" 2>/dev/null ||
        git -C "$repo" fetch -q --depth 1 origin "$rev"
    if [[ ! -f $tree/.rev || $(<"$tree/.rev") != "$rev" ]]; then
        rm -rf "$tree" && mkdir -p "$tree"
        git -C "$repo" archive "$rev" | tar -x -C "$tree"
        echo "$rev" > "$tree/.rev"
    fi
    echo "$name @ $rev -> $tree"
}

fetch aic8800 https://github.com/radxa-pkg/aic8800 d0b8883ce132d1d80b81ba1677a62ddf1f1d2cd9

# The firmware file fw/build.rs reads.
fw=$out/aic8800/src/SDIO/driver_fw/fw/aic8800D80
( cd "$fw" && sha256sum fmacfw_8800d80_h_u02.bin )
