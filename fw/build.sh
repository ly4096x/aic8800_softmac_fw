#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Build our firmware and the image file the chip is given.
#
#   fw/build.sh            (inside `nix develop`)
#   -> work/fw/aicfw.elf   our code, linked where fw/link.ld puts it
#      work/fw/aicfw.lst   listing
#      work/fw/aicfw.sym   its symbols (address, size, name), for the tools that
#                          read our data out of the chip (tools/exp-smac.sh rc)
#      work/fw/image/fmacfw_8800d80_h_u02.bin
#                          the image (fw/mkimage.py), under the name the host's
#                          loader asks for
#
# The chip's tables come out of the vendor's file (fw/build.rs):
# scripts/fetch-vendor.sh first.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
out=$here/../work/fw
name=fmacfw_8800d80_h_u02
mkdir -p "$out/image"
rm -f "$out/image/$name.bin"        # a build that fails leaves no image of an earlier one behind

export CARGO_TARGET_DIR=$out/target
(cd "$here" && cargo build --release --offline)
cp "$CARGO_TARGET_DIR/thumbv7em-none-eabihf/release/aicfw" "$out/aicfw.elf"
arm-none-eabi-objdump -d "$out/aicfw.elf" > "$out/aicfw.lst"
arm-none-eabi-nm -n -S "$out/aicfw.elf" > "$out/aicfw.sym"
python3 "$here/mkimage.py" "$out/aicfw.elf" "$out/image/$name.bin"
