#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# The tests of the kernel heap's logic (fw/src/heap.rs), on the host: the
# module has no chip and no vendor address in it, so it is compiled by
# itself as a test program.
#
#   fw/test-heap.sh            (inside `nix develop`)
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
out=$here/../work/fw/test
mkdir -p "$out"
rustc --edition 2021 --test -A dead_code "$here/src/heap.rs" -o "$out/heap-test"
"$out/heap-test" "$@"
