#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# The tests of the packet memory's logic (fw/src/pool.rs), on the host: the
# module has no chip and no vendor address in it, so it is compiled by
# itself as a test program.
#
#   fw/test-pool.sh            (inside `nix develop`)
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
out=$here/../work/fw/test
mkdir -p "$out"
rustc --edition 2021 --test -A dead_code "$here/src/pool.rs" -o "$out/pool-test"
"$out/pool-test" "$@"
