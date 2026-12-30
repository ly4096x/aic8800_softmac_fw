#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# The tests of what changes in a beacon (fw/src/beacon.rs), on the host: the
# module has no chip and no vendor address in it, so it is compiled by
# itself as a test program.
#
#   fw/test-beacon.sh            (inside `nix develop`)
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
out=$here/../work/fw/test
mkdir -p "$out"
rustc --edition 2021 --test -A dead_code "$here/src/beacon.rs" -o "$out/beacon-test"
"$out/beacon-test" "$@"
