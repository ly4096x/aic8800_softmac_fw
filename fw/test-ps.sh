#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# The tests of the power save logic (fw/src/ps.rs), on the host: the
# module has no chip and no vendor address in it, so it is compiled by
# itself as a test program.
#
#   fw/test-ps.sh            (inside `nix develop`)
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
out=$here/../work/fw/test
mkdir -p "$out"
rustc --edition 2021 --test -A dead_code "$here/src/ps.rs" -o "$out/ps-test"
"$out/ps-test" "$@"
