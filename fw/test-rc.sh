#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# The tests of the rate control's logic (fw/src/rc.rs), on the host: the
# module has no chip and no vendor address in it, so it is compiled by
# itself as a test program.
#
#   fw/test-rc.sh            (inside `nix develop`)
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
out=$here/../work/fw/test
mkdir -p "$out"
rustc --edition 2021 --test -A dead_code "$here/src/rc.rs" -o "$out/rc-test"
"$out/rc-test" "$@"
