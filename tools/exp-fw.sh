#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Run our firmware image (fw/) on the test board, with the board's own modules.
#
#   tools/exp-fw.sh load       give the chip work/fw/image/ instead of the board's firmware, reload its Wi-Fi driver
#   tools/exp-fw.sh info       read the info block our firmware writes into the chip's RAM at start
#   tools/exp-fw.sh status     which firmware directory is in use; link state
#   tools/exp-fw.sh restore    the board's own firmware back, reload the driver, remove our directory
#
#   tools/exp-fw.sh stage      only make the next load of the chip take our image (tools/exp-smac.sh load uses this)
#   tools/exp-fw.sh unstage    only make the next load take the board's own again; our directory stays
#   tools/exp-fw.sh clean      remove our directory
#
# Build first: fw/build.sh
#
# Nothing on the board's disk changes. The board's aic8800_bsp takes the
# directory it reads firmware from out of a module parameter (aic_fw_path,
# empty = its built-in default); we point it at a copy of the board's own
# firmware directory on tmpfs in which one file is ours. The chip is loaded
# anew each time aic8800_fdrv is loaded. A reboot undoes everything.
#
# With the board's own (FullMAC) aic8800_fdrv our firmware is of little use
# beyond showing that it starts: the upper MAC's RX entry is ours and gives
# that driver frames it does not expect. The driver for it is driver/smac
# (tools/exp-smac.sh).
#
# Over the wired link (work/board/ssh_config, host "board").
set -euo pipefail

here=$(cd "$(dirname "$0")/.." && pwd)
ssh=(ssh -F "$here/work/board/ssh_config" board)
scp=(scp -q -F "$here/work/board/ssh_config")
image=$here/work/fw/image/fmacfw_8800d80_h_u02.bin
dir=/run/aicfw-rs
param=/sys/module/aic8800_bsp/parameters/aic_fw_path

remote() { "${ssh[@]}" sh -s; }

# Unload and load the board's aic8800_fdrv; the chip gets its firmware from
# wherever aic_fw_path says at that moment.
reload='
if dmesg | grep -q -E "Oops|Unable to handle kernel|err_lmac_reqs"; then
    echo "the kernel has oopsed or the driver failed to start earlier: not touching the modules (reboot: sync; echo b > /proc/sysrq-trigger)"
    exit 1
fi
rc-service wpa_supplicant stop >/dev/null 2>&1 || true
ip link set wlan0 down 2>/dev/null || true
rmmod aic8800_fdrv
modprobe aic8800_fdrv
sleep 3
rc-service wpa_supplicant start >/dev/null 2>&1 || true
sleep 4
ifup -f wlan0 2>&1 | grep -E "lease|fail" || true
echo "firmware directory: $(cat '"$param"' | grep . || echo "(the board'"'"'s default)")"
dmesg | grep -E "Oops|Unable to handle|err_lmac|fw .*fail|timeout" | tail -3
iw dev wlan0 link 2>/dev/null | grep -E "Connected|SSID|freq" || echo "wlan0: not connected"
ip -br addr show wlan0 2>/dev/null
'

stage() {
    [[ -f $image ]] || { echo "no $image: run fw/build.sh" >&2; exit 1; }
    remote <<EOF
set -e
src=\$(dirname "\$(find /lib/firmware -name fmacfw_8800d80_h_u02.bin | head -1)")
[ -d "\$src" ] || { echo "the board's firmware directory was not found"; exit 1; }
rm -rf $dir && mkdir -p $dir
# (-L: some of the files may be links)
cp -aL "\$src"/. $dir/
echo "copied \$src (\$(ls $dir | wc -l) files) to $dir"
EOF
    "${scp[@]}" "$image" "board:$dir/fmacfw_8800d80_h_u02.bin"
    remote <<EOF
set -e
printf '%s' $dir > $param
echo "aic_fw_path = \$(cat $param); image sha256 \$(sha256sum $dir/fmacfw_8800d80_h_u02.bin | cut -c1-16)"
EOF
}

# An empty write never reaches the parameter's store function, and a newline
# would become the path: one NUL byte is what makes it "".
unstage='
printf "\000" > '"$param"'
if [ -n "$(cat '"$param"')" ]; then
    echo "aic_fw_path is still \"$(cat '"$param"')\": stopping here"
    exit 1
fi
'

cmd=${1:-}
case $cmd in
stage)
    stage
    ;;
unstage)
    remote <<EOF
set -e
$unstage
echo "aic_fw_path cleared: the next load of the chip takes the board's own firmware"
EOF
    ;;
clean)
    remote <<EOF
if [ -n "\$(cat $param)" ]; then
    echo "aic_fw_path still points to \$(cat $param): unstage first"
    exit 1
fi
rm -rf $dir
EOF
    ;;
load)
    stage
    remote <<EOF
set -e
$reload
EOF
    ;;
info)
    words=$(python3 "$here/tools/chipmem.py" read 173fe0 8 | awk '{$1=""; printf "%s", $0}')
    python3 - $words <<'EOF'
import struct, sys
w = [int(x, 16) for x in sys.argv[1:9]]
print(f"magic        {w[0]:#010x} ({struct.pack('<I', w[0])!r})")
if w[0] != 0x54535552:
    print("not our firmware (or not started): the rest is whatever was in that RAM")
print(f"abi          {w[1]}")
print(f"boots        {w[2]}")
print(f"rom sp       {w[3]:#010x}")
print(f"rom lr       {w[4]:#010x}")
print(f"chip id      {w[5]:#010x}")
print(f"log          {w[6]:#010x}")
print(f"task         {w[7]}")
EOF
    ;;
status)
    remote <<EOF
echo "firmware directory: \$(cat $param | grep . || echo "(the board's default)")"
echo "files in $dir: \$(ls $dir 2>/dev/null | wc -l)"
iw dev wlan0 link 2>/dev/null | grep -E "Connected|SSID|freq" || echo "wlan0: not connected"
ip -br addr show wlan0 2>/dev/null
echo "kernel oopses: \$(dmesg | grep -c -E 'Oops|Unable to handle')"
EOF
    ;;
restore)
    remote <<EOF
set -e
$unstage
$reload
rm -rf $dir
EOF
    ;;
*)
    sed -n '3,13p' "$0" >&2
    exit 2
    ;;
esac
