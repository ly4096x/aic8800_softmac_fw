#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Run the SoftMAC build of the driver on the test board, over a link that does not
# depend on its Wi-Fi (host "board" of work/board/ssh_config). Written for a board
# with OpenRC and busybox: `load` and `restore` stop and start its services
# wpa_supplicant and wpa_cli and its udhcpc for wlan0.
#
#   tools/exp-smac.sh load [insmod parameters...]   our firmware image for the chip (tools/exp-fw.sh stage) and
#                                                   our aic8800_smac in place of the board's aic8800_fdrv
#                                                   (FROM=<tree>: image and driver of another tree)
#   tools/exp-smac.sh vendor                        in a session: the board's own driver and firmware, to compare with
#   tools/exp-smac.sh up                            bring wlan0 up: firmware start, interface, channel context
#   tools/exp-smac.sh scan                          iw scan, summarised
#   tools/exp-smac.sh connect <name>                wpa_supplicant with /run/aicfw/<name>.conf, then DHCP
#   tools/exp-smac.sh cycle <name> [n]              n reassociations (default 10), each checked with ping
#   tools/exp-smac.sh roam <name> <n> <bssid>...    n rounds of roaming over the BSSes, each checked with ping
#   tools/exp-smac.sh disconnect                    stop that wpa_supplicant, wlan0 down
#   tools/exp-smac.sh sh '<command>'                run a shell command on the board
#   tools/exp-smac.sh snapshot                      what the board looks like now (read-only)
#   tools/exp-smac.sh log [N]                       last N kernel log lines about the driver (default 60)
#   tools/exp-smac.sh fwlog                         what our firmware has logged since the last time
#   tools/exp-smac.sh peek <hex address> [words]    words of the chip's memory (our driver loaded)
#   tools/exp-smac.sh poke <hex address> <hex value>  set one word of the chip's memory or a register (experiments)
#   tools/exp-smac.sh rxrates                       the downlink since the last time: rates, and what did not arrive at once
#   tools/exp-smac.sh ap                            an access point's beacons: due, handed to the MAC, out
#   tools/exp-smac.sh ps [on|off]                   power save: the switch, and what the firmware has done of it
#   tools/exp-smac.sh sdio                          what the firmware has seen of the SDIO controller's interrupt:
#                                                   packets each way, errors and their bits
#   tools/exp-smac.sh pktmem                        the packet memory's pools: how many blocks are free, the fewest
#                                                   that ever were, frees that were refused
#   tools/exp-smac.sh hostmsg                       messages between host and firmware: how many each way, and what
#                                                   went wrong with any
#   tools/exp-smac.sh fromhost                      data packets from the host: frames made of them, packets dropped,
#                                                   blocks handed to the controller
#   tools/exp-smac.sh txsched                       the TX scheduler: frames pushed by kind, windows without room,
#                                                   frames for stations gone or asleep
#   tools/exp-smac.sh tohost                        data packets for the host: descriptors queued, packets taken
#   tools/exp-smac.sh rc [slot]                     the firmware's rate control of a station: its candidates with
#                                                   what is known of each, the chain (tools/rcstate.py)
#   tools/exp-smac.sh fixrate <station> [hex rate]  every data frame to the station at one rate (fw/abi.h says how
#                                                   a rate is written); without a rate: the firmware chooses again
#   tools/exp-smac.sh restore                       the board's own firmware, module and services back, our files and
#                                                   modules gone; then the board compared with how `load` found it
#
# Build first: fw/build.sh and driver/build.sh CONFIG_AIC_SMAC=y
#
# Everything lives in /run on the board. If the kernel has oopsed, or the
# driver's init failed ("err_lmac_reqs": the vendor module then stays loaded
# with freed state and its exit path dereferences it), `restore` does not try
# to unload anything: it reboots the board with sysrq-b.
set -euo pipefail

here=$(cd "$(dirname "$0")/.." && pwd)
ssh=(ssh -F "$here/work/board/ssh_config" board)
scp=(scp -q -F "$here/work/board/ssh_config")
from=${FROM:-$here}
[ ! -f "$here/work/board/env" ] || . "$here/work/board/env"      # BOARD_GW (tools/board.env.example)
# our module: aic8800_smac; an older tree's has the vendor's name
ko=$from/work/driver/aic8800/aic8800_fdrv/aic8800_smac.ko
[ -f "$ko" ] || ko=$from/work/driver/aic8800/aic8800_fdrv/aic8800_fdrv.ko

remote() { "${ssh[@]}" sh -s; }

# What the board looks like, as far as a session can change it (a shell
# function for the board). `load` keeps it from before the session's first
# change, `restore` compares: "restored" is what this says, not a list of
# things we remembered to check.
# The line "wlan0 BSS:" is compared by itself: after a restore the board's
# own wpa_supplicant scans anew, may find the 2.4 GHz BSS before the 5 GHz one
# and stay there. That is not ours to mend, but it is to be said.
snapshot='
snapshot() {
    echo "services:"
    rc-status -a 2>/dev/null | awk "{for (i = 2; i < NF; i++) if (\$i == \"[\") {print \"  \" \$1, \$(i+1); break}}" | sort
    echo "modules:"
    awk "{print \"  \" \$1}" /proc/modules | sort
    echo "aic8800_fdrv size: $(awk "\$1==\"aic8800_fdrv\" {print \$2}" /proc/modules)"
    echo "aic_fw_path: [$(cat /sys/module/aic8800_bsp/parameters/aic_fw_path)]"
    p=$(cat /var/run/udhcpc.wlan0.pid 2>/dev/null)
    echo "DHCP clients on wlan0: $(ps | grep -c "[u]dhcpc.* -i wlan0"); the one of the pidfile: $(grep -q udhcpc /proc/$p/cmdline 2>/dev/null && tr "\000" " " < /proc/$p/cmdline || echo not running)"
    echo "our processes: $(ps | grep -c "[/]run/aicfw")"
    echo "ifstate:"
    awk "{print \"  \" \$0}" /run/ifstate 2>/dev/null
    echo "wlan0: $(iw dev wlan0 link 2>/dev/null | awk "/SSID/ {print \$2}") $(ip -4 -br addr show wlan0 2>/dev/null | awk "{print \$3}"), default routes through it: $(ip route show default dev wlan0 2>/dev/null | grep -c .)"
    echo "wlan0 BSS: $(iw dev wlan0 link 2>/dev/null | awk "/^Connected to/ {b = \$3} /freq:/ {f = \$2} END {print (b == \"\" ? \"none\" : b \", \" f \" MHz\")}")"
    echo "wpa_ctrl sockets in /tmp (a wpa_cli that was killed leaves its own behind; /tmp is on the root partition): $(ls /tmp | grep -c "^wpa_ctrl_")"
    echo "our files: $(ls -d /run/aicfw /run/aicfw-rs 2>/dev/null | tr "\n" " ")"
}
'
before=/run/aicfw.before
# What a session loads besides the driver: mac80211 with what it needs, and
# what its software GCMP and CCMP ask the kernel for. `restore` unloads these and no
# other module, and answers for these only: a module that came or went in the
# meantime is reported, not touched.
session_modules="mac80211 libarc4 gcm ccm aes_neon_bs aes_neon_blk"

cmd=${1:-}
shift || true
case $cmd in
load)
    # the board as it is before the session's first change (a later load of
    # the same session leaves the snapshot alone)
    # The board's DHCP client for wlan0 is a daemon that outlives the
    # interface. Left running through a session it stays bound to an address
    # the new interface does not have, and exits at the next USR1. So
    # it is ended here, the clean way (it releases its lease), and restore starts
    # it again as it was started.
    remote <<EOF
$snapshot
[ -f $before ] || snapshot > $before
p=\$(cat /var/run/udhcpc.wlan0.pid 2>/dev/null)
if [ ! -f $before.udhcpc ] && grep -q udhcpc "/proc/\$p/cmdline" 2>/dev/null; then
    tr '\000' ' ' < "/proc/\$p/cmdline" > $before.udhcpc
    kill "\$p"
fi
exit 0
EOF
    # the driver is for our firmware: the chip gets that at the module's load
    "$from/tools/exp-fw.sh" stage
    "${ssh[@]}" sh -c "'rm -f /run/aicfw/*.ko; mkdir -p /run/aicfw'"
    "${scp[@]}" "$ko" board:/run/aicfw/
    remote <<EOF
set -e
if dmesg | grep -q -E "Oops|Unable to handle kernel|err_lmac_reqs"; then
    echo "the kernel has oopsed or the driver's init failed: unloading it would crash; run: tools/exp-smac.sh restore"
    exit 1
fi
# (the board's wpa_cli service needs wpa_supplicant and stops with it)
rc-service wpa_supplicant stop >/dev/null 2>&1 || true
for m in aic8800_smac aic8800_fdrv; do
    [ ! -d /sys/module/\$m ] || rmmod \$m
done
modprobe mac80211
insmod /run/aicfw/$(basename "$ko") $*
sleep 2
echo "loaded: \$(awk '\$1 ~ /^aic8800_(smac|fdrv)\$/ {print \$1, "size", \$2}' /proc/modules), smac: \$(grep -c ' aic_smac_rx' /proc/kallsyms)"
iw dev | grep -E "phy#|Interface|type|addr" || echo "(no wireless interface)"
dmesg | grep -E "aic_smac|Oops|Unable to handle|err_lmac" | tail -5
EOF
    ;;
vendor)
    # in the middle of a session: the board's own driver and firmware again,
    # and nothing else of the board's (its wpa_supplicant stays stopped), for
    # a comparison with "connect" and the rest; "load" goes back to ours
    "$here/tools/exp-fw.sh" unstage
    remote <<EOF
set -e
[ -f $before ] || { echo "no session is open: load first"; exit 1; }
if dmesg | grep -q -E "Oops|Unable to handle kernel|err_lmac_reqs"; then
    echo "the kernel has oopsed or the driver's init failed: run: tools/exp-smac.sh restore"
    exit 1
fi
for m in aic8800_smac aic8800_fdrv; do
    [ ! -d /sys/module/\$m ] || rmmod \$m
done
modprobe aic8800_fdrv
sleep 3
ip link set wlan0 up
echo "loaded: the board's own \$(awk '\$1 == "aic8800_fdrv" {print \$1, "size", \$2}' /proc/modules), smac: \$(grep -c ' aic_smac_rx' /proc/kallsyms)"
EOF
    ;;
up)
    remote <<'EOF'
set -e
ip link set wlan0 up
sleep 1
ip -br link show wlan0
# (the vendor's prints, "fw: v: " lines, would push the rest out)
dmesg | grep -E "aic_smac|Oops|Unable to handle|ASSERT|fw panic" | grep -v "aic_smac: fw: v: " | tail -12
echo "vendor prints in the firmware's log: $(dmesg | grep -c "aic_smac: fw: v: ")"
EOF
    ;;
scan)
    remote <<'EOF'
iw dev wlan0 scan > /run/aicfw/scan.txt 2>&1 || { echo "scan failed:"; head -3 /run/aicfw/scan.txt; }
echo "BSS entries: $(grep -c '^BSS ' /run/aicfw/scan.txt)"
awk '/^BSS /{bss=$2} /freq:/{f=$2} /signal:/{s=$2} /SSID:/{print bss, f, s, $2}' /run/aicfw/scan.txt | sort -k2n | head -40
dmesg | grep -E "aic_smac|Oops|Unable to handle|ASSERT|fw panic" | tail -6
EOF
    ;;
connect)
    # /run/aicfw/<name>.conf is a wpa_supplicant configuration put there by hand
    # (ctrl_interface=/run/aicfw/wpa-<name>); the secrets stay on the board's tmpfs.
    # Its log, with timestamps, is /run/aicfw/wpa-<name>.log (key negotiations
    # can be counted there).
    name=${1:?connect <name>}
    remote <<EOF
for p in /run/aicfw/wpa-*.pid; do [ -f "\$p" ] && kill "\$(cat "\$p")" 2>/dev/null; done
sleep 1
# not -B: the board's build has no -f, so the log is its standard output
nohup wpa_supplicant -t -i wlan0 -c /run/aicfw/$name.conf < /dev/null > /run/aicfw/wpa-$name.log 2>&1 &
echo \$! > /run/aicfw/wpa-$name.pid
i=0
while [ \$i -lt 12 ] && ! wpa_cli -p /run/aicfw/wpa-$name -i wlan0 status 2>/dev/null | grep -q wpa_state=COMPLETED; do
    sleep 0.5; i=\$((i + 1))
done
wpa_cli -p /run/aicfw/wpa-$name -i wlan0 status | grep -E "^bssid|^freq|pairwise_cipher|key_mgmt|wpa_state"
udhcpc -i wlan0 -n -q -t 4 -T 2 2>&1 | grep -E "lease|fail|No lease"
EOF
    ;;
cycle)
    # reassociate n times on the network `connect <name>` set up; after each
    # new association: state, cipher and five pings to the gateway
    name=${1:?cycle <name> [n]}
    n=${2:-10}
    remote <<EOF
C="wpa_cli -p /run/aicfw/wpa-$name -i wlan0"
ct() { iw dev wlan0 station dump | awk '/connected time/{print \$3}'; }
gw=\$(ip route show dev wlan0 | awk '/default/{print \$3; exit}')
[ -n "\$gw" ] || gw=${BOARD_GW:-}
ok=0
i=1
while [ \$i -le $n ]; do
    sleep 3
    \$C reassociate >/dev/null
    j=0
    # the scan before it takes seconds, and the old association stays COMPLETED meanwhile
    while [ \$j -lt 150 ]; do
        t=\$(ct)
        if [ -n "\$t" ] && [ "\$t" -lt 2 ] && \$C status | grep -q wpa_state=COMPLETED; then break; fi
        sleep 0.1
        j=\$((j + 1))
    done
    sleep 0.3
    p=\$(ping -c 5 -i 0.2 -W 1 -I wlan0 \$gw | grep -o "[0-9]* packets received")
    echo "\$i: connected \$(ct)s, \$(\$C status | grep -E '^bssid|^freq|pairwise_cipher' | tr '\n' ' ')\$p"
    case "\$p" in "5 packets"*) ok=\$((ok + 1)) ;; esac
    i=\$((i + 1))
done
echo "ok \$ok/$n"
\$C status | grep -E "pairwise_cipher|group_cipher|mgmt_group_cipher|key_mgmt|wpa_state" | tr '\n' ' '
echo
echo "kernel oopses: \$(dmesg | grep -c -E 'Oops|Unable to handle')"
EOF
    ;;
roam)
    # roam between the BSSes given, n rounds; the network must not be pinned
    # to a BSSID (connect <name> with a configuration without bssid=)
    name=${1:?roam <name> <n> <bssid>...}
    n=${2:?roam <name> <n> <bssid>...}
    shift 2
    remote <<EOF
C="wpa_cli -p /run/aicfw/wpa-$name -i wlan0"
[ -S /run/aicfw/wpa-$name/wlan0 ] || { echo "no wpa_supplicant of configuration $name: connect $name first"; exit 1; }
gw=\$(ip route show dev wlan0 | awk '/default/{print \$3; exit}')
[ -n "\$gw" ] || gw=${BOARD_GW:-}
ok=0
total=0
r=1
while [ \$r -le $n ]; do
    for b in $*; do
        total=\$((total + 1))
        res=\$(\$C roam \$b)
        j=0
        while [ \$j -lt 100 ]; do
            if \$C status | grep -q "^bssid=\$b" && \$C status | grep -q wpa_state=COMPLETED; then break; fi
            sleep 0.1
            j=\$((j + 1))
        done
        sleep 0.3
        p=\$(ping -c 5 -i 0.2 -W 1 -I wlan0 \$gw | grep -o "[0-9]* packets received")
        echo "\$r -> \$b: roam \$res, \$(\$C status | grep -E '^bssid|^freq|pairwise_cipher' | tr '\n' ' ')\$p"
        case "\$p" in "5 packets"*) ok=\$((ok + 1)) ;; esac
        sleep 2
    done
    r=\$((r + 1))
done
echo "ok \$ok/\$total"
\$C status | grep -E "pairwise_cipher|group_cipher|mgmt_group_cipher|key_mgmt|wpa_state" | tr '\n' ' '
echo
echo "kernel oopses: \$(dmesg | grep -c -E 'Oops|Unable to handle')"
EOF
    ;;
disconnect)
    remote <<'EOF'
for p in /run/aicfw/wpa-*.pid; do [ -f "$p" ] && kill "$(cat "$p")" 2>/dev/null; done
sleep 1
ip link set wlan0 down
pgrep wpa_supplicant >/dev/null && echo "a wpa_supplicant is still running" || true
EOF
    ;;
sh)
    printf '%s\n' "$*" | remote
    ;;
snapshot)
    # read-only: what `restore` compares
    remote <<EOF
$snapshot
snapshot
[ -f $before ] && echo "(a session is open: $before exists)"
exit 0
EOF
    ;;
log)
    "${ssh[@]}" sh -c "'dmesg | grep -v \"rxbuff list is empty\" | grep -i -E \"aic|rwnx|smac|Oops|Unable|WARNING|ieee80211|wlan0\" | tail -${1:-60} | cut -c1-200'"
    ;;
fwlog)
    # the driver reads the firmware's log out of the chip's RAM and prints it
    # to the kernel log (smac_fwlog); show what that added (after the last
    # mark: the board's pids wrap, see peek)
    remote <<'EOF'
echo "aic_smac-fwlog-mark $$" > /dev/kmsg
echo 1 > $(echo /sys/module/aic8800_*/parameters/smac_fwlog)
dmesg | awk -v m="aic_smac-fwlog-mark $$" 'index($0, m) {on = 1; n = 0; next}
    on && /aic_smac: / {l[n++] = $0}
    END {for (i = 0; i < n; i++) print l[i]}' | cut -c1-200
EOF
    ;;
peek)
    # words of the chip's memory, read by the driver through the firmware's
    # debug task and printed to the kernel log (smac_peek). The lines after
    # the last mark: the board's pids wrap (pid_max 32768, reached within a
    # day of sessions), and a mark of an earlier shell with the same pid made
    # the first one print older reads
    addr=${1:?peek <hex address> [words]}
    words=${2:-1}
    remote <<EOF
echo "aic_smac-peek-mark \$\$" > /dev/kmsg
echo "$addr $words" > \$(echo /sys/module/aic8800_*/parameters/smac_peek)
dmesg | awk -v m="aic_smac-peek-mark \$\$" 'index(\$0, m) {on = 1; n = 0; next}
    on && /aic_smac: peek/ {sub(/.*aic_smac: peek /, ""); l[n++] = \$0}
    END {for (i = 0; i < n; i++) print l[i]}'
EOF
    ;;
sdio)
    # what the firmware's handler of the SDIO controller's interrupt has
    # seen (fw/src/sdio.rs, `Seen`: 19 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/4sdio4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no SDIO counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 19 | cut -d: -f2))
    [ "${#w[@]}" = 19 ] || { echo "read ${#w[@]} words of 19" >&2; exit 1; }
    echo "interrupts $((16#${w[0]})); from the host: data $((16#${w[1]})), messages $((16#${w[2]})); to the host: data $((16#${w[3]})), messages $((16#${w[4]}))"
    echo "function 1 errors $((16#${w[5]})), the error register at the last four: ${w[6]} ${w[7]} ${w[8]} ${w[9]}"
    echo "function 1 other events $((16#${w[10]})), their register at the last: ${w[11]}; every status bit seen: ${w[12]}"
    echo "transfers lost to a full ring: data in $((16#${w[13]})), messages in $((16#${w[14]})), data out $((16#${w[15]})), messages out $((16#${w[16]})); words from the host $((16#${w[17]})), the last ${w[18]}"
    ;;
fromhost)
    # what the firmware has made of the data packets from the host
    # (fw/src/fromhost.rs, `Seen`: 9 words, 8 in an older image)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/8fromhost4SEEN$/ {print $1}' "$sym")
    size=$(awk '/8fromhost4SEEN$/ {print $2}' "$sym")
    [ -n "$addr" ] || { echo "no counters of data from the host among the symbols of $sym" >&2; exit 1; }
    n=$((16#$size / 4))
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" "$n" | cut -d: -f2))
    [ "${#w[@]}" = "$n" ] || { echo "read ${#w[@]} words of $n" >&2; exit 1; }
    echo "frames from the host: data $((16#${w[0]})), management $((16#${w[1]}))"
    echo "packets dropped: checksum $((16#${w[2]})), interface not active $((16#${w[3]})), senseless $((16#${w[4]}))"
    echo "blocks handed to the controller $((16#${w[5]})); none to hand $((16#${w[6]})) times, no descriptor $((16#${w[7]})) times"
    [ "$n" -gt 8 ] && echo "replenish waited for a block to come back $((16#${w[8]})) times"
    ;;
tohost)
    # what the firmware has queued for the host as data, and what the host
    # has taken (fw/src/tohost.rs, `Seen`: 4 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/6tohost4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no counters of data for the host among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 4 | cut -d: -f2))
    [ "${#w[@]}" = 4 ] || { echo "read ${#w[@]} words of 4" >&2; exit 1; }
    echo "queued for the host: $((16#${w[1]})) descriptors in $((16#${w[0]})) calls; taken by the host: $((16#${w[2]})) packets, $((16#${w[3]})) descriptors"
    ;;
txcfm)
    # what the firmware has confirmed of the frames the hardware sent
    # (fw/src/txcfm.rs, `Seen`: 14 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/5txcfm4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no confirmation counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 14 | cut -d: -f2))
    [ "${#w[@]}" = 14 ] || { echo "read ${#w[@]} words of 14" >&2; exit 1; }
    echo "events $((16#${w[0]})), left at an A-MPDU not yet done $((16#${w[1]}))"
    echo "frames by themselves: $((16#${w[2]})), acknowledged $((16#${w[3]})), sent again $((16#${w[4]}))"
    echo "members of A-MPDUs: $((16#${w[5]})), acknowledged $((16#${w[6]})), sent again $((16#${w[7]})); A-MPDUs $((16#${w[8]})), $((16#${w[9]})) without a Block Ack; pushed again at once $((16#${w[10]}))"
    echo "confirmations to the host $((16#${w[11]})); members without a buffer $((16#${w[12]})); A-MPDUs ended without their first frame $((16#${w[13]}))"
    ;;
txctl)
    # what the firmware's TX control path has done (fw/src/txctl.rs, `Seen`:
    # 12 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/5txctl4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no TX control counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 12 | cut -d: -f2))
    [ "${#w[@]}" = 12 ] || { echo "read ${#w[@]} words of 12" >&2; exit 1; }
    echo "frames pushed $((16#${w[0]})), chained by themselves $((16#${w[1]}))"
    echo "chains: new heads $((16#${w[2]})), new tails $((16#${w[3]})); queue still active (MAC reset) $((16#${w[4]})), onto itself $((16#${w[5]}))"
    echo "queues halted $((16#${w[6]})), DMA slow to stop $((16#${w[7]})); EAPOL frames $((16#${w[8]}))"
    echo "THDs completed: A-MPDU members $((16#${w[9]})), management $((16#${w[10]})), data by themselves $((16#${w[11]}))"
    ;;
rxring)
    # the firmware's RX rings (fw/src/rxring.rs, `Seen`: 25 words; an older
    # image has 11)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/6rxring4SEEN$/ {print $1}' "$sym")
    size=$(awk '/6rxring4SEEN$/ {print $2}' "$sym")
    [ -n "$addr" ] || { echo "no RX ring counters among the symbols of $sym" >&2; exit 1; }
    n=$((16#$size / 4))
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" "$n" | cut -d: -f2))
    [ "${#w[@]}" = "$n" ] || { echo "read ${#w[@]} words of $n" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "RX descriptors prepared $(d 0); space released: ring 1 $(d 9), ring 2 $(d 10)"
    echo "ring 2: drains $(d 1), entries $(d 2): Trigger $(d 3), Block Ack $(d 4), other $(d 5), empty $(d 6); malformed $(d 7), wrong pattern $(d 8)"
    if [ "$n" -gt 11 ]; then
        echo "ring 1: interrupts $(d 11), runs $(d 12), frames $(d 13): uploaded $(d 14), kept back $(d 15), refused $(d 16); released at once $(d 17), behind the uploads $(d 18)"
        echo "ring 1 runs ended: empty $(d 19), budget $(d 20), no host buffer $(d 21); batches flushed $(d 22); chains without their last $(d 23), wrong pattern $(d 24)"
    fi
    if [ "$n" -gt 25 ]; then
        echo "ring 1: not sent (the upload had no descriptor) $(d 25)"
    fi
    if [ "$n" -gt 26 ]; then
        echo "initialisations of both rings $(d 26)"
    fi
    ;;
hetb)
    # the firmware's answers to HE Trigger frames (fw/src/hetb.rs, `Seen`: 34
    # words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/4hetb4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no Trigger frame counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 34 | cut -d: -f2))
    [ "${#w[@]}" = 34 ] || { echo "read ${#w[@]} words of 34" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "Trigger frames $(d 0): not for us $(d 1), too late to answer $(d 2), asking for too little $(d 3)"
    echo "by type: basic $(d 4), beamforming report $(d 5), MU-BAR $(d 6), MU-RTS $(d 7), buffer status $(d 8), GCR MU-BAR $(d 9), bandwidth query $(d 10), NDP feedback $(d 11), others $(($(d 12) + $(d 13) + $(d 14) + $(d 15) + $(d 16) + $(d 17) + $(d 18) + $(d 19)))"
    echo "answers: padding $(d 20), buffer status $(d 21), QoS Null $(d 22); withheld, cancelled before $(d 23)"
    echo "ends: done $(d 24), cancelled $(d 25) ($(d 26) before the answer), done without an answer $(d 27); hardware slow $(d 28)"
    echo "the last for us: common info 0x${w[29]}, user info 0x${w[30]}, length 0x${w[31]}; answered $(((16#${w[33]} - 16#${w[32]}) & 0xffffffff)) us after it was read"
    ;;
txreset)
    # the firmware's TX initialisation, resets and flushes
    # (fw/src/txreset.rs, `Seen`: 13 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/7txreset4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no TX reset counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 13 | cut -d: -f2))
    [ "${#w[@]}" = 13 ] || { echo "read ${#w[@]} words of 13" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "initialisations $(d 0), resets $(d 1) (asked for by the host $(d 2)); flushes of a list $(d 3), of a queue $(d 4)"
    echo "frames flushed: the host's $(d 5), the firmware's own $(d 6); handed back to be sent again $(d 7); a host frame on queue 5 $(d 8)"
    echo "TX paused $(d 9), resumed $(d 10); timeouts set $(d 11); frames kept by a reset, to go out again: $(d 12)"
    ;;
reset)
    # a reset of the MAC, as the firmware's recoverable asserts do it: the TX
    # scheduler sets the event when it finds the request (under traffic)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/7txreset13RESET_REQUEST$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no reset request word among the symbols of $sym" >&2; exit 1; }
    "$0" poke "$addr" 1
    ;;
txframe)
    # what the frames the firmware sends by itself have done
    # (fw/src/txframe.rs, `Seen`: 17 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/7txframe4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no counters of the firmware's own frames among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 17 | cut -d: -f2))
    [ "${#w[@]}" = 17 ] || { echo "read ${#w[@]} words of 17" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "taken from the pool $(d 0), none free $(d 1); pushed $(d 2), postponed $(d 3), dropped $(d 4); released unsent $(d 10)"
    echo "done $(d 5): callbacks $(d 6), acknowledged $(d 7), retry limit $(d 8); kept by their owner $(d 9)"
    echo "built: Null $(d 11), QoS Null $(d 12) (for the proper null $(d 13)); an A-MPDU closed first $(d 14); low power off $(d 15); no channel context or band $(d 16)"
    ;;
mm)
    # MM's messages by id (fw/src/mm.rs, `SEEN`: 28 words in the order of its
    # `IDS`); messages that never came are left out
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/2mm4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no MM message counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 28 | cut -d: -f2))
    [ "${#w[@]}" = 28 ] || { echo "read ${#w[@]} words of 28" >&2; exit 1; }
    names=(reset start version add_if remove_if sta_add sta_del set_filter set_beacon_int set_basic_rates set_bssid \
        set_edca set_vif_state set_slottime ba_add ba_del chan_ctxt_unlink chan_ctxt_update set_coex set_rf_calib \
        get_mac_addr set_txpwr_idx_lvl set_txpwr_ofst set_stack_start get_fw_version set_txpwr_lvl_adj force_idle tsf_move)
    line=""
    for i in $(seq 0 27); do
        n=$((16#${w[$i]}))
        [ "$n" = 0 ] || line="$line ${names[$i]} $n,"
    done
    echo "MM messages handled (runs, a deferred one counted each time):${line%,}"
    haddr=$(awk '/2mm7HW_SEEN$/ {print $1}' "$sym")
    if [ -n "$haddr" ]; then
        # shellcheck disable=SC2207
        hw=($("$0" peek "$haddr" 4 | cut -d: -f2))
        echo "configuration messages: deferred to go idle $((16#${hw[0]})), done $((16#${hw[1]})), refused or dropped $((16#${hw[2]})); the MAC not idle where it had to be $((16#${hw[3]}))"
    fi
    vaddr=$(awk '/3vif4SEEN$/ {print $1}' "$sym")
    if [ -n "$vaddr" ]; then
        # fw/src/vif.rs, `Seen`: 6 words
        # shellcheck disable=SC2207
        v=($("$0" peek "$vaddr" 6 | cut -d: -f2))
        echo "interfaces: added $((16#${v[0]})), removed $((16#${v[1]})), made active $((16#${v[2]})), inactive $((16#${v[3]})), refused $((16#${v[4]})); an interface's timer ran $((16#${v[5]})) (expected 0)"
    fi
    saddr=$(awk '/7stamgmt4SEEN$/ {print $1}' "$sym")
    if [ -n "$saddr" ]; then
        # fw/src/stamgmt.rs, `Seen`: 5 words
        # shellcheck disable=SC2207
        s=($("$0" peek "$saddr" 5 | cut -d: -f2))
        echo "stations: added $((16#${s[0]})), removed $((16#${s[1]})), refused $((16#${s[2]})); key RAM: the address found at another entry $((16#${s[3]})), time-outs $((16#${s[4]}))"
    fi
    caddr=$(awk '/4chan4SEEN$/ {print $1}' "$sym")
    if [ -n "$caddr" ]; then
        # fw/src/chan.rs, `Seen`: 8 words
        # shellcheck disable=SC2207
        c=($("$0" peek "$caddr" 8 | cut -d: -f2))
        echo "channel contexts: links $((16#${c[0]})), unlinks $((16#${c[1]})), switches $((16#${c[2]})), updates $((16#${c[3]})) (retunes $((16#${c[4]}))), Nulls $((16#${c[5]})); not ported $((16#${c[6]})), timers $((16#${c[7]})) (both expected 0)"
    fi
    ;;
timertest)
    # the firmware's test timer (fw/src/timer.rs, `TEST_REQUEST`): armed that
    # many microseconds ahead; when it fires, the log says how late
    us=${1:?timertest <microseconds>}
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/5timer12TEST_REQUEST$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no test timer among the symbols of $sym" >&2; exit 1; }
    "$0" poke "$addr" "$(printf '%x' "$us")"
    ;;
faulttest)
    # the main loop faults on purpose (fw/src/vectors.rs, `FAULT_TEST`): 1 an
    # undefined instruction, 2 a read from 0x30000000. The firmware then
    # answers the host's messages only (post-mortem): `fault`, `fwlog`, `peek`
    n=${1:?faulttest <1|2>}
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/7vectors10FAULT_TEST$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no fault test among the symbols of $sym" >&2; exit 1; }
    "$0" poke "$addr" "$n"
    ;;
fault)
    # the last fault (fw/src/vectors.rs, `Fault`: 19 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/7vectors5FAULT$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no fault record among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 19 | cut -d: -f2))
    [ "${#w[@]}" = 19 ] || { echo "read ${#w[@]} words of 19" >&2; exit 1; }
    echo "faults $((16#${w[0]})); exception $((16#${w[1]})); r0-r3 ${w[2]} ${w[3]} ${w[4]} ${w[5]}, r12 ${w[6]}, lr ${w[7]}, pc ${w[8]}, xPSR ${w[9]}"
    echo "EXC_RETURN ${w[10]}, sp ${w[11]}; CFSR ${w[12]}, HFSR ${w[13]}, MMFAR ${w[14]}, BFAR ${w[15]}; at ${w[16]} us"
    echo "post-mortem: passes $((16#${w[17]})), host message events $((16#${w[18]}))"
    ;;
timers)
    # MM's timers, the firmware's timer service (fw/src/timer.rs, `Seen`: 7
    # words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/5timer4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no timer counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 7 | cut -d: -f2))
    [ "${#w[@]}" = 7 ] || { echo "read ${#w[@]} words of 7" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "timers set $(d 0) (for a time already past $(d 2)), cleared $(d 1), fired $(d 3); interrupts $(d 4), event runs $(d 5), without a callback $(d 6)"
    ;;
messages)
    # the kernel's messages by task, and the debug task's (fw/src/kernel.rs,
    # `MSG_SEEN`: 17 words; fw/src/debug.rs, `SEEN`: 3 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/6kernel8MSG_SEEN$/ {print $1}' "$sym")
    daddr=$(awk '/5debug4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] && [ -n "$daddr" ] || { echo "no message counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 17 | cut -d: -f2))
    [ "${#w[@]}" = 17 ] || { echo "read ${#w[@]} words of 17" >&2; exit 1; }
    # shellcheck disable=SC2207
    dw=($("$0" peek "$daddr" 3 | cut -d: -f2))
    [ "${#dw[@]}" = 3 ] || { echo "read ${#dw[@]} words of 3" >&2; exit 1; }
    tasks=(mm debug scan ours scanu me sm apm bam 9 10 rm twt)
    line=""
    for i in $(seq 0 12); do
        n=$((16#${w[$i]}))
        [ "$n" = 0 ] || line="$line $i:${tasks[$i]} $n,"
    done
    echo "messages handled (task:name count):${line%,}"
    echo "without a handler $((16#${w[13]})), deferred $((16#${w[14]})), kept by their handler $((16#${w[15]})), odd status $((16#${w[16]}))"
    echo "debug task: memory reads $((16#${dw[0]})) (always-on bus $((16#${dw[1]}))), start confirms $((16#${dw[2]}))"
    ;;
events)
    # how often each kernel event has run (fw/src/kernel.rs, `Seen`: 28 words
    # by bit, 31 first, and the bits without a handler); bits that never ran
    # are left out
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/6kernel4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no kernel event counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 29 | cut -d: -f2))
    [ "${#w[@]}" = 29 ] || { echo "read ${#w[@]} words of 29" >&2; exit 1; }
    names=(reset dma1 mm_timer ke_timer ipc_msg messages hw_idle tbtt_a tbtt_b hostmsg_in rx_release rx_upload rx \
        sleepinfo txframe txcfm4 txcfm3 txcfm2 txcfm1 txcfm0 ipc_rxbuf dma0 txsched fromhost tohost_done hostmsg_done \
        replenish radar)
    line=""
    for i in $(seq 0 27); do
        n=$((16#${w[$i]}))
        [ "$n" = 0 ] || line="$line $((31 - i)):${names[$i]} $n,"
    done
    echo "event runs (bit:name count):${line%,}"
    echo "events without a handler: $((16#${w[28]}))"
    ;;
mainloop)
    # what the firmware's main loop has done, the deepest the stack went, the
    # vendor's prints (fw/src/mainloop.rs, `Seen`: 6 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/8mainloop4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no main loop counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 6 | cut -d: -f2))
    [ "${#w[@]}" = 6 ] || { echo "read ${#w[@]} words of 6" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "passes $(d 0), wfi $(d 1)"
    echo "stack: deepest at 0x${w[2]}, $(d 3) of 5120 bytes never touched (0: not looked at yet)"
    echo "vendor prints $(d 4), cut at 255 bytes $(d 5)"
    ;;
heap)
    # the kernel's heap: what is taken of its 7168 bytes, blocks taken and
    # given back (fw/src/heap.rs, `Heap`: 9 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/6kernel4HEAP$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no kernel heap among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 9 | cut -d: -f2))
    [ "${#w[@]}" = 9 ] || { echo "read ${#w[@]} words of 9" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    # (every word read is a message of its own, 20 bytes and a block: the two
    # counts are not of one moment)
    echo "heap: $(d 3) bytes of $(d 1) taken, 20 of them by this read; at most $(d 4); blocks taken $(d 5), given back $(d 6)"
    echo "full $(d 7), refused (no block, or given back twice) $(d 8)"
    ;;
phy)
    # the channel switch: the channel set, how often and how long
    # (fw/src/phy.rs, `Seen`: 6 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/3phy4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no channel switch counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 6 | cut -d: -f2) $("$0" peek 0018272c 2 | cut -d: -f2))
    [ "${#w[@]}" = 8 ] || { echo "read ${#w[@]} words of 8" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "channel: $(($(d 6) >> 16)) MHz in $((20 << ($(d 6) >> 8 & 0xff))) MHz around $(($(d 7) & 0xffff)); switches $(d 0), set already $(d 1)"
    echo "a switch took $(d 2) us, at most $(d 3); semaphores waited for $(d 4), given up $(d 5)"
    ;;
machw)
    # what the MAC hardware's layer has done: its interrupt, going idle, the
    # recoveries (fw/src/machw.rs, `Seen`: 19 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/5machw4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no MAC hardware counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 19 | cut -d: -f2))
    [ "${#w[@]}" = 19 ] || { echo "read ${#w[@]} words of 19" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "initialised $(d 0) times; interrupts $(d 1): idle $(d 2), timers $(d 3), beacons (none expected) $(d 4)"
    echo "idle asked for $(d 5) times; forced $(d 6) (at most $(d 18) us): too late $(d 7), no interrupt $(d 8)"
    echo "errors: interrupt $(d 9), timeouts $(d 10), others $(d 11); last status 0x${w[12]}; TX timeouts ignored (EDCA switch) $(d 13)"
    echo "resets: state machines $(d 14) (refused $(d 15)), whole MAC $(d 16) (did not go idle: $(d 17))"
    ;;
rxupload)
    # what the firmware's RX upload has done (fw/src/rx.rs, `Seen`: 14 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/2rx4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no RX upload counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 14 | cut -d: -f2))
    [ "${#w[@]}" = 14 ] || { echo "read ${#w[@]} words of 14" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "frames sent $(d 0); not sent: no descriptor $(d 1), buffer chain short $(d 2); refused (length) $(d 3); descriptors $(d 4), frames in more than one buffer $(d 5)"
    echo "packets queued by themselves $(d 6), batches queued full $(d 7)"
    echo "packets taken by the host $(d 8): frames released, sent $(d 9), not sent $(d 10); with no sent frame listed $(d 11); RX restarted $(d 12); most frames waiting $(d 13)"
    ;;
ap)
    # an access point's beacons (fw/src/ap.rs, `Seen`: 20 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/2ap4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no beacon counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 20 | cut -d: -f2))
    [ "${#w[@]}" = 20 ] || { echo "read ${#w[@]} words of 20" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "beacons due $(d 0): handed over $(d 1), out $(d 2), without the MAC's 'sent' $(d 3)"
    echo "not handed over: none from the host $(d 4), too late $(d 5), not on the channel $(d 6), the last one still there $(d 7)"
    echo "time left for it: $(d 8) to $(d 9) us; beacons from the host $(d 10), TIM changes $(d 11)"
    echo "group frames for a DTIM: kept $(d 12), sent $(d 13), given up $(d 14); clients fell asleep $(d 15), woke $(d 16); frames held for one $(d 17), given up $(d 18), given up for one that does not answer $(d 19)"
    ;;
rxrates)
    # what the access point has sent us since the last time: widths and rates, and
    # what did not arrive the first time (driver/smac, smac_rx_rates)
    "$0" sh 'n=$(dmesg | grep -c "aic_smac: rx rates: new")
echo 1 > /sys/module/aic8800_smac/parameters/smac_rx_rates
dmesg | awk -v n="$n" "/aic_smac: rx rates: new/ {c++} c > n && /aic_smac: rx rates:/" | sed "s/.*rx rates: //"'
    ;;
ps)
    # power save (fw/src/power.rs, `Seen`: 23 words). `ps on`, `ps off`: the
    # switch, by iw, then what has been done so far
    case "${1:-}" in
    on | off) "$0" sh "iw dev wlan0 set power_save $1; iw dev wlan0 get power_save" ;;
    esac
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/5power4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no power save counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 23 | cut -d: -f2))
    [ "${#w[@]}" = 23 ] || { echo "read ${#w[@]} words of 23" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    states=(off awake asking asleep)
    echo "state ${states[$(d 0)]:-$(d 0)}; dozes $(d 1), together $(d 2) ms; woken by a frame to send $(d 11)"
    echo "beacons heard asleep $(d 4): with frames for us $(d 5), for the group $(d 6)"
    echo "Nulls: asleep $(d 7), awake $(d 8), not acknowledged $(d 9), not sent $(d 10)"
    echo "after a beacon with our bit: the Null acknowledged $(d 18) times, at most $(d 19) us later; the first frame $(d 20) times, $(($(d 20) ? $(d 21) / $(d 20) : 0)) us later on the average, $(d 22) at most"
    echo "too late: idle $(d 12), awake $(d 13); at most $(d 15) us to fall asleep, $(d 14) us to wake"
    echo "kept awake $(d 16) times, the last time by 0x${w[17]} (1 interrupt, 2 MM, 4 TX, 8 upload, 10 channel, 20 MAC state)"
    ;;
rxframe)
    # what the firmware's per-frame RX handling has done (fw/src/rxframe.rs,
    # `Seen`: 16 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/7rxframe4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no RX frame handling counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 16 | cut -d: -f2))
    [ "${#w[@]}" = 16 ] || { echo "read ${#w[@]} words of 16" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "frames $(d 0); kept back: zero length $(d 1), no buffer descriptor $(d 2), our own echoed $(d 3)"
    echo "handed on untouched: not received well or no key RAM entry $(d 4), key index out of range $(d 5), station not valid $(d 6), interface not active $(d 7)"
    echo "out of sync $(d 8) (frame control bit 7: $(d 9)); shadow entry: beacons $(d 10), others $(d 11); station interface $(d 12), other $(d 13)"
    echo "beacons $(d 14), into the RSSI average $(d 15)"
    ;;
txbw)
    # what the firmware's bandwidth drop has done (fw/src/txbw.rs, `Seen`: 26
    # words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/4txbw4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no bandwidth drop counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 26 | cut -d: -f2))
    [ "${#w[@]}" = 26 ] || { echo "read ${#w[@]} words of 26" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "IRQ 3 interrupts $(d 0): HE protocol triggers $(d 1); bandwidth drops of AC 0-3 $(d 2) $(d 3) $(d 4) $(d 5), polled $(d 6); to 20/40/80 MHz $(d 7) $(d 8) $(d 9)"
    echo "nothing to do: a frame by itself not done ahead $(d 10), no A-MPDU $(d 11); the A-MPDU not closed yet $(d 18)"
    echo "behind the split point: one frame $(d 12), a new A-MPDU $(d 13) (the same descriptor $(d 14), already an A-MPDU $(d 19)), frames by themselves for want of a descriptor $(d 15) or of fit $(d 16) ($(d 17) frames)"
    echo "asserts (MAC reset): no frame $(d 20), head not an A-MPDU's first $(d 21), width with no split point $(d 22), split point the last frame $(d 23), nothing behind it $(d 24); too long for the widest width $(d 25)"
    ;;
txirq)
    # what the firmware's TX interrupt has done (fw/src/txirq.rs, `Seen`: 30
    # words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/5txirq4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no TX interrupt counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 30 | cut -d: -f2))
    [ "${#w[@]}" = 30 ] || { echo "read ${#w[@]} words of 30" >&2; exit 1; }
    d() { echo $((16#${w[$1]})); }
    echo "interrupts $(d 0): queues 0-5 $(d 1) $(d 2) $(d 3) $(d 4) $(d 5) $(d 6), none $(d 7); HE trigger-based: cancelled $(d 8), done $(d 9)"
    echo "frames taken off $(d 10), held for the next exchange $(d 11); head not done $(d 12); queues run empty $(d 19)"
    echo "A-MPDUs done $(d 13): Block Ack there before the poll $(d 14), found by the poll $(d 15), none $(d 16); polls $(d 17); RTS given up $(d 18)"
    echo "Block Acks pushed $(d 20): valid $(d 21) (multi-station $(d 22)), not the A-MPDU's $(d 23); dropped while HE polls $(d 24)"
    echo "asserts (MAC reset): no A-MPDU for a Block Ack $(d 25), key index below 16 $(d 26), A-MPDU header without a frame $(d 27), RTS given up without retry limit $(d 28); air-time limit on $(d 29)"
    ;;
txagg)
    # what the firmware's A-MPDU builder has done (fw/src/txagg.rs, `Seen`:
    # 16 words; an older image has 15)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/5txagg4SEEN$/ {print $1}' "$sym")
    size=$(awk '/5txagg4SEEN$/ {print $2}' "$sym")
    [ -n "$addr" ] || { echo "no A-MPDU counters among the symbols of $sym" >&2; exit 1; }
    n=$((16#$size / 4))
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" "$n" | cut -d: -f2))
    [ "${#w[@]}" = "$n" ] || { echo "read ${#w[@]} words of $n" >&2; exit 1; }
    irq=; [ "$n" -gt 15 ] && irq=", the TX interrupt $((16#${w[15]}))"
    echo "A-MPDUs opened $((16#${w[0]})), frames joined $((16#${w[1]})); frames by themselves $((16#${w[2]})), no descriptor free $((16#${w[3]}))"
    echo "closed by: another station, TID or frame $((16#${w[4]})), a frame marked first $((16#${w[5]})), length $((16#${w[6]})), count $((16#${w[7]})), nothing in flight $((16#${w[8]}))$irq, the vendor's code $((16#${w[9]}))"
    m=$((16#${w[11]})); f=$((16#${w[12]}))
    echo "closed with one frame $((16#${w[10]})), with more $m ($f frames$( [ "$m" -gt 0 ] && echo ", $((f / m)).$(( (f * 10 / m) % 10 )) each")); split points $((16#${w[13]})); BAR mode seen $((16#${w[14]}))"
    ;;
txsched)
    # what the firmware's TX scheduler has done (fw/src/txsched.rs, `Seen`:
    # 9 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/7txsched4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no counters of the TX scheduler among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 9 | cut -d: -f2))
    [ "${#w[@]}" = 9 ] || { echo "read ${#w[@]} words of 9" >&2; exit 1; }
    echo "runs $((16#${w[0]})), ended by the air time limit $((16#${w[1]}))"
    echo "frames pushed: management $((16#${w[2]})), sent again $((16#${w[3]})), new $((16#${w[4]}))"
    echo "a window had no room $((16#${w[5]})) times; frames for a station that is gone $((16#${w[6]})), held for one asleep $((16#${w[7]})), unmarked ones for one asleep $((16#${w[8]}))"
    ;;
hostmsg)
    # what the firmware has seen of the messages to and from the host
    # (fw/src/hostmsg.rs, `Seen`: 9 words)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/7hostmsg4SEEN$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no message counters among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 9 | cut -d: -f2))
    [ "${#w[@]}" = 9 ] || { echo "read ${#w[@]} words of 9" >&2; exit 1; }
    echo "messages from the host $((16#${w[0]})), to the host $((16#${w[1]})), other packets to the host $((16#${w[2]}))"
    echo "from the host and refused (checksum, length): $((16#${w[3]})); no block $((16#${w[4]})), no descriptor $((16#${w[5]})), no kernel message $((16#${w[6]}))"
    echo "held back at the lower MAC's word: $((16#${w[7]})); packets cut to a small block: $((16#${w[8]}))"
    ;;
pktmem)
    # the packet memory's four pools (fw/src/pktmem.rs, `State`: four times
    # the nine words of fw/src/pool.rs's `Pool`, two counts, and six pairs
    # of a caller that found no descriptor and how often)
    sym=$here/work/fw/aicfw.sym
    addr=$(awk '/6pktmem5STATE$/ {print $1}' "$sym")
    [ -n "$addr" ] || { echo "no packet memory among the symbols of $sym" >&2; exit 1; }
    # shellcheck disable=SC2207
    w=($("$0" peek "$addr" 50 | cut -d: -f2))
    [ "${#w[@]}" = 50 ] || { echo "read ${#w[@]} words of 50" >&2; exit 1; }
    i=0
    for name in "descriptors" "small blocks" "message blocks" "data blocks"; do
        o=$((i * 9))
        printf '%-15s %3d of %3d free, fewest ever %3d, none there %d times; %d bytes each, %s to %s\n' \
            "$name" $((16#${w[o + 4]})) $((16#${w[o + 3]})) $((16#${w[o + 5]})) $((16#${w[o + 6]})) \
            $((16#${w[o + 2]} - 4)) "${w[o]}" "${w[o + 1]}"
        i=$((i + 1))
    done
    echo "frees of what is no block: $((16#${w[36]})); of blocks that were free: $((16#${w[37]}))"
    # (the return address: work/fw/aicfw.lst says whose)
    for i in 0 1 2 3 4 5; do
        n=$((16#${w[39 + 2 * i]}))
        [ "$n" = 0 ] && continue
        if [ "$i" = 5 ]; then who="other callers"; else who="the call that returns to 0x${w[38 + 2 * i]}"; fi
        echo "no descriptor for $who: $n times"
    done
    ;;
poke)
    # one word of the chip's memory or a register, written by our firmware
    # on a message of the driver's (smac_poke): for experiments
    addr=${1:?poke <hex address> <hex value>}
    value=${2:?poke <hex address> <hex value>}
    remote <<EOF
echo "$addr $value" > \$(echo /sys/module/aic8800_*/parameters/smac_poke) || echo "refused"
dmesg | grep "aic_smac: poke" | tail -1
EOF
    ;;
rc)
    # a slot of fw/src/rate.rs (there are four), where and as large as the
    # build's symbols say (the image in the chip must be this tree's build)
    slot=${1:-0}
    sym=$here/work/fw/aicfw.sym
    read -r addr size < <(awk '/4rate4SLOT$/ {print $1, $2}' "$sym") || true
    [ -n "${addr:-}" ] || { echo "no rate control slots among the symbols of $sym" >&2; exit 1; }
    bytes=$((0x$size / 4))
    "$0" peek "$(printf '%x' $((0x$addr + bytes * slot)))" $(((bytes + 3) / 4)) | python3 "$here/tools/rcstate.py"
    ;;
fixrate)
    sta=${1:?fixrate <station> [hex rate]}
    remote <<EOF
echo "aic_smac-fixrate-mark \$\$" > /dev/kmsg
echo "$sta ${2:-}" > \$(echo /sys/module/aic8800_*/parameters/smac_fix_rate) || echo "refused"
dmesg | awk -v m="aic_smac-fixrate-mark \$\$" 'index(\$0, m) {on = 1; n = 0; next}
    on && /aic_smac: (fixed rate|this firmware)/ {sub(/.*aic_smac: /, ""); l[n++] = \$0}
    END {for (i = 0; i < n; i++) print l[i]}'
EOF
    ;;
restore)
    # A board that loads aic8800_smac by itself: what a session changed is in
    # RAM, and a restart undoes it.
    if [ "$(remote <<< "grep -c -x '  aic8800_smac' $before")" = 1 ]; then
        echo "its own driver is aic8800_smac: restarting it"
        remote <<EOF
sync
if dmesg | grep -q -E "Oops|Unable to handle kernel|err_lmac_reqs"; then echo b > /proc/sysrq-trigger; fi
(sleep 1; reboot) > /dev/null 2>&1 &
EOF
        sleep 20
        for _ in $(seq 50); do
            sleep 2
            remote 2>/dev/null <<< 'ip -4 -br addr show wlan0 | grep -q /' && break
        done
        remote <<EOF
$snapshot
snapshot
echo "kernel oopses: \$(dmesg | grep -c -E 'Oops|Unable to handle')"
EOF
        exit 0
    fi
    # the board's own driver gets the board's own firmware
    "$here/tools/exp-fw.sh" unstage
    remote <<EOF
if dmesg | grep -q -E "Oops|Unable to handle kernel|err_lmac_reqs"; then
    echo "kernel has oopsed or the driver's init failed: rebooting with sysrq-b"
    sync
    echo b > /proc/sysrq-trigger
    exit 0
fi
# what is ours: the wpa_supplicant of \`connect\`, the throughput server
# (by path: the board's pkill -x does not find a process by its name)
pkill -f /run/aicfw/ 2>/dev/null
ip link set wlan0 down 2>/dev/null || true
for m in aic8800_smac aic8800_fdrv; do
    [ ! -d /sys/module/\$m ] || rmmod \$m
done
modprobe aic8800_fdrv
sleep 3
echo "restored: size \$(awk '\$1=="aic8800_fdrv" {print \$2}' /proc/modules), smac: \$(grep -c ' aic_smac_rx' /proc/kallsyms)"
# The modules the session brought in, by name (mac80211, and what it and
# its software crypto pulled in), those of them that were not loaded before
# it: unused ones go, in whatever order they let go. Nothing else is
# unloaded.
if [ -f $before ]; then
    pass=0
    while [ \$pass -lt 3 ]; do
        for m in $session_modules; do
            grep -q -x "  \$m" $before && continue
            grep -q "^\$m " /proc/modules || continue
            rmmod "\$m" 2>/dev/null && echo "unloaded \$m (the session's: not loaded before it)"
        done
        pass=\$((pass + 1))
    done
fi
# The board's own, in the order of its boot. Its DHCP client for wlan0, by
# the command line \`load\` took it down with (no ifup: that counts the
# interface up once more in /run/ifstate). Then wpa_supplicant, and wpa_cli,
# which needs it, went down with it and does not come back with it: its
# script tells the DHCP client that the link is up (USR1). A client that
# has just started also asks again by itself.
# The client is started in the background: on a wlan0 that is still down it
# does not detach, -b or not, but sleeps in front until the link is there.
# wpa_cli's script needs its pidfile: shown here.
if [ -f $before.udhcpc ] && [ "\$(ps | grep -c "[u]dhcpc.* -i wlan0")" = 0 ]; then
    \$(cat $before.udhcpc) < /dev/null > /dev/null 2>&1 &
    sleep 1
    echo "DHCP client started in the background: \$(ps | grep -c "[u]dhcpc.* -i wlan0") on wlan0, pidfile [\$(cat /var/run/udhcpc.wlan0.pid 2>/dev/null)]"
fi
rc-service wpa_supplicant start >/dev/null 2>&1 || true
# wpa_cli gives up at once while wpa_supplicant's socket is not there
i=0
while [ \$i -lt 10 ] && [ ! -S /var/run/wpa_supplicant/wlan0 ]; do sleep 0.5; i=\$((i + 1)); done
rc-service wpa_cli start >/dev/null 2>&1 || true
addr() { ip -4 -br addr show wlan0 2>/dev/null | awk '{print \$3}'; }
i=0
while [ \$i -lt 45 ] && [ -z "\$(addr)" ]; do sleep 1; i=\$((i + 1)); done
[ -n "\$(addr)" ] || echo "WLAN0 HAS NO ADDRESS after 45 s"
rm -rf /run/aicfw
EOF
    "$here/tools/exp-fw.sh" clean || true
    remote <<EOF
$snapshot
snapshot > /run/aicfw.after
if [ -f $before ]; then
    # compared apart from the rest: the BSS line, and the modules, of which
    # only the session's are ours to answer for
    rest() { awk '/^modules:/ {on = 1; next} on && !/^  / {on = 0} !on' "\$1" | grep -v "^wlan0 BSS: "; }
    mods() { awk '/^modules:/ {on = 1; next} on && !/^  / {on = 0} on {print \$1}' "\$1"; }
    rest $before > /run/aicfw.b
    rest /run/aicfw.after > /run/aicfw.a
    mods $before > /run/aicfw.mb
    mods /run/aicfw.after > /run/aicfw.ma
    ours_left=""
    others=""
    for m in \$(cat /run/aicfw.ma); do
        grep -q -x "\$m" /run/aicfw.mb && continue
        case " $session_modules " in
        *" \$m "*) ours_left="\$ours_left \$m" ;;
        *) others="\$others +\$m" ;;
        esac
    done
    for m in \$(cat /run/aicfw.mb); do
        grep -q -x "\$m" /run/aicfw.ma || others="\$others -\$m"
    done
    bss_before=\$(grep "^wlan0 BSS: " $before)
    bss_now=\$(grep "^wlan0 BSS: " /run/aicfw.after)
    # the same BSSID on another frequency is the access point's doing (it
    # has changed its channel); another BSSID is the board's wpa_supplicant's
    if [ "\${bss_before%%,*}" = "\${bss_now%%,*}" ]; then
        bss_what="ON THE SAME BSS, WHICH IS ON ANOTHER FREQUENCY (the access point has changed its channel)"
    else
        bss_what="ON ANOTHER BSS (its own wpa_supplicant's choice after the restore)"
    fi
    same=1
    diff /run/aicfw.b /run/aicfw.a > /run/aicfw.diff || same=0
    for m in \$ours_left; do
        echo "> module \$m (the session's, still loaded)" >> /run/aicfw.diff
        same=0
    done
    if [ \$same = 1 ]; then
        but=""
        [ "\$bss_before" = "\$bss_now" ] || but="wlan0 IS \$bss_what"
        if [ -n "\$others" ]; then
            [ -z "\$but" ] || but="\$but; AND "
            but="\${but}MODULES HAVE COME (+) OR GONE (-) BY OTHER HANDS, left alone:\$others"
        fi
        if [ -z "\$but" ]; then
            echo "the board is as it was before the session:"
        else
            echo "the board is as it was before the session, BUT \$but:"
            if [ "\$bss_before" != "\$bss_now" ]; then
                echo "  before: \${bss_before:-not in the snapshot}"
                echo "  now:    \$bss_now"
            fi
        fi
        cat /run/aicfw.after
    else
        echo "THE BOARD IS NOT AS IT WAS BEFORE THE SESSION (< before, > now):"
        cat /run/aicfw.diff
        if [ "\$bss_before" != "\$bss_now" ]; then
            echo "and wlan0 is \$bss_what: before: \${bss_before:-not in the snapshot}; now: \$bss_now"
        fi
        [ -z "\$others" ] || echo "and modules have come (+) or gone (-) by other hands, left alone:\$others"
        echo "now:"
        cat /run/aicfw.after
    fi
else
    echo "no snapshot from before the session; the board now:"
    cat /run/aicfw.after
fi
rm -f $before $before.udhcpc /run/aicfw.after /run/aicfw.diff /run/aicfw.a /run/aicfw.b /run/aicfw.ma /run/aicfw.mb
echo "kernel oopses: \$(dmesg | grep -c -E 'Oops|Unable to handle')"
EOF
    ;;
*)
    sed -n '3,45p' "$0" >&2
    exit 2
    ;;
esac
