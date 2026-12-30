#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# The regression on the test board, on top of tools/exp-smac.sh. Addresses and networks are work/board/env's
# (tools/board.env.example).
#
#   tools/board-regress.sh start     load the repository's image and driver, put the test
#                                    networks' credentials and configurations on the board's
#                                    tmpfs, associate (SAE, 5 GHz), ping, 6 s of throughput
#   tools/board-regress.sh reload    load the repository's image anew (after a rebuild)
#   tools/board-regress.sh run       both networks: 40 s each way, 10 reassociations, 3 rounds
#                                    of roaming 2.4 <-> 5 GHz, 40 s each way with a PTK rekey
#                                    every 30 s; about 13 minutes
#   tools/board-regress.sh cycles g256|e192 [n]
#                                    of `run` only one network's 40 s each way and its
#                                    reassociations (10)
#   tools/board-regress.sh ab <tree> <label> <label of ours> [up|down|both]
#                                    throughput of the repository's image against the image of
#                                    another tree, loaded in turn: ours ours, theirs theirs,
#                                    ours ours, 40 s each (each way with `both`); uplink
#                                    unless told otherwise
#   tools/board-regress.sh alt <tree> <label> <label of ours> [up|down|both] [rounds]
#                                    the same with as many runs of one image as of the other,
#                                    for a difference `ab` leaves open: <rounds> times (3)
#                                    theirs twice, then ours twice, each loaded anew. NET=<name>:
#                                    on another network than g256-5; <tree> "vendor": the board's
#                                    own driver and firmware (which cannot do GCMP-256)
#   tools/board-regress.sh lat [rounds]
#                                    how long a ping takes, the board's own driver and ours loaded
#                                    in turn (4 rounds; NET=<name>, mix-5): with nothing else going
#                                    on, and beside 20 Mbit/s in 30 bursts a second from the
#                                    board; 30 s each. A line each: median, 95th and 99th
#                                    percentile, the longest (ms), how many were lost
#   tools/board-regress.sh stop      the board's own firmware and driver back, our files gone,
#                                    and what the board looks like then
#
# A run of `ab` or `alt` is a line: label, start, Mbit/s each way, and what
# the board's CPUs did meanwhile (user time there is other work).
# tools/altstat.awk makes means and standard errors of such lines.
#
# Before every part and every run: is it still the same boot of the board, and
# is it cooler than TEMP_MAX (degrees, 85)? If not,
# the script ends with exit code 3 and leaves the board as it is.
#
# Results go to standard output; nothing of the secrets is printed. The
# secrets are in work/secret/: g256.pw, e192/{ca.pem,
# client.pem, client.key}; the throughput server is work/board/bin/tput
# (tools/tput.c built with tools/board-cc).
#
# `ab`: one 40 s uplink run of the same image scatters by 12 Mbit/s, so a
# stage is compared with the one before by loading both in one session. The
# other tree is a `git worktree` of the older commit whose work/ has links to
# this one's vendor, board and driver, built with its own fw/build.sh:
#
#   git worktree add --detach /some/where <commit>
#   mkdir /some/where/work
#   for d in vendor board driver; do ln -s "$PWD/work/$d" /some/where/work/$d; done
#   (cd /some/where && fw/build.sh)
set -u

repo=$(cd "$(dirname "$0")/.." && pwd)
x=$repo/tools/exp-smac.sh
cfg=$repo/work/board/ssh_config
env=$repo/work/board/env
[ -f "$env" ] || { echo "no $env: copy tools/board.env.example there and fill it in" >&2; exit 1; }
. "$env"
board=$BOARD_ADDR                           # the board's wlan0 on the test network
gw=$BOARD_GW
# the access point's BSSes for the two test networks: 2.4 GHz, 5 GHz
g256_bss="$BSS_G256_2 $BSS_G256_5"
e192_bss="$BSS_E192_2 $BSS_E192_5"

tput() {    # seconds, direction
    python3 "$repo/tools/tput.py" "$board" --secs "$1" --dir "$2"
}

server() {
    # by path: the board's pkill -x does not find a process by its name
    "$x" sh "pkill -f /run/aicfw/tput; sleep 0.3; nohup /run/aicfw/tput $board > /dev/null 2>&1 &
sleep 0.5"
}

# The board's kernel log, kept on this host while a command below runs, with a
# line every 2 s of what a slow death would show in (uptime, load, memory,
# temperatures) and a slow run (signal, frames; with our driver only): a board
# that dies in the middle of `run` leaves nothing else to say why, unless it has
# memory reserved for ramoops. What the kernel says in the instant it dies may
# still not get out this way.
klog() {    # what runs
    local dir=$repo/work/board/klog
    mkdir -p "$dir"
    klog_file=$dir/$(date '+%Y%m%d-%H%M%S')-$1.txt
    echo "host time $(date '+%F %T')" > "$klog_file"
    ssh -F "$cfg" -o ServerAliveInterval=5 -o ServerAliveCountMax=3 board sh -s >> "$klog_file" 2>&1 <<'EOF' &
echo "aicfw: kernel log followed from here" > /dev/kmsg
# (a reader the log has overtaken gets an error: begin again)
while :; do cat /dev/kmsg; echo "(log reader ended)"; sleep 1; done &
while :; do
    echo "== up $(cut -d' ' -f1 /proc/uptime) load $(cut -d' ' -f1-3 /proc/loadavg) $(awk '/^(MemAvailable|SUnreclaim)/ {printf "%s %s ", $1, $2}' /proc/meminfo)temp $(cat /sys/class/thermal/thermal_zone*/temp 2>/dev/null | tr '\n' ' ')$(iw dev wlan0 station dump 2>/dev/null | awk '/^\t(signal|tx failed|tx packets|rx packets):/ {sub(/^\t/, ""); split($0, f, ":"); gsub(/[ \t]+/, "", f[1]); split(f[2], v, " "); printf "%s %s ", f[1], v[1]}')" || exit
    sleep 2
done
EOF
    klog_pid=$!
    trap 'kill "$klog_pid" 2>/dev/null; echo "the board'\''s kernel log meanwhile: $klog_file"' EXIT
}

# A board that has started anew runs its own driver, and what follows would
# measure nothing.
# So before every part: is it still the boot we began with? If not, or if it is
# gone, end here. The same when it is too hot: not every kernel slows a board
# down by itself.
boot_id() { # and the temperature in thousandths of a degree
    timeout 15 "$x" sh 'echo $(cat /proc/sys/kernel/random/boot_id /sys/class/thermal/thermal_zone0/temp)' 2>/dev/null
}

still_up() {
    local now temp
    for _ in 1 2 3; do
        read -r now temp <<< "$(boot_id)"
        [ -n "$now" ] && break
        sleep 2
    done
    if [ -z "$now" ]; then
        echo "THE BOARD DOES NOT ANSWER: nothing further done to it, $(date '+%T')"
    elif [ "$now" != "$boot" ]; then
        echo "THE BOARD HAS STARTED ANEW: nothing further done to it, $(date '+%T')"
    elif ! [ "${temp:-0}" -gt 0 ] 2>/dev/null; then
        echo "NO TEMPERATURE FROM THE BOARD (\"$temp\"): stopped, $(date '+%T')"
    elif [ "$temp" -ge $((TEMP_MAX * 1000)) ]; then
        echo "THE BOARD IS AT $((temp / 1000)) DEGREES, the limit is $TEMP_MAX: stopped, $(date '+%T')"
    else
        [ "$temp" -gt "$hottest" ] && hottest=$temp
        return 0
    fi
    exit 3
}
TEMP_MAX=${TEMP_MAX:-85}
hottest=0

check() {
    "$x" sh "ping -c 5 -i 0.2 -W 1 -I wlan0 $gw | grep -E 'packets transmitted'
echo \"oops/assert: \$(dmesg | grep -c -E 'Oops|Unable to handle|ASSERT|fw panic')\""
}

load() {    # the tree whose image goes into the chip, or "vendor": the board's own
    if [ "$1" = vendor ]; then
        "$x" vendor | grep -E "loaded:|oopsed|no session"
        return
    fi
    sha256sum "$1/work/fw/image/fmacfw_8800d80_h_u02.bin" | cut -c1-16
    FROM=$1 "$x" load | grep -E "sha256|loaded:|oopsed|registered"
    echo "load exit $?"
    "$x" up | grep -E "our firmware|fw: |firmware interface|channel context|Oops|ASSERT|panic"
}

state() {   # configuration name
    "$x" sh "wpa_cli -p /run/aicfw/wpa-$1 -i wlan0 status | grep -E '^bssid|^freq|wpa_state|key_mgmt' | tr '\n' ' '; echo
echo \"key negotiations: \$(grep -c 'Key negotiation completed' /run/aicfw/wpa-$1.log), disconnects: \$(grep -c 'CTRL-EVENT-DISCONNECTED' /run/aicfw/wpa-$1.log)\"
iw dev wlan0 station dump | grep -E 'tx retries|tx failed|connected time' | tr '\n' ' '; echo
echo \"oops/assert: \$(dmesg | grep -c -E 'Oops|Unable to handle|ASSERT|fw panic')\""
}

network() { # g256 | e192, then its 2.4 GHz and 5 GHz BSSID
    still_up
    echo "==== $1: 40 s each way, $(date '+%T')"
    "$x" connect "$1-5"
    tput 40 both
    state "$1-5"
    still_up
    echo "==== $1: reassociations, $(date '+%T')"
    "$x" cycle "$1-5" 10
    still_up
    echo "==== $1: roaming, $(date '+%T')"
    "$x" connect "$1"
    "$x" roam "$1" 3 "$2" "$3"
    still_up
    echo "==== $1: 40 s each way with a PTK rekey every 30 s, $(date '+%T')"
    "$x" connect "$1-rk"
    tput 40 both
    state "$1-rk"
}

# What other work takes of the board's CPUs during a run shows as user time (ours
# is kernel time: the driver, software GCMP, TCP), and a run with much of it is
# low by 5 to 20 Mbit/s. So every run says what the board's CPUs did.
cpu_times() {
    "$x" sh "awk '/^cpu /{print \$2 + \$3, \$4 + \$7 + \$8, \$5 + \$6}' /proc/stat"
}

run40() {   # label, direction
    local at before out after
    still_up
    at=$(date '+%T')
    before=$(cpu_times)
    out=$(tput 40 "$2" 2>&1 | tr '\n' ' ')
    after=$(cpu_times)
    echo "$1 $at $out $(echo "$before $after" | awk '{u = $4 - $1; k = $5 - $2; i = $6 - $3; t = u + k + i
        if (t > 0) printf "board CPU: user %.0f%%, kernel %.0f%%, idle %.0f%%", 100 * u / t, 100 * k / t, 100 * i / t}')"
}

pings() {   # how many, seconds between two
    ping -c "$1" -i "$2" -W 2 "$board" | awk -v n="$1" -F'time=' '/time=/ {split($2, a, " "); t[++k] = a[1] + 0}
        END {
            for (i = 2; i <= k; i++) {v = t[i]; for (j = i - 1; j > 0 && t[j] > v; j--) t[j + 1] = t[j]; t[j + 1] = v}
            if (k) printf "median %.1f p95 %.1f p99 %.1f max %.1f lost %d", t[int((k + 1) / 2)], t[int(k * 0.95 + 0.5)], t[int(k * 0.99 + 0.5)], t[k], n - k
            else printf "no answer"
        }'
}

swap() {    # the tree whose image goes into the chip next
    still_up
    "$x" disconnect
    load "$1" | grep -E "sha256|loaded:|oopsed|our firmware"
    "$x" connect "${NET:-g256-5}" | grep -E "^freq|wpa_state|lease" | tr '\n' ' '
    echo
    server
}

case ${1:-} in
start | reload | run | cycles | ab | alt | lat)
    read -r boot _ <<< "$(boot_id)"
    [ -n "$boot" ] || { echo "the board does not answer: nothing done"; exit 3; }
    still_up
    ;;
esac
case ${1:-} in
start | reload | run | cycles | ab | alt | lat) klog "$1" ;;
esac

case ${1:-} in
start)
    date '+%T'
    load "$repo"
    ssh -F "$cfg" board sh -c "'mkdir -p /run/aicfw/e192 && chmod 700 /run/aicfw /run/aicfw/e192'"
    "$x" sh 'pkill -f /run/aicfw/tput; true'     # (its file cannot be written while it runs)
    scp -q -F "$cfg" "$repo/work/secret/g256.pw" "$repo/work/board/bin/tput" board:/run/aicfw/
    scp -q -F "$cfg" "$repo"/work/secret/e192/ca.pem "$repo"/work/secret/e192/client.pem \
        "$repo"/work/secret/e192/client.key board:/run/aicfw/e192/
    cat "$env" "$repo/tools/board-mkconf.sh" | ssh -F "$cfg" board sh -s
    echo "configurations: exit $?"
    "$x" connect g256-5
    "$x" sh 'chmod 755 /run/aicfw/tput'
    server
    check
    tput 6 both
    "$x" fwlog | tail -12
    date '+%T'
    ;;
reload)
    date '+%T'
    "$x" disconnect
    load "$repo"
    "$x" connect g256-5 | grep -E "^freq|wpa_state|lease" | tr '\n' ' '
    echo
    server
    check
    date '+%T'
    ;;
run)
    # shellcheck disable=SC2086
    network g256 $g256_bss
    # shellcheck disable=SC2086
    network e192 $e192_bss
    still_up
    echo "==== firmware log, $(date '+%T')"
    "$x" fwlog | tail -30
    date '+%T'
    echo "hottest before a part: $((hottest / 1000)) degrees"
    ;;
cycles)
    net=${2:?cycles g256|e192 [n]}
    date '+%T'
    "$x" connect "$net-5"
    server
    tput 40 both
    "$x" cycle "$net-5" "${3:-10}"
    state "$net-5"
    "$x" fwlog | tail -30
    date '+%T'
    ;;
ab)
    other=${2:?ab <tree> <label> <label of ours> [up|down|both]}
    theirs=${3:?ab <tree> <label> <label of ours> [up|down|both]}
    ours=${4:?ab <tree> <label> <label of ours> [up|down|both]}
    dir=${5:-up}
    date '+%T'
    "$x" connect g256-5 | grep -E "^freq|wpa_state|lease" | tr '\n' ' '
    echo
    server
    run40 "$ours" "$dir"
    run40 "$ours" "$dir"
    swap "$other"
    run40 "$theirs" "$dir"
    run40 "$theirs" "$dir"
    swap "$repo"
    run40 "$ours" "$dir"
    run40 "$ours" "$dir"
    "$x" sh 'echo "oops/assert: $(dmesg | grep -c -E "Oops|Unable to handle|ASSERT|fw panic")"'
    date '+%T'
    ;;
alt)
    other=${2:?alt <tree> <label> <label of ours> [up|down|both] [rounds]}
    theirs=${3:?alt <tree> <label> <label of ours> [up|down|both] [rounds]}
    ours=${4:?alt <tree> <label> <label of ours> [up|down|both] [rounds]}
    dir=${5:-up}
    rounds=${6:-3}
    date '+%T'
    for _ in $(seq "$rounds"); do
        swap "$other"
        run40 "$theirs" "$dir"
        run40 "$theirs" "$dir"
        swap "$repo"
        run40 "$ours" "$dir"
        run40 "$ours" "$dir"
    done
    still_up
    "$x" sh 'echo "oops/assert: $(dmesg | grep -c -E "Oops|Unable to handle|ASSERT|fw panic")"'
    date '+%T'
    echo "hottest before a part: $((hottest / 1000)) degrees"
    ;;
lat)
    rounds=${2:-4}
    export NET=${NET:-mix-5}
    date '+%T'
    for _ in $(seq "$rounds"); do
        for who in vendor "$repo"; do
            swap "$who"
            label=ours
            [ "$who" = vendor ] && label=vendor
            sleep 3
            echo "$label idle $(date '+%T') $(pings 300 0.1)"
            still_up
            tput 34 bursts > /dev/null 2>&1 &
            sleep 2
            echo "$label bursts $(date '+%T') $(pings 300 0.1)"
            wait $!
        done
    done
    still_up
    "$x" sh 'echo "oops/assert: $(dmesg | grep -c -E "Oops|Unable to handle|ASSERT|fw panic")"'
    date '+%T'
    ;;
stop)
    date '+%T'
    "$x" disconnect
    # restore removes what is ours and compares the board with how the
    # session's first load found it
    "$x" restore
    echo "restore exit $?"
    # and what it does not compare
    "$x" sh 'echo "services not started: $(rc-status -a | awk "/stopped|crashed/ {print \$1}" | tr "\n" " ")"
echo "DHCP clients on wlan0 (one, the pidfile one): $(ps | grep -c "[u]dhcpc.* -i wlan0"), pidfile $(cat /var/run/udhcpc.wlan0.pid)"
ps | grep "[u]dhcpc.* -i wlan0"
echo "smac symbols: $(grep -c " aic_smac_rx" /proc/kallsyms), tput processes: $(pgrep tput | wc -l), wpa_supplicant: $(pgrep -a wpa_supplicant | tr "\n" " ")"'
    date '+%T'
    ;;
*)
    sed -n '3,37p' "$0" >&2
    exit 2
    ;;
esac
