#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Stop the firmware on purpose and see how the driver gets it going again,
# in a session that `board-regress.sh start` (or reload) opened.
#
#   tools/exp-recover.sh <kind> <times> [load] [gap <s>] [scan]
#
#   kind    fault   an undefined instruction in the main loop: the firmware
#                   goes on answering messages and does nothing else
#           loop    the main loop runs in a circle, interrupts off: nothing is
#                   answered any more
#   load    with a download over TCP going on
#   scan    in the middle of a scan of wpa_supplicant's
#   gap     seconds between one recovery and the next stop (default 50: a
#           driver that has recovered twice within a minute waits before it
#           does so again)
#
# A line each: how long nothing came back from the board (ping from this host,
# 5 a second), or that it did not come back within 90 s; then what the
# kernel said. Exit code 1 if it did not come back once.
set -u
r=$(cd "$(dirname "$0")/.." && pwd)
x=$r/tools/exp-smac.sh
. "$r/work/board/env"                       # tools/board.env.example
board=$BOARD_ADDR
sym=$r/work/fw/aicfw.sym
kind=${1:?fault or loop} n=${2:?how often}
shift 2
load= scan= gap=50
while [ $# -gt 0 ]; do
    case $1 in
    load) load=load ;;
    scan) scan=scan ;;
    gap) gap=$2; shift ;;
    *) sed -n '3,20p' "$0" >&2; exit 2 ;;
    esac
    shift
done
case $kind in
fault) addr=$(awk '/7vectors10FAULT_TEST$/ {print $1}' "$sym") value=1 ;;
# "branch to itself" behind the main loop's own wfi, where a word can be written
# (the last one there: the first is power save's, never reached while that is off)
loop) addr=$(awk '/8mainloop3run>:/ {on = 1} on && /^$/ {exit} on && $NF == "wfi" {hit = 1; at = ""; next}
        on && hit && at == "" {a = strtonum("0x" substr($1, 1, length($1) - 1)); if (a % 4 == 0) at = sprintf("%x", a)}
        END {printf "%s", at}' "$r/work/fw/aicfw.lst")
    value=e7fee7fe ;;
*) sed -n '3,20p' "$0" >&2; exit 2 ;;
esac
[ -n "$addr" ] || { echo "nothing to write for $kind among the symbols of $sym" >&2; exit 1; }
lost=0
for i in $(seq "$n"); do
    log=$(mktemp)
    "$x" sh 'echo "recover-mark" > /dev/kmsg'
    ping -D -i 0.2 -W 1 "$board" > "$log" 2>&1 &
    ping=$!
    if [ -n "$load" ]; then
        timeout 45 python3 "$r/tools/tput.py" "$board" --secs 30 --dir down > /dev/null 2>&1 &
    fi
    sleep 4
    if [ -n "$scan" ]; then
        "$x" sh 'for s in /run/aicfw/wpa-*/wlan0; do [ -S "$s" ] && wpa_cli -p "${s%/wlan0}" -i wlan0 scan; done' > /dev/null
    fi
    at=$(date +%s.%N)
    "$x" poke "$addr" "$value" > /dev/null
    back=
    for _ in $(seq 90); do
        sleep 1
        # back: silent for more than a second and a half, then ten answers in three seconds
        if awk -v at="$at" -v now="$(date +%s.%N)" '/bytes from/ {t = substr($1, 2) + 0
            if (t > at && last && t - last > 1.5) gap = 1
            if (gap && t > now - 3) n++
            last = t} END {exit !(n >= 10)}' "$log"; then back=1; break; fi
    done
    kill "$ping"
    wait "$ping" 2>/dev/null
    if [ -n "$back" ]; then
        awk -v what="$kind $load $scan $i" '/bytes from/ {t = substr($1, 2) + 0; if (last && t - last > gap) gap = t - last; last = t}
            END {printf "%s: nothing for %.1f s\n", what, gap}' "$log" | tr -s ' '
    else
        # (no silence and answers to the end: what was written stopped nothing)
        awk -v what="$kind $load $scan $i" -v at="$at" '/bytes from/ {t = substr($1, 2) + 0; if (last && t > at && t - last > gap) gap = t - last; last = t}
            END {print what ": " (gap <= 1.5 && last > at + 80 ? "THE FIRMWARE DID NOT STOP" : "NOT BACK within 90 s")}' "$log" | tr -s ' '
        lost=1
    fi
    "$x" sh 'dmesg | awk "/recover-mark/ {n = 0; next} {l[n++] = \$0} END {for (i = 0; i < n; i++) print l[i]}" |
        grep -E "aic_smac: (the|starting|no answer|aic8800|[0-9]+ times)|fw: fault |timed-out|wlan0: (auth|assoc|deauth|Connection|disassoc)|Oops|WARNING|Unable" | cut -c1-150'
    rm -f "$log"
    [ "$i" = "$n" ] || sleep "$gap"
done
"$x" sh 'echo "oopses and warnings $(dmesg | grep -c -E "Oops|Unable to handle|WARNING:"), $(iw dev wlan0 link | head -1)"'
exit $lost
