# SPDX-License-Identifier: MIT
# The runs of `tools/board-regress.sh alt` or `ab` (their output, a line a
# run: label, time of its start, the directions with their Mbit/s): for each
# image and direction the number of runs, mean and standard deviation, and
# each way the difference of the means (ours less theirs) with its standard
# error.
#
#   awk -v theirs=old -v ours=new -f tools/altstat.awk session.txt
#
# With the times at which something else had the board's CPUs, as "from-to"
# in seconds after the board's boot, and the boot's time of day, every 40 s
# run that overlaps one is marked and the statistics are given a second
# time without the marked runs:
#
#   awk -v theirs=old -v ours=new -v boot=10:00:00 \
#       -v busy="1450-1475 2130-2290" -f tools/altstat.awk session.txt
function secs(t,   a) { split(t, a, ":"); return a[1] * 3600 + a[2] * 60 + a[3] }
function busy_at(from, to,   i, w) {
    for (i = 1; i <= nw; i++) {
        split(win[i], w, "-")
        if (from < b0 + w[2] && to > b0 + w[1]) return 1
    }
    return 0
}
function add(set, l, d, v) {
    n[set, l, d]++; s[set, l, d] += v; q[set, l, d] += v * v
}
BEGIN { nw = split(busy, win, " "); if (nw) b0 = secs(boot) }
$1 == theirs || $1 == ours {
    t = secs($2)
    k = 0
    for (i = 3; i <= NF; i++) {
        if ($i == "down" || $i == "up") {
            d = $i
            for (j = i + 1; j <= NF; j++)
                if ($j == "Mbit/s") { v = $(j - 1) + 0; break }
            # the first direction runs in the first 40 s, the second after it
            from = t + 40 * k; to = from + 41; k++
            marked = nw ? busy_at(from, to) : 0
            add("all", $1, d, v)
            if (!marked) add("clean", $1, d, v)
            printf "%-6s %s %-4s %7.2f%s\n", $1, $2, d, v, marked ? "  (something else had the CPUs)" : ""
        }
    }
}
function report(set,   k, d, m, l, c, mean, var, se) {
    for (k = 1; k <= 2; k++) {
        d = (k == 1) ? "down" : "up"
        if (!n[set, theirs, d] || !n[set, ours, d]) continue
        for (m = 1; m <= 2; m++) {
            l = (m == 1) ? theirs : ours
            c = n[set, l, d]; mean[l] = s[set, l, d] / c
            var[l] = (c > 1) ? (q[set, l, d] - c * mean[l] * mean[l]) / (c - 1) : 0
            printf "  %-6s %-4s n=%-2d mean %6.2f sd %.2f\n", l, d, c, mean[l], sqrt(var[l] > 0 ? var[l] : 0)
        }
        se = sqrt(var[theirs] / n[set, theirs, d] + var[ours] / n[set, ours, d])
        printf "         %-4s %s less %s: %+.2f Mbit/s, standard error %.2f", d, ours, theirs, mean[ours] - mean[theirs], se
        if (se > 0) printf " (%.1f of them)", (mean[ours] - mean[theirs]) / se
        printf "\n"
    }
}
END {
    print "all runs:"; report("all")
    if (nw) { print "without the marked runs:"; report("clean") }
}
