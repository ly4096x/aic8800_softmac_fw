#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""What tools/prof.c's lines say, as shares of all CPUs' time.

    prof.py FILE [--in FUNCTION] [--top N] [--under]

Threads; functions by their own time; functions with what they call. --in: only stacks
with this function or thread in them, and (--under) what it calls directly. Two files:
the second's shares beside the first's, sorted by the difference.
"""
import argparse
import collections
import re


def read(name, within):
    total, stacks = 0, []
    for line in open(name):
        m = re.match(r"(.*) (\d+)$", line.rstrip("\n"))
        if not m:
            continue
        frames, n = m[1].split(";"), int(m[2])
        total += n
        # clones the compiler made are the function
        frames = [re.sub(r"\.(isra|constprop|part|cold)[.\d]*", "", f) for f in frames]
        if within and within not in frames:
            continue
        stacks.append((frames, n))
    return total, stacks


def shares(total, stacks, within):
    threads, own, whole, under = (collections.Counter() for _ in range(4))
    for frames, n in stacks:
        share = 100 * n / total
        threads[re.sub(r"[/:].*", "", frames[1])] += share
        if frames[1] == "[idle]":
            continue
        own[frames[-1]] += share
        for f in set(frames[2:]):
            whole[f] += share
        if within in frames:
            i = len(frames) - 1 - frames[::-1].index(within)
            under[frames[i + 1] if i + 1 < len(frames) else "(itself)"] += share
    return threads, own, whole, under


def show(title, tables, top):
    print(f"-- {title}")
    keys = set().union(*tables)
    if len(tables) == 1:
        for k in sorted(keys, key=lambda k: -tables[0][k])[:top]:
            print(f"{tables[0][k]:6.2f} %  {k}")
        return
    a, b = tables
    for k in sorted(keys, key=lambda k: -abs(a[k] - b[k]))[:top]:
        print(f"{a[k]:6.2f} {b[k]:6.2f}  {a[k] - b[k]:+6.2f}  {k}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--in", dest="within", default="")
    ap.add_argument("--top", type=int, default=25)
    ap.add_argument("--under", action="store_true")
    args = ap.parse_args()
    all_ = [shares(*read(f, args.within), args.within) for f in args.files[:2]]
    names = ["threads", "own time", "with what it calls"]
    if args.under:
        show(f"called by {args.within}", [t[3] for t in all_], args.top)
        return
    for i, name in enumerate(names):
        show(name, [t[i] for t in all_], args.top)


if __name__ == "__main__":
    main()
