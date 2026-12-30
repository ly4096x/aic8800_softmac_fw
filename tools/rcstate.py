#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""A station's rate control in our firmware, read out of the chip's memory.

    tools/exp-smac.sh rc [slot]          (which runs:)
    tools/exp-smac.sh peek <address of the slot> <its words> | tools/rcstate.py

Standard input: the lines of `peek`, "<address>: <up to four words>". The
slot is `Slot` of fw/src/rate.rs with the `Rc` of fw/src/rc.rs in it (both
`repr(C)`), 468 bytes: ten of the slot (in use, station, trial rate, time
of the last update, frames until the trial's A-MPDU is ended); 32
candidates of 14 bytes (rate word, nominal rate in 100 kbit/s, tries and
successes of the period under way, probability as a 16-bit fraction,
known, periods since the last try, transmissions of the period and how
many got anything through); their count, the chain's four, the trial's,
three counters.
"""
import struct
import sys

CANDIDATES = 32
HEAD = 10
CANDIDATE = 14
FORMATS = {0: "legacy", 1: "legacy", 2: "HT", 3: "HT-GF", 4: "VHT", 5: "HE"}
LEGACY = ["1", "2", "5.5", "11", "6", "9", "12", "18", "24", "36", "48", "54"]
HE_GI = ["0.8", "1.6", "3.2"]


def rate_name(w):
    """A rate word's low 14 bits in words (fw/abi.h)."""
    fmt = (w >> 11) & 7
    if fmt < 2:
        idx = w & 0x7f
        name = LEGACY[idx] if idx < len(LEGACY) else f"index {idx}"
        return f"{name} Mbit/s" + (" long preamble" if w & 0x400 and idx < 4 else "")
    quiet = ", quieter" if w & 0x4000 else ""
    width = 20 << ((w >> 7) & 3)
    if fmt in (2, 3):
        mcs, streams, gi = w & 7, ((w >> 3) & 3) + 1, "short GI" if w & 0x200 else "long GI"
    else:
        mcs, streams = w & 0xf, ((w >> 4) & 7) + 1
        gi = (HE_GI[(w >> 9) & 3] + " us") if fmt >= 5 and (w >> 9) & 3 < 3 else ("short GI" if w & 0x200 else "long GI")
    return f"{FORMATS.get(fmt, f'format {fmt}')} MCS {mcs}, {streams} stream{'s' if streams > 1 else ''}, {width} MHz, {gi}{quiet}"


def main():
    words = []
    for line in sys.stdin:
        head, sep, rest = line.partition(":")
        if not sep:
            continue
        try:
            int(head.strip(), 16)
            words += [int(x, 16) for x in rest.split()]
        except ValueError:
            continue
    data = b"".join(struct.pack("<I", w) for w in words)
    tail = HEAD + CANDIDATE * CANDIDATES
    need = tail + 9
    if len(data) < need:
        sys.exit(f"{len(data)} bytes read, a slot has {need}: is the driver loaded with our firmware?")
    used, sta, trial, updated, close = struct.unpack_from("<BBHIB", data, 0)
    count, c0, c1, c2, c3, trial_idx, since, trials, fixed = struct.unpack_from("<9B", data, tail)
    if not used:
        print("the slot is not in use")
        return
    chain = [c0, c1, c2, c3]
    print(f"station {sta}: {count} candidates; last update at {updated} us; "
          f"{'fixed at candidate %d' % fixed if fixed != count else 'not fixed'}; "
          f"last trial at 0x{trial:04x} ({rate_name(trial)}), {since} frames since the last time one could begin")
    print("  #  word    Mbit/s  tries   ok  sends  thru   prob  idle  chain  rate")
    for i in range(min(count, CANDIDATES)):
        word, rate, tries, ok, prob, known, idle, sends, through = struct.unpack_from("<HHHHHBBBB", data, HEAD + CANDIDATE * i)
        steps = ",".join(str(n + 1) for n, c in enumerate(chain) if c == i)
        p = f"{100 * prob / 65536:5.1f}" if known else "    -"
        print(f" {i:2d}  0x{word:04x}  {rate / 10:6.1f}  {tries:5d} {ok:4d}  {sends:5d} {through:5d}  {p}  {idle:4d}  {steps:5s}  {rate_name(word)}")
    # the slot's counters (`seen` in fw/src/rate.rs), after the Rc: 16 bits each, they wrap
    seen = (tail + 9 + 1) & ~1
    if len(data) >= seen + 28:
        (trials, trials_ampdu, ampdus, ampdus_lost, ampdus_trial, ampdus_trial_lost, frames, frames_failed,
         frames_trial, not_counted, not_sent, no_candidate, retried_trial, no_first) = struct.unpack_from("<14H", data, seen)
        print(f"  {retried_trial} frames sent again by the lower MAC while still marked as trial frames; "
              f"{no_first} A-MPDUs fed back without their first frame")
        print(f"since the station's set-up (counters of 16 bits): {trials} trials begun, {trials_ampdu} as the first frame of an A-MPDU")
        print(f"  fed back: {ampdus} A-MPDUs ({ampdus_lost} with nothing acknowledged), {ampdus_trial} of them trials ({ampdus_trial_lost} with nothing acknowledged)")
        print(f"  fed back: {frames} frames sent by themselves ({frames_failed} given up), {frames_trial} of them trials")
        print(f"  not counted: {not_counted} of other paths, {not_sent} neither acknowledged nor given up, {no_candidate} A-MPDUs at a rate that is no candidate")


if __name__ == "__main__":
    main()
