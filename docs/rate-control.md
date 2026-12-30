# Rate control

mac80211's rate control knows no HE rates, so the firmware has its own: `rc.rs`, the logic,
without an address of the chip in it and tested on the host (`fw/test-rc.sh`), and `rate.rs`
around it. It is not a port of the vendor's.

## What the hardware wants

Every frame goes out with a table of four steps: a rate, a power, and how many tries. The
hardware goes through them until one gets through. A frame may be a trial: its first step is a
rate to be tried. **Under a Block Ack agreement a trial is a whole A-MPDU**: an A-MPDU goes at
its first frame's table, and frames join it as long as they fit. So ours ends a trial after
eight frames. (The first version made every tenth frame a trial "by itself": 16 Mbit/s.)

## The choice

- **Candidates** are made once from what both ends can do: every MCS and number of streams at
  the widest channel in use, the lowest MCS at 20 MHz, the legacy rates below them. From MCS 5 on
  each is there twice, the second time 4 dB quieter (below).
- Each has a **smoothed probability**: three quarters old, one quarter new, by periods of 100 ms.
  A rate that has stopped working (three transmissions and nothing through) is not smoothed, and
  the choice is made anew at once.
- **The estimate is rate × probability²**, for a lost frame costs more than its air time: the
  Block Ack window waits for it. Pinned in turn, MCS 8 with 98 % of the frames through carried 128
  Mbit/s, MCS 9 with 90 % 119.
- **The chain** is the best estimate, the second best, the most reliable of those slower, and the
  slowest.
- **Trials**, eight frames each, at most one in fifty frames, only when a candidate is due: a
  faster one every two periods, later when it did not get through; the next slower one every ten;
  the other power of the best one once a second.
- Feedback of an A-MPDU is taken from its descriptor, not from its first frame, which may be gone
  by then.
- The host can pin a rate: `tools/exp-smac.sh fixrate`. That is what the rate control can reach at
  most. `tools/exp-smac.sh rc` shows the candidates and what is known of each.

In a simulated channel it carries 93 to 97 % of what the best single rate would.

## Power as part of the choice

The tables' powers are too high for the upper rates on some channels: the amplifier distorts [I],
and a rate with more bits a symbol needs the cleaner signal. The share of frames that arrive at a
pinned rate on such a channel, and the uplink:

| Lower by | MCS 5 | 6 | 7 | 8 | 9 | uplink |
|---|---|---|---|---|---|---|
| 0 dB | 33 % | 65 | 20 | 0 | 0 | 112 Mbit/s |
| 2 | 92 | 98 | 85 | 62 | 0 | 133 |
| 4 | 99 | 100 | 100 | 98 | 62 | 134 |
| 6 | 100 | 100 | 100 | 100 | 67 | 129 |
| 8 | 100 | 100 | 100 | 100 | 12 | |

How loud is too loud depends on the channel, the module and the temperature, and far away the
louder signal is the better one. So the rate control finds out. On such a channel the uplink went
from some 107 to 124 Mbit/s; on the others it stayed what it was.

The host's power limit (the country's rules, the access point's constraint, `iw set txpower`) goes
over all of this.

## Not tried

A peer that is not HE, more than one stream, frames outside a Block Ack agreement in any number.
