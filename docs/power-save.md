# Power save

**Off** until `iw dev wlan0 set power_save on`. Then the chip's MAC, modem and receiver sleep
between the access point's beacons while there is no traffic.

**What it costs**: the first packet after a pause comes some 50 ms late on the average, 100 to
140 at worst. A transfer under way is not touched: the station stays awake for 100 ms after the
last frame. **What it saves**: 3 degrees at the chip's own thermometer after a minute; its
current was not measured. Most of that is the receiver being off.

## Who does what

mac80211 has three models; ours is `SUPPORTS_PS` with `SUPPORTS_DYNAMIC_PS`: mac80211 says
whether the station may sleep, the firmware sees the traffic and decides when it does. (With
`SUPPORTS_PS` alone mac80211 gives up its fast path for sending, power save on or off.) The
driver passes mac80211's word on, and "no" while scanning, of which mac80211 takes no care in
this model.

## The firmware's part

The logic is in `ps.rs`, tested by `fw/test-ps.sh`; the doze and the frames are in `power.rs`.
States: **off**; **awake**; **asking** (the Null with the PM bit is on its way); **asleep** (the
access point keeps our frames, the MAC may doze between beacons).

- **One place to doze in**: the main loop's wait for an interrupt, with interrupts masked. The
  first thing behind the wait is the MAC's wake-up. That matters because a read of one of the
  MAC's registers while it dozes never returns, and the processor hangs.
- Asleep only once the Null was acknowledged. If it is not, three times: awake, and not tried
  before ten beacons were heard.
- **When beacons are due comes from the beacons themselves**: the earliest ones say it, for a
  beacon is often late and never early. The MAC listens again 1.5 ms before that.
- Our bit in the TIM: a Null without the PM bit, and awake until nothing more comes. The group's
  bit in a DTIM: awake until a frame without "more data".
- No beacon within 10 ms of its time: awake until one is heard. Three times in a row: awake, and
  not tried before ten were heard.
- A frame from the host: awake, and the frame goes; it tells the access point itself.
- Another channel, or a reset of the MAC: awake until a beacon is heard.

The SDIO controller and the processor do not sleep.

## Measured

| | |
|---|---|
| a minute with nothing to do | 96 % of it dozing on 5 GHz, 95 % on 2.4; no beacon missed |
| going to sleep, waking | 0.44 and 0.23 ms at most, of 7614 dozes |
| a ping after a pause (150) | none lost; median 88 ms, 95th percentile 136, longest 145 |
| ten pings a second | none lost, median 2 ms: it does not sleep |
| 100 broadcasts while asleep | 100 received |
| throughput, on and off | down 145 and 144, up 136 and 130 Mbit/s |

With it on: reassociations, roaming, rekeys under load and while asleep, scans, resets of the
MAC, a firmware that stopped, an access point that changed its channel or went away for a while.

- **The first version never dozed**, and nothing else showed it: Nulls, TIM, multicast and pings
  were all as they should be. It asked the processor whether an interrupt was pending, and that
  counts those nobody has enabled. Only the count of dozes said so (`tools/exp-smac.sh ps`).
- Part of a ping's delay is the access point's: one was seen to announce a frame only when it
  came 38 ms before the beacon or earlier.
- A ping is lost when the MAC is reset, with power save off as well.
