# The firmware

A lower MAC for a SoftMAC driver, with the PHY and the RF, in Rust (`fw/`). It runs
on the chip's Cortex-M4F in place of the vendor's firmware and is loaded the same way.

## Who does what

| | Host (mac80211 and `driver/smac`) | Firmware |
|---|---|---|
| MLME, scanning, roaming, WPA | yes | no |
| Encryption | GCMP, the 256-bit ciphers, BIP, all management frames | CCMP-128, in the MAC hardware |
| Reordering, defragmentation, duplicates | yes | no: every frame goes up as received |
| Block Ack sessions | negotiates them | keeps their windows, aggregates, sends again |
| ACKs and BlockAcks for what is received | no | the hardware |
| Rate control | a fixed rate for tests | yes: mac80211's has no HE rates (`rate-control.md`) |
| Power save | whether | when, and how (`power-save.md`) |
| Beacons of an access point | their content | sends them, keeps TIM and DTIM (`ap-mode.md`) |
| Channel, power limits | which | how |

Host and firmware talk in messages over the vendor's SDIO framing: the vendor's own
for the lower MAC, and ours (`fw/src/proto.rs`; for C `fw/abi.h`). The driver knows the
firmware by an info block it reads from the chip (`info.rs`), and refuses another one.
`AICFW_ABI` is the interface's version.

## The image

One file, loaded at 0x120000 by the vendor's `aic8800_bsp`, under the name it asks for.

| Address | What |
|---|---|
| 0x120000 | the head (`head.rs`): stack, entry, version, where the configuration is and where the loader may leave its changes to it |
| behind it | code and constants |
| up to 0x16ea74 | free: 0xde, an undefined instruction, so that a stray jump faults at once |
| 0x16ea74 | initialised data (`data.rs`): the chip's tables and the configuration |
| 0x173fe0 | the info block, not in the file |

- **The chip's tables are not in this repository** (`build.rs`, `tables.rs`): gains,
  offsets, power levels, the program of the gain control. They describe the hardware,
  and there is no source for them but the vendor's firmware file, which the build reads.
  The code is all our own.
- **An address inside the image is never written as a number**: `place!(...)` or a symbol;
  `fw/mkimage.py` refuses the source otherwise.
- Variables in RAM are at fixed places (`vendor.rs`), where the vendor's firmware has
  them. That let each function be compared with the one it replaced, on the same state.
- Zero-initialised data and the log have 14.4 KB of their own at 0x17e678; there is no
  allocator but a small heap for the kernel's messages (`heap.rs`).

## The parts

| Part | Modules |
|---|---|
| start, clocks, supplies, RF, calibration | `start.rs`, `pmu.rs`, `efuse.rs`, `rfstart.rs`, `rfcal.rs`, `rfcaltx.rs`, `phy.rs` |
| events, messages, timers, the main loop, vectors | `kernel.rs`, `heap.rs`, `list.rs`, `timer.rs`, `mainloop.rs`, `vectors.rs` |
| interfaces, stations, channel, the MAC hardware | `mm.rs`, `vif.rs`, `stamgmt.rs`, `chan.rs`, `machw.rs` |
| sending | `tx.rs`, `txsched.rs`, `txctl.rs`, `txagg.rs`, `txirq.rs`, `txcfm.rs`, `txbw.rs`, `txframe.rs`, `txreset.rs`, `hetb.rs`, `airtime.rs` |
| receiving | `rxring.rs`, `rxframe.rs`, `rx.rs` |
| the host's side | `sdio.rs`, `hostmsg.rs`, `fromhost.rs`, `tohost.rs`, `pktmem.rs`, `pool.rs`, `proto.rs` |
| stations, Block Ack windows, rates | `sta.rs`, `ba.rs`, `rate.rs`, `rc.rs` |
| power save, access point | `ps.rs`, `power.rs`; `ap.rs`, `beacon.rs` |
| the log | `log.rs` |

Logic that does not touch the hardware (`rc.rs`, `ps.rs`, `beacon.rs`, `pool.rs`,
`heap.rs`) is in modules without an address in them, and is tested on the host
(`fw/test-*.sh`).

## What it holds to

- **The host's frames keep their sequence numbers.** Everything numbered goes one way,
  EAPOL too: it shares the numbers of its TID with data.
- **The firmware negotiates no Block Ack by itself.** The host's `BA_TX_ADD` opens a
  window; a frame that was given up before it was sent does not leave a hole in it.
- **A peer is in the hardware's key RAM as long as it is a station**: without that the
  hardware answers its A-MPDUs with nothing.
- **A frame marked as protected is not sent when it would not be encrypted**: no key, or
  one of another generation (`driver.md`, "Keys").
- **A wait for the hardware has an end**, and a line in the log when it comes to it.
- **After a fault the firmware still answers messages**, for its log and its memory, and
  does nothing else. The driver starts the chip anew.
- **Everything is counted.** Each module has its numbers, and `tools/exp-smac.sh` a
  command that shows them. Look there before guessing.

## A reset of the MAC

The receiver's FIFO runs over now and then under full traffic, some six times in ten
minutes, and only a reset of the whole MAC helps. The frames that are with the MAC then
must not count as sent: under a Block Ack agreement the peer keeps back everything behind
a number it has not got, for a quarter of a second. So such a frame goes back to the head
of its queue and out again with its number (`txreset::awaited`, `flush_host`). One that
had arrived arrives twice, and its number says so to the peer. Management frames, frames
without an agreement and those whose time is up are not kept.

| a reset forced every 2 s | frames given up | frames sent again |
|---|---|---|
| packets of a paced stream later than 100 ms | 1774 | 4 |
| the longest wait | 719 ms | 115 ms |
| TCP segments sent again | 596 | 2 |

`tools/exp-smac.sh reset` asks for one under traffic; `txreset` and `machw` count.

## HE Trigger frames

`hetb.rs` answers them as a station has to: with padding, or a QoS Null that says
"nothing queued" or how much power is left. It sends no data in an answer. **It has never
answered one on the air**: no access point that schedules uplink OFDMA was at hand.
To test it, with one that does and two or more HE stations: associate on 5 GHz, run an
uplink, read `tools/exp-smac.sh hetb`. "Done" and "cancelled" together must equal the
answers given; "answered … us after it was read" says how much of the 16 µs is used.
