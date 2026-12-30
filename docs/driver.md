# The driver

`driver/smac/aic_smac.c` is a mac80211 driver on top of the vendor's: it keeps the
vendor's bus layer (`aicwf_sdio.c`), its command layer and its start-up, and registers
with mac80211 where the vendor's registers with cfg80211. `driver/patches/` has the hooks
that takes and the changes to the bus layer. The chip is loaded by the vendor's
`aic8800_bsp`.

```
 wpa_supplicant / hostapd
        |  nl80211
 cfg80211 + mac80211        MLME, SAE, 802.1X, GCMP-256, BIP-GMAC-256, reordering
        |  ieee80211_ops
 aic_smac.c                 this driver
        |
 the vendor's bus layer     SDIO: messages, frames, confirmations
        |
 the firmware (fw/)         queues, aggregation, retries, rates, beacons, CCMP
        |
 MAC hardware, PHY, RF
```

| mac80211 | here |
|---|---|
| `add_interface`, `remove_interface` | one interface, a station or (`smac_ap=1`) an access point; its channel context with it |
| `config`, channel contexts | the context's channel anew |
| `configure_filter` | the receive filter |
| `bss_info_changed` | BSSID, AID, beacon interval, basic rates, slot time, the power limit; an access point's beacon |
| `conf_tx` | the EDCA parameters |
| `sta_state` | the station with its rates and capabilities; from then on the hardware answers its A-MPDUs |
| `set_key` | CCMP-128 for the chip; everything else `-EOPNOTSUPP`, and mac80211 does it |
| `ampdu_action` | receive: the chip answers, mac80211 reorders; send: the firmware's window |
| `wake_tx_queue` | the clients of an access point by turns (`ap-mode.md`) |

## Keys

CCMP-128 is the chip's; GCMP, the 256-bit ciphers, BIP and all management frames are
mac80211's, in software. On a processor without instructions for AES that matters: on the
test board CCMP in software took more than twice the time and a fifth of the downlink. `smac_hwcrypto=0` at
load time has all of it in software.

mac80211 makes the CCMP header with the packet number and checks the numbers of what
arrives; the chip encrypts, decrypts, and makes and takes off the MIC. The driver marks a
frame the chip is to encrypt, and the firmware discards one that it would not: no key, or
a key of another generation.

**A key that goes.** mac80211 replaces a pairwise key under traffic. Three things must not
happen: a frame of the old key leaves in the clear; it leaves under the new key with the
old one's high packet number, and the peer takes everything after it for a replay; a frame
received under the old key reaches mac80211 after the new one is in, and does the same to
our count. So the firmware clears a key only when it holds none of the host's frames, says
that it is gone only when the receive ring has been worked off since, and both directions
carry the generation of the key: a frame of another generation is dropped. If frames are in
the way for half a second they are given up, and if that does not help the chip is started
anew. `CAN_REPLACE_PTK0` is set for this.

**A new pairwise key ends the uplink's Block Ack session, and nobody says so.** An access
point that runs mac80211 with its keys in hardware tears its sessions down when it replaces
a PTK, but marks the old key as unusable first, and with management frame protection its own
DELBA is then dropped on the way out. Our side goes on aggregating towards a peer that no
longer puts the frames into order: a third to three quarters of the TCP segments arrive out
of order, and only the receiver's count of them shows it (`tools/tput.py`). So the driver
looks for the first frame under a new key, and a second later ends its sessions and asks for
them again. Not at once: the access point may give the new session the old one's number, and
clear that number's state some 200 ms after the old one ended.

Before a session is asked for the TID's queue is emptied: the ADDBA request takes the same
queue, and mac80211 gives up after a second.

## Back pressure

The vendor's bus layer takes 8192 frames a priority and tells nobody: up to 60 ms of them
were seen waiting there, with every ping and management frame behind them. So the access
category's queue in mac80211 stops at 64 frames in the bus layer (`smac_tx_high`) and is
woken at 32 (`smac_tx_low`), from a workqueue: mac80211 encrypts the next frames where it is
woken, and the bus thread must not wait for that.

| 40 s of uplink with GCMP-256, a ping beside it | uplink, Mbit/s | ping, 95th percentile |
|---|---|---|
| no limit | 105 | 230 ms |
| 128, down to 64, from a workqueue | 116 | 140 ms |
| 128, down to 64, woken in the bus thread | 97 | 236 ms |
| **64, down to 32, from a workqueue** | 115 | 76 ms |

## Received frames

The bus layer reads up to 32 KB at a time, some twenty frames. A NAPI poll hands them on
(`smac_poll()`), and the network stack makes one packet of the segments that belong together.
The reader waits when 256 frames are queued. A frame may now wait while its key goes: the
driver counts the keys that went and drops a frame with an older count, and whoever takes a
key away waits for the poll. Nothing is queued behind a stop.

## Turns on the bus

The bus layer's TX thread is a real-time one. Where the SD host controller has no interrupt
thread of its own, received packets are read by a work item at normal priority, on the CPU
that took the interrupt: beside a full uplink it hardly had a turn when the TX thread was on
the same CPU. `patches/0006`:

1. After each write the TX thread looks for received packets itself.
2. Whoever reads goes on until there is nothing left, eight reads at most, and stops while
   the RX thread is that far behind: what waits then waits in the chip, where it stops the
   sender.
3. The TX thread sleeps where it waited for room in a loop.

A small packet beside a full uplink then took 15 ms where it had been up to 100, and the
downlink with CCMP went from 113 to 140 Mbit/s.

**The other way round** (`patches/0008`): beside full traffic to the board the TX thread
waited 40 ms at a time for the bus, only to ask whether the chip has room. The claim goes to
whoever asks first when the bus is given back, and that was the reader, again and again.

1. The TX thread says that it waits, and the reader gives the bus back between two reads until
   it has had it, for a millisecond at most. Whoever takes the interrupt away waits until the
   reader has the bus again, or it would come back to memory that is freed.
2. While something waits to be sent a reader goes on for two reads, not eight.

| a stream of 60 packets a second beside full traffic to the board | before | with both |
|---|---|---|
| waits of 10 ms and more for the bus | 16.8 s of 20 | 0.02 s |
| a packet's delay, median | 26.1 ± 0.7 ms | 22.5 ± 0.8 ms |
| 95th percentile | 47.2 ± 1.6 ms | 40.0 ± 1.5 ms |
| later than 100 ms; the latest | 17; 173 ms | 0; 92 ms |
| to the board | 138.5 ± 2.7 Mbit/s | 143.7 ± 0.8 Mbit/s |

## What a frame costs the processor

- **mac80211's fast path** (`SUPPORT_FAST_XMIT`): the header is made once per station. A
  frame made for the chip's key that finds none there any more is dropped.
- **Packets in pieces, and checksums**: the kernel does not copy each segment into a buffer of
  its own, and the checksum is made in the copy for the chip. mac80211 hands TCP's big packets
  to a driver whole unless the interface's own features (`vif->netdev_features`) have no GSO.
- **One copy instead of two** (`patches/0007`): the bus layer gets mac80211's own packet. It
  leaves its socket first (`skb_orphan()`), or TCP's limit on what is queued below it holds
  the uplink.
- An access point's packets come in one piece: with pieces and two clients mac80211 dropped
  some that had waited too long, or one client had twice what the other had.

Together a full uplink took a fifth less of the test board's processor, as much as with the
vendor's driver at the same rate. `tools/prof.c` says where the kernel's time goes on a board without
`perf`; compare shares only together with the processor's clock.

## A firmware that stops

The driver reads the first word of the info block every second (`smac_health_ms`). When there
is no answer, or the word says that the firmware has had a fault, it starts the chip anew:

1. the bus layer is taken down, the chip's power cut, the firmware loaded, as at the start:
   1.7 s;
2. with an association mac80211 puts everything back (`ieee80211_restart_hw()`). Keys and
   packet numbers are the host's, so the association survives if mac80211 has not given it up
   in the meantime. Without one the driver does it by itself.

Two because mac80211's restart aborts a scan that is under way, and wpa_supplicant (2.12)
takes an aborted scan of its own for no reason to do anything, not even to scan again.

A firmware that stops again and again is given pauses, up to 30 s. With Bluetooth in use on
the chip the restart says that it cannot, and fails [not tried]. To stop it on purpose:
`tools/exp-recover.sh`.

The vendor's command layer returned 0 for commands nobody had answered; `patches/0003` mends
that.

## Module parameters

For `aic8800_smac`; also under `/sys/module/aic8800_smac/parameters/`. The module is loaded by name,
not by the device's id, so it can be installed beside the vendor's `aic8800_fdrv`. Only one of the
two can be loaded at a time.

| Parameter | Default | |
|---|---|---|
| `smac_datapath` | 1 | data frames on the firmware's data path: its rate control; needed for `smac_tx_ampdu`. 0: everything on the management path |
| `smac_tx_ampdu` | 1 | start Block Ack sessions for transmitted data |
| `smac_rx_ampdu` | 1 | accept the peer's Block Ack sessions |
| `smac_tx_high` | 64 | stop an access category's queue in mac80211 at this many frames in the bus layer; 0: never |
| `smac_tx_low` | 32 | and wake it when this many are left |
| `smac_txrate` | 0 | without `smac_datapath`: fixed rate word for data frames (`0x2807` = HE MCS 7); 0: basic rates |
| `smac_hwcrypto` | 1 | at load time: CCMP-128 in the chip; 0: in software like every other cipher |
| `smac_ap` | 0 | at load time: 1 offers an access point interface, too (`iw phy`: AP), for hostapd or wpa_supplicant's `mode=2` (`ap-mode.md`) |
| `smac_health_ms` | 1000 | how often to look whether the firmware still runs; 0: never |
| `custregd` | 0 | the vendor's parameter: 0 leaves channels and powers to the kernel's rules and the access point's country, 1 is the vendor's "everything is allowed", self-managed (its own default) |
| `smac_debug` | 0 | log firmware messages and TX confirmations |
| `smac_fwlog` | (write-only) | write anything: what our firmware has logged since the last time goes to the kernel log as `aic_smac: fw: ...` (`tools/exp-smac.sh fwlog` does it and shows the lines) |
| `smac_rx_trace` | 0 | log this many received data frames |
| `smac_peek` | (write-only) | `<hex address> [words]`: words of the chip's memory, read through the firmware, to the kernel log (`tools/exp-smac.sh peek`) |
| `smac_fix_rate` | (write-only) | `<station> <hex rate>`: every data frame to the station at one rate (the low 14 bits of a rate word, `fw/abi.h`); `<station>` alone: the firmware's rate control chooses again (`tools/exp-smac.sh fixrate`) |
| `smac_poke` | (write-only) | `<hex address> <hex value>`: one word of the chip's memory or a register, written by our firmware; for experiments, gone when the chip is loaded again (`tools/exp-smac.sh poke`) |
| `smac_max_frame` | 0 | at load time: the longest 802.11 frame handed to the firmware; the interface's MTU follows. 0: what the firmware takes, 1558 (MTU 1500), or 1512 (MTU 1454) for a firmware before interface version 8, which left the chip's SDIO controller as the boot ROM sets it up: it drops the packet of a longer frame. Another value is for experiments |
