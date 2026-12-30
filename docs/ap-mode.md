# Access point mode

hostapd runs an access point on the chip: WPA3-SAE with GCMP-256 on the host, WPA2 and WPA3
with CCMP-128 in the chip, clients that sleep. **Off** unless the module is loaded with
`smac_ap=1`.

- **An access point or a station, not both at once.** Both would have to share a channel.
- **2.4 GHz, and the 5 GHz channels without radar detection**, as the country allows them. The
  firmware detects no radar, so the driver does not offer the others.
- 20, 40 and 80 MHz, HE, one stream. **Up to 8 clients**: there are eight rate controls. Two at
  once were tried.
- No uplink OFDMA, no MU, no target wake time.

```sh
tools/exp-smac.sh load smac_ap=1       # then hostapd on wlan0: driver=nl80211, ieee80211n/ac/ax=1,
                                       # wpa_key_mgmt=SAE, rsn_pairwise=GCMP-256, group_mgmt_cipher=BIP-GMAC-256, ieee80211w=2
tools/exp-smac.sh ap                   # its beacons and what is held for whom
```

wpa_supplicant's own access point (`mode=2`) works, too, but cannot choose BIP-GMAC-256.

## Who does what

| | mac80211, hostapd | driver | firmware |
|---|---|---|---|
| association, SAE, keys, probe responses | hostapd | sends the frames, as for a station | |
| the beacon | its head and tail | passes them on when they change | puts it together each time, with the TIM, and sends it |
| who sleeps | sees the PM bit, and keeps what comes later | | sees it, too, and holds what was on its way |
| the TIM | which station has frames waiting | passes it on | the bitmap, and its own bits |
| group frames while somebody sleeps | marks them | passes the mark on | holds them for the next DTIM beacon |
| rates, Block Ack | | | for each client |

## How it is done

- **The beacon** (`ap.rs`; the TIM and the DTIM count in `beacon.rs`, tested by
  `fw/test-beacon.sh`). The MAC's interrupt comes 3 ms before the beacon is due. The firmware
  puts it together and hands it to the beacon queue, which the hardware holds back until its
  time. The time stamp is the hardware's.
- **Who sleeps**: the firmware sees the PM bit of every frame of a client's. From then on the
  frames on their way to it are held in the firmware, and announced; when it wakes they go
  first. So nothing goes back over the bus.
- What is held is limited: 80 frames in all, a client no more than its share, 2 s at the
  longest; 24 group frames. Some blocks stay with who is awake.
- **Keys**: a client's CCMP key goes into its own entry of the key RAM. Group frames are
  encrypted on the host. Generations of keys (`driver.md`) are each client's own, and in frames
  to send 15 bits wide: an access point's key does not wait until the driver's queue is empty,
  for others' frames are in it.
- **The clients take turns in the driver** (`smac_tx_turns()`), 32 frames each. mac80211's own
  handler goes on through all stations after the queue has stopped, so each round begins with
  the same one: of two clients one had 132 Mbit/s and the other 8, with pings of 7 s.
- **A client that answers nothing** for 300 ms and 32 frames gets a frame every 100 ms, the rest
  is given up, until it is heard again or hostapd has missed it.
- **A chip started anew**: mac80211 puts the access point back by itself.

## What only an access point shows

- A frame given up before it was sent left a hole in the Block Ack window, which waited for
  that number for ever. What lies in front of the next new frame and was never handed on is
  passed over now.
- The scheduler looked at the head of the interface's list only: one client whose window was
  shut kept back the frames of all others.

So test with two clients at once, both ways, with one asleep, and with one that is gone. Not
every client is fit for that: one adapter with its power save on answered no ping, with another
access point neither. Another failed its first WPA3 handshake now and then, and connected by
itself ten seconds later; its frames were never heard here, and it did the same elsewhere.

## Measured

Two clients of two vendors, 80 MHz, TCP.

| | |
|---|---|
| beacons, seen by another radio | every one, 102.4 ms apart, beginning 3 µs after their time |
| GCMP-256, one client | 154 Mbit/s to the board, 132 from it |
| CCMP, one client | 151 to the board, 138 from it |
| both at once, CCMP | 154 to the board together; 64.5 and 64.5 from it |
| pings of the one beside a full stream to the other | median 17 ms, 31 at most |
| 100 broadcasts, one client asleep | 100 heard by each, all sent behind a DTIM beacon |
| 25 pings to a sleeping client | 25 answered, 54 ms on the average, 113 at most |
| a new pairwise key every 8 s, a new group key every 11 s | 143 to the board, 123 from it; no ping lost |
| the firmware stopped under it | nothing for 4.6 s, then as before; one client of two associated anew |
| one client goes without saying so, a stream to it under way | the other: no ping lost, 104 Mbit/s |

**Not tried**: more than two clients; a client without HE; WPA3-Enterprise as an access point;
hours of use.
