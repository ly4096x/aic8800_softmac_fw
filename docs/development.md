# Development

The tools under `tools/` load a build on a board, test it, and look into the running firmware. You
do not need them to use the driver.

## What is where

| Path | What |
|---|---|
| `fw/` | the firmware, in Rust: `firmware.md` has its parts. `abi.h` is its interface to the driver, `test-*.sh` run its logic on the host |
| `driver/` | the driver: `smac/aic_smac.c`, the changes to the vendor's driver (`patches/`), `build.sh` |
| `tools/` | `exp-smac.sh` (load, connect, look into the firmware, restore), `board-regress.sh` (the regression, and the comparison with another build), `tput.py` and `tput.c` (throughput), `prof.c` and `prof.py` (where the kernel's time goes, without `perf`), `chipmem.py` (reads chip memory through the vendor's driver) |
| `work/` | everything fetched or built, and your own settings and secrets; not committed |

Build firmware and driver from the same commit: `AICFW_ABI` in `fw/abi.h` is the version of the
interface between them. The firmware image is the same byte for byte wherever it is built with this
`flake.lock`.

## Setting up

The tools under `tools/` work on a board over ssh. They find it as the host `board` of
`work/board/ssh_config`: root's login, over a link that does not depend on the Wi-Fi
under test (it goes away in between). Addresses, networks and paths of your own go to
`work/board/env`, passwords and certificates to `work/secret/`; nothing under `work/`
is committed.

```sh
mkdir -p work/board work/secret
cp tools/board.env.example work/board/env          # and fill it in
ssh -F work/board/ssh_config board sh -c "'uname -a'"
```

They assume OpenRC and busybox, and the vendor's driver (`aic8800_bsp`, `aic8800_fdrv`) as
the board's own; on another system read `tools/exp-smac.sh` first (`load`, `restore`).

Reading chip memory without unloading the stock driver:

```sh
tools/chipmem.py read 40320004 1
```

## Only the firmware

```sh
fw/build.sh                # work/fw/image/fmacfw_8800d80_h_u02.bin: our firmware, under the name the loader asks for
tools/exp-fw.sh load       # the board's own modules load the chip from a tmpfs copy of its firmware directory holding that file
tools/exp-fw.sh info       # the info block our code wrote into the chip's RAM at start
tools/exp-fw.sh restore    # the board's own firmware again
```

Nothing on the board's disk and none of its modules is replaced: its
`aic8800_bsp` reads the firmware directory from a module parameter. With the
board's own (FullMAC) driver our firmware only shows that it starts; for its driver
see the next section.

## Firmware and driver

```sh
fw/build.sh                            # our firmware image
driver/build.sh CONFIG_AIC_SMAC=y      # the module
tools/exp-smac.sh load                 # our image for the chip and our aic8800_smac in place of the board's aic8800_fdrv
tools/exp-smac.sh up
tools/exp-smac.sh connect g256         # wpa_supplicant with /run/aicfw/g256.conf on the board, then DHCP
python3 tools/tput.py 192.0.2.10       # the board runs /run/aicfw/tput (tools/tput.c, built with tools/board-cc)
tools/exp-smac.sh cycle g256 10        # reassociations; `roam` between BSSes
tools/exp-smac.sh fwlog                # the firmware's own log: its start, the driver's calls into it
tools/exp-smac.sh rc                   # the firmware's rate control: candidates, what is known of each, the chain, counters
tools/exp-smac.sh fixrate 0 2889       # station 0 at one rate (HE MCS 9, 40 MHz); `fixrate 0`: the firmware chooses again
tools/exp-smac.sh pktmem               # the firmware's packet memory: free blocks of each pool, the fewest there ever were, who found no descriptor
tools/exp-smac.sh hostmsg              # messages between host and firmware: how many each way, what went wrong with any
tools/exp-smac.sh fromhost             # data packets from the host: frames made of them, packets dropped, blocks handed to the controller
tools/exp-smac.sh txsched              # the TX scheduler: frames pushed by kind, Block Ack windows without room
tools/exp-smac.sh tohost               # received frames for the host: descriptors queued, packets and descriptors taken
tools/exp-smac.sh sdio                 # what the SDIO controller's interrupt has said: packets each way, errors
tools/exp-smac.sh ps                   # power save: how long the MAC has dozed, beacons, Nulls; `ps on`, `ps off`
tools/exp-smac.sh ap                   # an access point (`load smac_ap=1`): beacons, group frames, what is held for sleeping clients
tools/exp-smac.sh rxrates              # the rates the downlink comes at, and what of it does not arrive at once
tools/exp-smac.sh peek 4024012c 2      # words of the chip's memory or registers; `poke <address> <value>` writes one (experiments)
tools/exp-smac.sh restore              # the board's own firmware, module and services back, and the board compared with before
```

`/run/aicfw/<name>.conf` is a wpa_supplicant configuration on the board's
tmpfs (`ctrl_interface=/run/aicfw/wpa-<name>`; `tools/board-mkconf.sh` writes
the ones for the test networks from the secrets in `work/secret/`);
remove `/run/aicfw` afterwards, it holds the test networks' credentials. The
driver refuses a firmware that is not ours (it reads the info block at
0x173fe0).

The regression, about 20 minutes with the comparison:

```sh
tools/board-regress.sh start           # load, credentials and configurations, first association
tools/board-regress.sh run             # both networks: throughput, reassociations, roaming, rekey under load
tools/board-regress.sh ab <tree> <label> <ours> [up|down|both]   # throughput against an older image, loaded in turn (uplink unless told)
tools/board-regress.sh alt <tree> <label> <ours> [up|down|both] [rounds]   # the same with as many runs of each: for a difference `ab` leaves open
tools/board-regress.sh stop            # the board as it was, and a check of that
```

Compare two images by runs of the same place in a pair: of two 40 s runs
after an association the first is 5 to 12 Mbit/s below the second, whatever
the image (`lessons.md`).

What a firmware that stops does to the connection (it is stopped on purpose; the
driver starts the chip anew):

```sh
tools/exp-recover.sh loop 3            # nothing is answered any more, three times; `fault`: a processor fault
tools/exp-recover.sh fault 3 load      # with a download going on; `scan`: in the middle of a scan
```

An access point (`ap-mode.md`):

```sh
tools/exp-smac.sh load smac_ap=1       # then hostapd on wlan0: driver=nl80211, ieee80211n/ac/ax=1,
                                       # wpa_key_mgmt=SAE, rsn_pairwise=GCMP-256, group_mgmt_cipher=BIP-GMAC-256, ieee80211w=2
tools/exp-smac.sh ap                   # its beacons and what is held for whom
```
