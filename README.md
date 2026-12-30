# aic8800_softmac_fw

Open firmware and a Linux driver for the AICsemi **AIC8800D80** Wi-Fi 6 chip.

- **The firmware** is written in Rust and replaces the vendor's on the chip.
- **The driver** plugs the chip into mac80211, the Wi-Fi stack in the Linux kernel.

The vendor's firmware is "FullMAC": it handles connections and encryption by itself, and you
get what it offers. Here the kernel does that work ("SoftMAC"), and the firmware only does what
has to happen on the chip. This gives you **GCMP-256**, which the chip's hardware cannot do, and
with it **WPA3-Enterprise 192-bit**.

This is version **v1.6**, the first public release. It is experimental: I have tested it on one
board only.

## Compared with the vendor's driver

✅ works · ❌ does not work · ❔ not tested

### Speed

TCP on 5 GHz, measured on my arm64 test board:

| | This project | The vendor's driver |
|---|---|---|
| Download, CCMP-128 | 140 Mbit/s | 125 Mbit/s |
| Upload, CCMP-128 | 135 Mbit/s | 127 Mbit/s |
| Download, GCMP-256 | 137 Mbit/s | ❌ |
| Upload, GCMP-256 | 132 Mbit/s | ❌ |

Your numbers will differ with the board, its SDIO bus and the radio link. With GCMP-256 a slower CPU
can be the limit.

### Features

| | This project | The vendor's driver |
|---|---|---|
| GCMP-256, BIP-GMAC-256, WPA3-Enterprise 192-bit | ✅ | ❌ advertised, but its firmware refuses the keys |
| Recovers from a firmware crash | ✅ by itself | ❌ has to be loaded again |
| Respects the transmit power limit Linux sets for your country | ✅ | ❌ uses its built-in table |
| Sleeps in power save mode | ✅ | ❌ never, in its default build |
| Lowers the power where it distorts the fast rates | ✅ uploads went from 107 to 124 Mbit/s on one such channel | ❌ |
| How long a small packet waits next to a full upload | 15 ms | 18 to 34 ms, sometimes over 100 |
| Firmware you can read, change and debug | ✅ with a log and counters | ❌ |
| A station and an access point at the same time | ❌ | ✅ * |
| Wi-Fi Direct (P2P), TDLS | ❌ | ✅ * |
| Other chips of the family, USB, PCIe | ❌ | ✅ * |

\* The vendor's driver offers these. I have not tested them.

## Supported hardware

| | Hardware |
|---|---|
| ✅ | AIC8800D80, "H" version, over **SDIO** (`C8A1:0082`): 2.4 and 5 GHz, Wi-Fi 6, one antenna stream |
| ✅ | arm64 host with Linux 6.18 |
| ❔ | other hosts and kernel versions: may work, not tried |
| ❌ | AIC8800D80 over USB or PCIe |
| ❌ | other chips of the family: AIC8801, AIC8800DC/DW, D80N, D40N, D80X2 |

The ❌ ones are not supported because I do not have the hardware.

**Do you have the "H" version?** The vendor's loader picks the firmware file by version. It has to
load `fmacfw_8800d80_h_u02.bin`; with its log level raised it prints `IS_CHIP_ID_H`. With another
version it loads another file, and this driver refuses to start.

## What works

| | Feature | What it costs |
|---|---|---|
| ✅ | WPA2 and WPA3-Personal (CCMP-128), encrypted by the chip | about the same CPU time as the vendor's driver |
| ✅ | WPA3-Personal with GCMP-256, encrypted by the CPU | more CPU time, see below |
| ✅ | WPA3-Enterprise 192-bit (GCMP-256, EAP-TLS), encrypted by the CPU | more CPU time, see below |
| ✅ | Roaming, key changes under load, channel switches of the access point | |
| ✅ | Automatic recovery when the firmware crashes, `wlan0` stays | 2.5 to 5 s without network |
| ✅ | Access point with hostapd, **off by default** | no station at the same time; tested with two clients |
| ✅ | Power save, **off by default** | the first packet after a pause is about 0.1 s late |
| ✅ | Receiving at 80 MHz | |
| ❌ | Sending on more than 40 MHz | |
| ❌ | An access point on channels that need radar detection (DFS); a station can use them | |
| ❌ | A station and an access point at the same time | |
| ❌ | Wi-Fi Direct (P2P), TDLS, monitor mode, mesh, ad-hoc | |
| ❔ | Access points older than Wi-Fi 6 (802.11n, 802.11ac) | |
| ❔ | Wi-Fi and Bluetooth at the same time | |
| ❔ | Old ciphers (TKIP, WEP) | |
| ❔ | Suspend and resume | |
| ❔ | Access points that schedule uploads (UL OFDMA): the code is there but has never been on the air | |

**How much CPU GCMP-256 takes depends on your CPU**, mostly on whether it has AES instructions. The
board I used has none, which is the bad case: there GCMP-256 at full speed took about twice the CPU
time of CCMP-128, though the CPU still handles it well. With AES instructions it should be much less,
but that has not been measured. With CCMP-128 the chip encrypts, so AES instructions make no
difference.

## Build

You need [Nix](https://nixos.org) with flakes, an arm64 cross compiler, and the built source tree of
the kernel your board runs. Or ask your AI agent to use Nix in a container and build this for you.

```sh
# 1. Fetch the vendor's driver and firmware (they are not part of this repository)
scripts/fetch-vendor.sh

# 2. Build the firmware
nix develop -c fw/build.sh

# 3. Build the kernel modules
KDIR=/path/to/built/kernel CROSS_COMPILE=aarch64-linux-gnu- \
    nix develop -c driver/build.sh CONFIG_AIC_SMAC=y
```

Why the vendor's files are needed:

- **The driver** uses the vendor's code for the SDIO bus, with patches (`driver/patches/`).
- **The firmware** contains no vendor code, but it needs the radio's calibration tables. They exist
  only in the vendor's firmware file, so the build reads them from there.

You get:

| File | What it is |
|---|---|
| `work/fw/image/fmacfw_8800d80_h_u02.bin` | the firmware |
| `work/driver/aic8800/aic8800_bsp/aic8800_bsp.ko` | the vendor's loader module, unchanged |
| `work/driver/aic8800/aic8800_fdrv/aic8800_smac.ko` | the driver |

## Install

Run this on the board as root. Do it over a cable, and stop wpa_supplicant first: Wi-Fi goes down in
between.

```sh
# 1. Copy the vendor's firmware directory and replace one file in it
cp -rL /lib/firmware/<vendor directory for the AIC8800D80> /lib/firmware/aic8800D80-smac
cp fmacfw_8800d80_h_u02.bin /lib/firmware/aic8800D80-smac/

# 2. Point the loader at that directory (no newline at the end)
modprobe aic8800_bsp
printf %s /lib/firmware/aic8800D80-smac > /sys/module/aic8800_bsp/parameters/aic_fw_path

# 3. Swap the drivers
rmmod aic8800_fdrv
modprobe mac80211
insmod aic8800_smac.ko
```

If the driver does not load because of missing or mismatched symbols, your system's `aic8800_bsp` is
another version: use the one from the build.

`wlan0` is then an ordinary mac80211 interface for wpa_supplicant, iwd or NetworkManager. (Tested
with wpa_supplicant 2.12.)

**To go back**, reboot. Nothing is written to the chip, and the vendor's driver stays installed.

Useful switches:

| Do this | To |
|---|---|
| `insmod aic8800_smac.ko smac_ap=1` | allow access point mode ([docs/ap-mode.md](docs/ap-mode.md)) |
| `iw dev wlan0 set power_save on` | turn power save on ([docs/power-save.md](docs/power-save.md)) |
| `insmod aic8800_smac.ko smac_hwcrypto=0` | encrypt everything on the CPU |

All module parameters are in [docs/driver.md](docs/driver.md#module-parameters).

## A word on radio rules

This software controls the radio's frequency and power. It uses the vendor's power tables and
stays within the limits Linux has for your country. Whether that is right for your module and
antenna is for you to check.

## Documentation

| | |
|---|---|
| [docs/firmware.md](docs/firmware.md) | how the firmware is built up |
| [docs/driver.md](docs/driver.md) | how the driver works, and its parameters |
| [docs/rate-control.md](docs/rate-control.md) | how speed and power are chosen |
| [docs/ap-mode.md](docs/ap-mode.md) | access point mode |
| [docs/power-save.md](docs/power-save.md) | power save |
| [docs/development.md](docs/development.md) | testing on a board, looking into the running firmware |
| [docs/lessons.md](docs/lessons.md) | surprises found on the way |

## License

- **The firmware, the tools and the documentation**: [MIT](LICENSE).
- **Everything in `driver/`**: [GPL-2.0](driver/LICENSE), because it builds on the vendor's GPL-2.0
  driver.

The vendor's driver and firmware, which the build fetches, are not part of this repository and stay
under their own terms. That goes for the calibration tables, too: a firmware image you build
contains them, so check those terms before you pass an image on.
