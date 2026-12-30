#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""TCP throughput to and from the board over its Wi-Fi link.

    tput.py <board wlan address> [--secs N] [--port P] [--dir up|down|both|bursts] [--rate N]

The board runs tools/tput.c (`tput <its wlan address>`). "down" is host ->
board (the AP's downlink to the chip), "up" is board -> host (the chip's
transmit path). Each figure is measured by the receiving end. "bursts" is up,
too, but no more than --rate Mbit/s (20), in 30 bursts a second: something for
a ping to run beside.

For "up" it also says how many of the TCP segments came out of order. Under
a Block Ack session that works it is a fraction of a percent; 30 % and more
means that the access point does not put the frames into order (the rate
alone hardly shows it: docs/driver.md).
"""
import argparse
import socket
import struct
import time


def down(host, port, secs):
    s = socket.create_connection((host, port), timeout=10)
    s.sendall(b"D" + bytes([secs]))
    buf = b"\x5a" * 65536
    end = time.monotonic() + secs
    while time.monotonic() < end:
        s.sendall(buf)
    s.shutdown(socket.SHUT_WR)
    s.settimeout(30)
    line = b""
    while not line.endswith(b"\n"):
        chunk = s.recv(64)
        if not chunk:
            break
        line += chunk
    s.close()
    nbytes, usec = (int(x) for x in line.split())
    return nbytes * 8 / usec          # bits per microsecond = Mbit/s


def up(host, port, secs, rate=None):
    s = socket.create_connection((host, port), timeout=10)
    s.sendall(b"U" + bytes([secs]) if rate is None else b"V" + bytes([secs, rate]))
    s.settimeout(secs + 15)
    total = 0
    start = time.monotonic()
    while True:
        chunk = s.recv(65536)
        if not chunk:
            break
        total += len(chunk)
    elapsed = time.monotonic() - start
    # struct tcp_info (Linux): tcpi_data_segs_in, tcpi_rcv_ooopack
    info = s.getsockopt(socket.IPPROTO_TCP, socket.TCP_INFO, 256)
    segs, ooo = (struct.unpack_from("=I", info, at)[0] for at in (152, 224))
    s.close()
    return total * 8 / elapsed / 1e6, 100 * ooo / max(segs, 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("host")
    ap.add_argument("--secs", type=int, default=5)
    ap.add_argument("--port", type=int, default=5210)
    ap.add_argument("--dir", choices=["up", "down", "both", "bursts"], default="both")
    ap.add_argument("--rate", type=int, default=20)
    args = ap.parse_args()
    if args.dir in ("down", "both"):
        print(f"down (host -> board): {down(args.host, args.port, args.secs):7.2f} Mbit/s")
    if args.dir in ("up", "both"):
        rate, ooo = up(args.host, args.port, args.secs)
        print(f"up   (board -> host): {rate:7.2f} Mbit/s  ({ooo:.1f} % out of order)")
    if args.dir == "bursts":
        rate, ooo = up(args.host, args.port, args.secs, args.rate)
        print(f"bursts (board -> host): {rate:7.2f} Mbit/s  ({ooo:.1f} % out of order)")


if __name__ == "__main__":
    main()
