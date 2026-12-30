#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Read the AIC8800's memory through the stock driver's debugfs `regdbg`.

    chipmem.py read <addr> <nwords> [--out FILE] [--host board]
    chipmem.py dump <addr> <nbytes> --out FILE

Each word is one DBG_MEM_READ_REQ to the running firmware (or boot ROM); the
driver printk's the answer and this tool picks it out of the kernel log
between two markers it writes to /dev/kmsg. Read-only: only the "0 <addr>"
form of regdbg is used. Works with the vendor aic8800_fdrv loaded; nothing is
unloaded or changed on the board.

Only read memory known to be mapped (RAM, ROM, registers the firmware itself
reads): the firmware dereferences the address as given, and a bus fault there
takes the Wi-Fi down until the driver is reloaded.
"""
import argparse
import os
import re
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SSH_CONFIG = os.path.join(HERE, "work", "board", "ssh_config")
REGDBG = "$(ls /sys/kernel/debug/ieee80211/phy*/rwnx/regdbg | head -1)"   # the phy number grows with every reload
BATCH = 256          # words per ssh round trip: keeps well inside the kernel log buffer

SCRIPT = r"""
set -e
R=%(regdbg)s
echo "aicmem-begin-%(nonce)s" > /dev/kmsg
a=%(addr)d
n=%(count)d
while [ $n -gt 0 ]; do
    printf '0 %%x' $a > $R
    a=$((a + 4))
    n=$((n - 1))
done
echo "aicmem-end-%(nonce)s" > /dev/kmsg
dmesg | sed -n '/aicmem-begin-%(nonce)s/,/aicmem-end-%(nonce)s/p'
"""

LINE = re.compile(r"\[0x([0-9a-f]+)\] = \[0x([0-9a-f]+)\]")


def read_words(host, addr, count):
    words = {}
    done = 0
    while done < count:
        n = min(BATCH, count - done)
        nonce = os.urandom(6).hex()
        script = SCRIPT % {"regdbg": REGDBG, "nonce": nonce, "addr": addr + 4 * done, "count": n}
        res = subprocess.run(["ssh", "-F", SSH_CONFIG, host, "sh", "-s"], input=script,
                             capture_output=True, text=True, timeout=120)
        if res.returncode != 0:
            sys.exit(f"ssh failed ({res.returncode}): {res.stderr.strip()}")
        got = 0
        for m in LINE.finditer(res.stdout):
            a, v = int(m.group(1), 16), int(m.group(2), 16)
            if addr <= a < addr + 4 * count:
                words[a] = v
                got += 1
        if got < n:
            sys.exit(f"only {got} of {n} words came back at {addr + 4 * done:#x}: "
                     "kernel log wrapped or the firmware stopped answering")
        done += n
    return [words[addr + 4 * i] for i in range(count)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["read", "dump"])
    ap.add_argument("addr", type=lambda s: int(s, 16))
    ap.add_argument("count", type=lambda s: int(s, 0), help="words for read, bytes for dump")
    ap.add_argument("--out")
    ap.add_argument("--host", default="board")
    args = ap.parse_args()
    if args.addr & 3:
        sys.exit("address must be word aligned")
    nwords = args.count if args.cmd == "read" else (args.count + 3) // 4
    words = read_words(args.host, args.addr, nwords)
    if args.cmd == "dump" or args.out:
        if not args.out:
            sys.exit("dump needs --out")
        with open(args.out, "wb") as f:
            f.write(struct.pack(f"<{len(words)}I", *words))
        print(f"{len(words) * 4} bytes from {args.addr:#x} -> {args.out}")
    if args.cmd == "read":
        for i in range(0, len(words), 4):
            print(f"{args.addr + 4 * i:08x}: " + " ".join(f"{w:08x}" for w in words[i:i + 4]))


if __name__ == "__main__":
    main()
