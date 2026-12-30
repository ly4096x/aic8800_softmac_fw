#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Make the firmware file the chip is given out of the linked ELF.

    mkimage.py <aicfw.elf> <out.bin>

The host's loader (aic8800_bsp) copies the file to 0x120000 and starts it; it
also reads a few words of its head (fw/src/head.rs). What lies between our
sections is filled with a pattern that faults when executed.

Checked here is what nothing else would notice before the board does: that the
driver's copy of the interface, fw/abi.h, says what the firmware was built
with, and that no address of the vendor's image is left in our source.
"""
import glob
import hashlib
import os
import re
import struct
import sys

from elftools.elf.elffile import ELFFile

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = 0x00120000
FILL = 0xde                     # 0xdede is an undefined instruction
SHF_ALLOC = 2
NUMBERS = {0x00140050, 0x00140078}       # a PLL's settings (start.rs), not addresses


def check_abi_header(note, info_addr):
    """fw/abi.h is the driver's copy of the interface."""
    path = os.path.join(HERE, "abi.h")
    text = open(path).read()
    abi, entries = struct.unpack("<II", note)

    def define(name):
        m = re.search(rf"^#define\s+{name}\s+(\S+)", text, re.M)
        if not m:
            sys.exit(f"{path}: no {name}")
        return int(m.group(1), 0)

    listed = len(re.findall(r"^\s+AICFW_\w+ = AICFW_MSG\(\d+\),", text, re.M))
    for what, header, built in (("AICFW_ABI", define("AICFW_ABI"), abi),
                                ("AICFW_INFO_ADDR", define("AICFW_INFO_ADDR"), info_addr),
                                ("the number of message ids", listed, entries)):
        if header != built:
            sys.exit(f"{path}: {what} is {header:#x}, the firmware was built with {built:#x}")


def check_sources(end):
    """An address inside the image that is written as a number is one of the
    vendor's image: ours come from the linker or from src/data.rs."""
    for path in sorted(glob.glob(os.path.join(HERE, "src", "*.rs"))):
        if os.path.basename(path) in ("data.rs", "tables.rs"):
            continue
        for n, line in enumerate(open(path), 1):
            for m in re.finditer(r"\b0x[0-9a-fA-F_]+", line.split("//")[0]):
                v = int(m.group(0).replace("_", ""), 16)
                if BASE <= v < end and v not in NUMBERS:
                    sys.exit(f"{path}:{n}: {m.group(0)} is an address inside the image")


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    elf_path, out_path = sys.argv[1:]
    with open(elf_path, "rb") as f:
        elf = ELFFile(f)
        info = next(s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols() if s.name == "INFO")
        placed = sorted((s["sh_addr"], s.name, s.data()) for s in elf.iter_sections()
                        if s["sh_flags"] & SHF_ALLOC and s["sh_type"] == "SHT_PROGBITS" and s["sh_size"])
        check_abi_header(elf.get_section_by_name(".abi").data(), info)
        bss = elf.get_section_by_name(".bss")
        ram = bss["sh_size"]
    if placed[0][:2] != (BASE, ".head"):
        sys.exit(f"{placed[0][1]} at {placed[0][0]:#x} is where the head should be")
    end = placed[-1][0] + len(placed[-1][2])
    check_sources(end)
    image = bytearray([FILL]) * (end - BASE)
    for addr, _, data in placed:
        image[addr - BASE:addr - BASE + len(data)] = data
    with open(out_path, "wb") as f:
        f.write(image)
    print(f"{out_path}: {len(image)} bytes, " + ", ".join(f"{n} {len(d)} at {a:#x}" for a, n, d in placed)
          + f"; .bss {ram}; sha256 {hashlib.sha256(image).hexdigest()[:16]}")


if __name__ == "__main__":
    main()
