# Lessons

What this work has taught that is not obvious from the code: about the chip,
about replacing a binary piece by piece, about testing a Wi-Fi driver. The
details are where each entry points.

**Conventions.** [V]: verified, in the vendor's firmware or on the board. [I]:
inferred. The vendor's files, and everything of your own board and network, stay in
`work/`, which is not committed.

## The chip

- **AIC8800D80**, SDIO vendor 0xC8A1, device 0x0082 / 0x0182; the processor is a
  Cortex-M4F. The firmware is a raw image which the host writes into RAM at
  0x120000 through the boot ROM and starts there; nothing is signed, nothing of
  it is written to efuse or flash, and a power cycle brings the chip back.
- **No GCMP in the MAC**: version_1 (0x40320004) reads 0x0002fdfb, bit 9 clear.
  The vendor's driver advertises GCMP-256 and BIP-GMAC-256 all the same. That is
  why the host has to encrypt, and why it needs raw 802.11 frames both ways.
- **What the lower MAC wants of an interface it did not connect itself**: the
  peer in the hardware's key RAM (else no BlockAcks), the BSS's channel in the
  interface's entry, the AID of `vif->cfg.aid` (not `sta->aid`).
- **A frame marked as protected goes out in the clear when its policy table names
  no key** (bits 0-9 of the word at 0x0c; bits 10-19, the peer's entry, say
  nothing about encryption). So the firmware discards what it would not encrypt.
- **The longest host packet is a register of the SDIO controller** (0x4024012c,
  in words), which the boot ROM sets below a full-size frame.
- **While the MAC dozes a read of one of its registers never returns**: the only
  place to doze in is the main loop's wait, interrupts masked
  (`power-save.md`).
- **What waits for ever is not what is wanted**: the processor's "an interrupt is
  pending" counts those nobody has enabled, and four are pending for ever.
- **The converters have two clocks**: 320 MHz for centers 5270-5320 and
  5550-5650, else 280. A test on a channel of one kind says nothing about the
  other.
- **The converters' clock needs some time before its duty is measured**: code
  quicker than the vendor's can be too quick where the vendor's has no wait
  written down.
- **The tables' powers are too high for the upper rates on some channels**; the
  rate control tries each upper rate 4 dB quieter as well
  (`rate-control.md`).
- **RAM the firmware never writes is not zero, and not the same after every
  load.** A difference between two builds in such a word means nothing.
- **Do not use the vendor driver's monitor mode**: its RX thread oopses, and so
  does its `rmmod` afterwards.

## Replacing a binary

- **A word that looks like a pointer may be a number**: read the instruction that
  loads it. And an analysis may have merged two functions into one, or one's tail
  call into another.
- **The decompiler leaves out an argument a function only passes on in r0.** Read
  the disassembly before writing a signature down, and past an early return.
- **A word-for-word port can pass every test with its meaning read wrong.** Before
  naming a bit, look for the log strings around it and the driver's structures.
- **A number that looks like the answer is a guess until it is changed and the
  behaviour follows.**
- **A configuration word of the image may override what the host sends** (the
  vendor's EDCA, its TX power). Before relying on a message, read what its handler
  does with the value, and read the register afterwards.
- **The vendor's `DBG_MEM_WRITE_REQ` writes nothing while its firmware runs**, and
  is confirmed all the same.
- **Compare on the PC first**: run the old function and the new one in an emulator
  (Unicorn), and compare every register write, in order, and the RAM. Give the register contents in complementary pairs: with random ones a wrong mask
  planted on purpose passed. That is also why the data and the variables stay at
  the vendor's addresses.
- **What an emulator says of memory nobody initialises is not what the chip does**:
  compare a calibration's results over ten starts
  of each image, too. Its own scatter is the measure.
- **The compiler may change what a function takes**: a pointer argument of a
  function only we call becomes the values behind it. Every function a comparison
  names is in `fw/src/tested.rs`. And a structure the host reads out of the chip
  needs `#[used]`, or it is taken apart into one symbol a field.
- **cargo does not link again when only the linker script changes**, unless
  `build.rs` says so.

## Aggregation and rate control

- **A trial frame under a Block Ack agreement is a whole A-MPDU**: its mark begins
  a new one, and what is pushed after it joins.
- **An A-MPDU's rate feedback is taken from the A-MPDU's descriptor**, not from its
  first frame, which by then has been released or queued again.
- **A new pairwise key ends the uplink's Block Ack session at the access point, and
  nobody says so** (`driver.md`, "Keys"). What showed it was the
  receiver's count of segments out of order (`tcpi_rcv_ooopack`); the rate, the
  BlockAcks and the frame errors all looked well.
- **A reset of the MAC must not take frames for sent that the peer waits for**
  (`firmware.md`).
- **A pinned rate shows the transmitter, the rate control hides it**
  (`tools/exp-smac.sh fixrate`). Choose rates at the edge: one that always or never
  works compares nothing.

## The driver and mac80211

- **The bus layer hid what it had queued from mac80211**, up to 8192 frames a
  priority; a management frame waited behind all of it. Waking mac80211 encrypts
  the next frames on the spot: never do it in the bus thread
  (`driver.md`).
- **A real-time TX thread kept received packets waiting**, and later the reader the
  TX thread (`driver.md`). Results that fall into two groups from
  run to run ask for what differs between the runs; pinning the thread to one CPU
  and the other showed it in minutes.
- **mac80211 hands TCP's big packets to a driver whole** unless
  `vif->netdev_features` has no GSO.
- **mac80211's own way of taking turns starves a station when the driver stops its
  queues** (`ap-mode.md`). An access point shows faults a station cannot:
  test with two clients at once, both ways, one asleep, one gone.
- **wpa_supplicant (2.12) never scans again after a scan of its own was aborted**,
  which is what `ieee80211_restart_hw()` does to one.
- **The vendor's command layer returned 0 for commands nobody answered.**

## Measuring

- **Compare builds only when they are loaded in turn in one session.** The air
  changes by 10 to 40 % within hours, a single 40 s run scatters by 12 Mbit/s, and
  of two runs after an association the first is 5 to 12 below the second. A 6 s run
  says next to nothing. For a difference of 3 Mbit/s it takes twelve runs of each
  (`tools/board-regress.sh alt`). Say before the deciding run what result means
  what.
- **Compare figures only between runs on the same channel.**
- **A share of the processor says little without its clock**: compare share times
  clock, over the rate (`driver.md`). `tools/prof.c` says where the
  kernel's time goes on a board without `perf`.
- **A stage that waits long is not yet the cause.** Name a cause when the change has
  moved the thing complained of, in the same load, more than once.
- **A time taken around a call says how long it took, not what it waited for.** Ask
  the other side before looking for a fault there.
- **A stream that stops for seconds while the traffic beside it goes on is the
  receiving program**, not the driver. Hold the receiver with `kill -STOP` to
  compare, give it real-time priority, and keep a capture of what arrives.
- **A rare fault is best made frequent**: a reset forced every 2 s showed the fault,
  and its end, in minutes.
- **Count the thing itself**: the first power save never dozed, with every test of
  the protocol passed. Only the count of dozes said so.
- **Look at the counters before guessing** (`tools/exp-smac.sh rc`, `pktmem`, `sdio`,
  `hostmsg`, `txsched`, ...), and at the firmware's log (`fwlog`).

## The board's shell

- `ssh host sh -s -- "a b"` hands the script two words: quote for the board's
  shell, `"sh -s -- 'a b'"`.
- Clearing a string module parameter needs a NUL byte (`printf '\000' > ...`): an
  empty write never reaches the kernel.
- The kernel log wraps fast with `smac_debug=1` under traffic: turn it off before a
  throughput test.
- Two builds of a module from the same source with different `-D` flags have the same
  `srcversion`: tell them apart by size or by a symbol in `/proc/kallsyms`.
- After a kernel oops in the driver a normal `reboot` may hang:
  `echo b > /proc/sysrq-trigger`.
