// SPDX-License-Identifier: MIT
//! The kernel's heap: the logic (`kernel.rs` around it). It has no chip and
//! no vendor address in it, and is tested on the host (`fw/test-heap.sh`).
//!
//! Kernel messages and kernel timers live here, for the length of a pass of
//! the main loop or until a task's state changes: few blocks, all small. As
//! the vendor's: a list of the free blocks by address, the smallest that
//! fits is taken, from its end, and a block given back is merged with free
//! neighbours. Unlike the vendor's: every block's first word says whether it
//! is free, so that a block given back twice, or something that is no block,
//! is refused (the vendor's list was broken then); and it counts.
//!
//! Nothing here masks interrupts: the caller does.

/// A block's first word: its size in bytes, this word included, and in the
/// upper half one of the marks. A free block's second word is the offset of
/// the next free one.
const FREE: u32 = 0x4652_0000;
const TAKEN: u32 = 0x5441_0000;
const MARK: u32 = 0xffff_0000;
/// Bytes in front of what the user of a block gets.
const HEADER: u32 = 4;
/// No block is smaller: a free one has two words.
const SMALLEST: u32 = 8;
/// The end of the free list.
const NONE: u32 = u32::MAX;

/// The layout is read out of the chip by `tools/exp-smac.sh heap`.
#[repr(C)]
pub struct Heap {
    base: *mut u8,
    size: u32,
    /// The first free block's offset.
    first: u32,
    /// Bytes taken now, headers included, and the most that ever were.
    pub used: u32,
    pub most: u32,
    /// Blocks taken and given back so far.
    pub taken: u32,
    pub given: u32,
    /// How often no free block was large enough; blocks refused by `give`.
    pub full: u32,
    pub refused: u32,
}

impl Heap {
    /// Nothing to take until `init`. (All zero: a static of it is .bss.)
    pub const fn new() -> Heap {
        Heap { base: core::ptr::null_mut(), size: 0, first: 0, used: 0, most: 0, taken: 0, given: 0, full: 0, refused: 0 }
    }

    /// All of `size` bytes from `base` (both on a word's boundary, `size`
    /// below 64 KB) one free block. What had been taken is forgotten.
    ///
    /// # Safety
    /// The memory is nobody else's from now on.
    pub unsafe fn init(&mut self, base: *mut u8, size: u32) {
        *self = Heap::new();
        self.base = base;
        self.size = size;
        self.first = 0;
        self.set(0, FREE | size);
        self.set(4, NONE);
    }

    unsafe fn at(&self, off: u32) -> *mut u32 {
        self.base.add(off as usize).cast()
    }
    unsafe fn get(&self, off: u32) -> u32 {
        self.at(off).read()
    }
    unsafe fn set(&self, off: u32, word: u32) {
        self.at(off).write(word)
    }
    unsafe fn block_size(&self, off: u32) -> u32 {
        self.get(off) & !MARK
    }
    unsafe fn next(&self, off: u32) -> u32 {
        self.get(off + 4)
    }
    /// The free list's link to a block: from the one before it, or the head.
    unsafe fn link(&mut self, before: u32, to: u32) {
        if before == NONE {
            self.first = to;
        } else {
            self.set(before + 4, to);
        }
    }

    /// A block of at least `n` bytes, on a word's boundary; null when there
    /// is none.
    ///
    /// # Safety
    /// `init` was called, and nobody wrote outside the blocks they took.
    pub unsafe fn take(&mut self, n: u32) -> *mut u8 {
        if n >= self.size {
            self.full = self.full.wrapping_add(1);
            return core::ptr::null_mut();
        }
        let want = ((n + 3 & !3) + HEADER).max(SMALLEST);
        let (mut best, mut best_size, mut before_best) = (NONE, u32::MAX, NONE);
        let (mut before, mut off) = (NONE, self.first);
        while off != NONE {
            let size = self.block_size(off);
            if size >= want && size < best_size {
                (best, best_size, before_best) = (off, size, before);
            }
            (before, off) = (off, self.next(off));
        }
        if best == NONE {
            self.full = self.full.wrapping_add(1);
            return core::ptr::null_mut();
        }
        let rest = best_size - want;
        let (off, size) = if rest >= SMALLEST {
            self.set(best, FREE | rest);
            (best + rest, want)
        } else {
            let next = self.next(best);
            self.link(before_best, next);
            (best, best_size)
        };
        self.set(off, TAKEN | size);
        self.used += size;
        self.most = self.most.max(self.used);
        self.taken = self.taken.wrapping_add(1);
        self.at(off + HEADER).cast()
    }

    /// `block`, which `take` gave, is free again; false when it is no block
    /// that is taken.
    ///
    /// # Safety
    /// As `take`.
    pub unsafe fn give(&mut self, block: *mut u8) -> bool {
        let off = (block as usize).wrapping_sub(self.base as usize + HEADER as usize);
        if off >= self.size as usize || off % 4 != 0 {
            self.refused = self.refused.wrapping_add(1);
            return false;
        }
        let off = off as u32;
        let word = self.get(off);
        let mut size = word & !MARK;
        if word & MARK != TAKEN || size < SMALLEST || size > self.size - off {
            self.refused = self.refused.wrapping_add(1);
            return false;
        }
        self.used -= size;
        self.given = self.given.wrapping_add(1);
        let (mut before, mut after) = (NONE, self.first);
        while after != NONE && after < off {
            (before, after) = (after, self.next(after));
        }
        // no mark stays inside a block it was merged into
        self.set(off, 0);
        if after == off + size {
            size += self.block_size(after);
            let next = self.next(after);
            self.set(after, 0);
            after = next;
        }
        if before != NONE && before + self.block_size(before) == off {
            let size = self.block_size(before) + size;
            self.set(before, FREE | size);
            self.set(before + 4, after);
        } else {
            self.set(off, FREE | size);
            self.set(off + 4, after);
            self.link(before, off);
        }
        true
    }

    /// Bytes free, and in how many blocks.
    #[cfg(test)]
    unsafe fn free(&self) -> (u32, u32) {
        let (mut bytes, mut blocks, mut off, mut end) = (0, 0, self.first, 0);
        while off != NONE {
            assert_eq!(self.get(off) & MARK, FREE);
            assert!(blocks == 0 || off > end, "free neighbours not merged, or out of order: {off} after {end}");
            bytes += self.block_size(off);
            blocks += 1;
            end = off + self.block_size(off);
            assert!(end <= self.size);
            off = self.next(off);
        }
        (bytes, blocks)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: usize = 0x1c00;

    fn heap(memory: &mut Vec<u32>) -> Heap {
        let mut h = Heap::new();
        unsafe { h.init(memory.as_mut_ptr().cast(), 4 * memory.len() as u32) };
        h
    }

    fn numbers(mut seed: u32) -> impl FnMut(u32) -> u32 {
        move |below| {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed % below
        }
    }

    #[test]
    fn before_init() {
        let mut h = Heap::new();
        unsafe {
            assert!(h.take(0).is_null() && h.take(4).is_null() && !h.give(8 as *mut u8));
        }
    }

    #[test]
    fn all_of_it() {
        let mut m = vec![0; SIZE / 4];
        let mut h = heap(&mut m);
        unsafe {
            let p = h.take(SIZE as u32 - 4);
            assert_eq!(p as usize, m.as_ptr() as usize + 4);
            assert!(h.take(0).is_null() && h.take(1).is_null() && h.take(u32::MAX).is_null());
            assert_eq!((h.full, h.used), (3, SIZE as u32));
            assert!(h.give(p));
            assert_eq!(h.free(), (SIZE as u32, 1));
        }
    }

    #[test]
    fn the_smallest_that_fits() {
        let mut m = vec![0; SIZE / 4];
        let mut h = heap(&mut m);
        unsafe {
            let p: Vec<_> = [100, 4, 40, 4, 60, 4].iter().map(|&n| h.take(n)).collect();
            assert!(h.give(p[0]) && h.give(p[2]) && h.give(p[4]));
            // 40 fits 36 best, and what is left of it is too small for a block of its own
            assert_eq!(h.take(36), p[2]);
            assert_eq!(h.take(56), p[4]);
            assert_eq!(h.free().1, 2);
        }
    }

    #[test]
    fn refused() {
        let mut m = vec![0; SIZE / 4];
        let mut h = heap(&mut m);
        unsafe {
            let (a, b, c) = (h.take(20), h.take(20), h.take(20));
            assert!(h.give(b));
            assert!(!h.give(b), "twice");
            assert!(h.give(a) && !h.give(a) && !h.give(b), "twice, after it was merged");
            assert!(!h.give(c.add(4)) && !h.give(c.add(1)), "inside a block");
            assert!(!h.give(core::ptr::null_mut()) && !h.give(m.as_mut_ptr().add(SIZE / 4 + 1).cast()), "outside");
            assert_eq!((h.refused, h.taken, h.given, h.used), (7, 3, 2, 24));
            assert!(h.give(c));
            assert_eq!(h.free(), (SIZE as u32, 1));
        }
    }

    /// Takes and gives in any order: no two blocks overlap, nobody's bytes
    /// change, and in the end it is one block again.
    #[test]
    fn any_order() {
        for seed in 1..200 {
            let mut m = vec![0xffff_ffff; SIZE / 4];
            let mut h = heap(&mut m);
            let mut rnd = numbers(seed);
            let mut held: Vec<(*mut u8, usize, u8)> = Vec::new();
            for step in 0..2000 {
                if rnd(5) < if step / 200 % 2 == 0 { 3 } else { 2 } {
                    let n = if rnd(8) == 0 { rnd(600) } else { rnd(90) } as usize;
                    let p = unsafe { h.take(n as u32) };
                    if !p.is_null() {
                        assert_eq!(p as usize % 4, 0);
                        unsafe { p.write_bytes(step as u8, n) };
                        held.push((p, n, step as u8));
                    }
                } else if !held.is_empty() {
                    let (p, n, b) = held.swap_remove(rnd(held.len() as u32) as usize);
                    unsafe {
                        assert!((0..n).all(|i| p.add(i).read() == b), "somebody else wrote here");
                        assert!(h.give(p));
                    }
                }
                let (free, _) = unsafe { h.free() };
                assert_eq!(free + h.used, SIZE as u32);
            }
            for (p, _, _) in held {
                assert!(unsafe { h.give(p) });
            }
            assert_eq!(unsafe { h.free() }, (SIZE as u32, 1));
            assert_eq!((h.used, h.refused), (0, 0));
            assert_eq!(h.taken, h.given);
        }
    }
}
