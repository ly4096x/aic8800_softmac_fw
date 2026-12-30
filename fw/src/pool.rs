// SPDX-License-Identifier: MIT
//! A pool of fixed-size blocks with a queue of the free ones: the logic of
//! the host interface's packet memory (`pktmem.rs`). It has no chip and no
//! vendor address in it, and is tested on the host (`fw/test-pool.sh`).
//!
//! Every block has four bytes in front of it, as the vendor's blocks have: the
//! pool's number, whether the block is free, a count of users (1 while it is
//! taken) and a byte for whoever took it. The vendor's lower MAC frees blocks
//! it did not take itself, so a block is told from anything else by its
//! address, and a free one from a taken one by its header.
//!
//! Nothing here masks interrupts: the caller does.

/// Bytes in front of every block.
pub const HEADER: usize = 4;
/// The header's bytes, by their distance in front of the block.
const ID: usize = 4;
const STATE: usize = 3;
const USERS: usize = 2;
pub const USER: usize = 1;

const FREE: u8 = 0x55;
const TAKEN: u8 = 0xaa;

/// The first block of a pool is on a boundary of this many bytes.
const ALIGN: usize = 32;

/// What `give` made of a block.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Given {
    /// It is free again.
    Freed,
    /// It is not a block of this pool.
    NotOurs,
    /// It was free already.
    Twice,
}

/// The layout is read out of the chip by `tools/exp-smac.sh pktmem`: nine
/// words.
#[repr(C)]
pub struct Pool {
    /// The first block, and where one more would be.
    pub first: usize,
    pub end: usize,
    /// From one block to the next: a block and its header.
    pub stride: usize,
    pub count: usize,
    /// Free now; the fewest that ever were; how often one was asked for and
    /// none was there.
    pub free: usize,
    pub low: usize,
    pub empty: usize,
    /// The free ones, the one that has been free longest first; each holds
    /// the next in its first word.
    head: usize,
    tail: usize,
}

impl Pool {
    pub const fn new() -> Pool {
        Pool { first: 0, end: 0, stride: 0, count: 0, free: 0, low: 0, empty: 0, head: 0, tail: 0 }
    }

    /// Decides where `count` blocks of `size` bytes go when what lies before
    /// them ends at `at`: the first on the next 32-byte boundary that leaves
    /// room for its header (a boundary `at` is on does not count), the others
    /// behind it. Fewer blocks when they would not end by `limit`: `count`
    /// says how many there are. Returns where they end. No memory is
    /// touched.
    ///
    /// This is the vendor's rule, so that the vendor's configuration gives
    /// the vendor's layout (which only reported a pool that did not fit).
    /// A pool without blocks takes no room.
    pub fn place(&mut self, at: usize, size: usize, count: usize, limit: usize) -> usize {
        self.stride = size + HEADER;
        self.first = at;
        self.end = at;
        self.count = 0;
        let over = at % ALIGN;
        let mut gap = ALIGN - over;
        if over != 0 && gap < HEADER {
            gap += ALIGN;
        }
        let first = at + gap;
        let room = if limit + HEADER > first { (limit + HEADER - first) / self.stride } else { 0 };
        let count = if count > room { room } else { count };
        if count == 0 {
            return at;
        }
        self.first = first;
        self.count = count;
        self.end = first + count * self.stride;
        self.end - HEADER
    }

    /// Writes every block's header and queues the blocks, the first first.
    /// `id` is what the header says of the pool.
    ///
    /// # Safety
    /// The memory `place` decided on must be there and nobody else's.
    pub unsafe fn fill(&mut self, id: u8) {
        self.head = 0;
        self.tail = 0;
        self.free = 0;
        self.empty = 0;
        let mut block = self.first;
        while block < self.end {
            let p = block as *mut u8;
            p.sub(ID).write(id);
            p.sub(USER).write(0);
            self.queue(block);
            block += self.stride;
        }
        self.low = self.free;
    }

    /// Whether `block` is the address of a block of this pool.
    pub fn holds(&self, block: usize) -> bool {
        block >= self.first && block < self.end && (block - self.first) % self.stride == 0
    }

    /// The block that has been free longest, or null.
    ///
    /// # Safety
    /// As `fill`.
    pub unsafe fn take(&mut self) -> *mut u8 {
        let block = self.head;
        if block == 0 {
            self.empty += 1;
            return core::ptr::null_mut();
        }
        let p = block as *mut u8;
        self.head = p.cast::<usize>().read_unaligned();
        if self.head == 0 {
            self.tail = 0;
        }
        self.free -= 1;
        if self.free < self.low {
            self.low = self.free;
        }
        p.sub(STATE).write(TAKEN);
        p.sub(USERS).write(1);
        p
    }

    /// Gives a block back.
    ///
    /// # Safety
    /// As `fill`.
    pub unsafe fn give(&mut self, block: *mut u8) -> Given {
        let at = block as usize;
        if !self.holds(at) {
            return Given::NotOurs;
        }
        if block.sub(STATE).read() == FREE {
            return Given::Twice;
        }
        self.queue(at);
        Given::Freed
    }

    unsafe fn queue(&mut self, block: usize) {
        let p = block as *mut u8;
        p.sub(STATE).write(FREE);
        p.sub(USERS).write(0);
        p.cast::<usize>().write_unaligned(0);
        if self.tail == 0 {
            self.head = block;
        } else {
            (self.tail as *mut usize).write_unaligned(block);
        }
        self.tail = block;
        self.free += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The vendor's configuration gives the vendor's layout: the addresses are
    /// worked out from its code for the image's values.
    #[test]
    fn the_vendors_layout() {
        let mut desc = Pool::new();
        let end = desc.place(0x1a_0000, 12, 512, 0x1a_0000 + 0x2020);
        assert_eq!(desc.first, 0x1a_0020);
        assert_eq!(desc.stride, 16);
        assert_eq!(desc.count, 512);
        assert_eq!(end, 0x1a_201c);

        let limit = 0x1a_2020 + 0x3dfe0;
        let mut small = Pool::new();
        let mut msg = Pool::new();
        let mut data = Pool::new();
        let at = small.place(0x1a_2020, 124, 96, limit);
        assert_eq!(small.first, 0x1a_2040);
        assert_eq!(at, 0x1a_503c);
        let at = msg.place(at, 1596, 4, limit);
        assert_eq!(msg.first, 0x1a_5040);
        assert_eq!(at, 0x1a_693c);
        let at = data.place(at, 1720, 136, limit);
        assert_eq!(data.first, 0x1a_6940);
        assert_eq!(data.count, 136);
        assert_eq!(at, 0x1d_fd1c);

        // and with data blocks that hold a full-size packet (1588 bytes
        // behind 144 of headroom) the region has room for 135
        let at = data.place(0x1a_693c, 1732, 136, limit);
        assert_eq!(data.count, 135);
        assert_eq!(at, 0x1a_6940 + 135 * 1736 - 4);
    }

    /// The layout of the image as built (`data.rs`: 896 descriptors,
    /// 32 small blocks, the regions' border moved), and that it has room
    /// for data blocks that hold a full-size packet.
    #[test]
    fn our_layout() {
        let mut desc = Pool::new();
        let end = desc.place(0x1a_0000, 12, 896, 0x1a_0000 + 0x3820);
        assert_eq!(desc.count, 896);
        assert_eq!(end, 0x1a_381c);

        let limit = 0x1a_3820 + 0x3c7e0;
        assert_eq!(limit, 0x1e_0000);
        let mut small = Pool::new();
        let mut msg = Pool::new();
        let mut data = Pool::new();
        let at = small.place(0x1a_3820, 124, 32, limit);
        assert_eq!(small.first, 0x1a_3840);
        assert_eq!(small.count, 32);
        let at = msg.place(at, 1596, 4, limit);
        assert_eq!(msg.first, 0x1a_4840);
        let msg_end = at;
        let at = data.place(at, 1720, 136, limit);
        assert_eq!(data.first, 0x1a_6140);
        assert_eq!(data.count, 136);
        assert_eq!(limit - at, 2788);

        let at = data.place(msg_end, 1732, 136, limit);
        assert_eq!(data.count, 136);
        assert_eq!(limit - at, 2788 - 136 * 12);
    }

    #[test]
    fn placing() {
        let mut p = Pool::new();
        // on a boundary: the next one
        assert_eq!(p.place(64, 12, 2, 1000), 96 + 2 * 16 - 4);
        assert_eq!(p.first, 96);
        // four bytes short of one: the header just fits
        p.place(60, 12, 1, 1000);
        assert_eq!(p.first, 64);
        // less: the one after
        p.place(61, 12, 1, 1000);
        assert_eq!(p.first, 96);
        // no blocks, no room
        assert_eq!(p.place(61, 12, 0, 1000), 61);
        assert_eq!(p.count, 0);
        assert!(!p.holds(61));
        assert!(!p.holds(96));
    }

    #[test]
    fn a_pool_that_does_not_fit_has_fewer_blocks() {
        let mut p = Pool::new();
        let end = p.place(0, 28, 10, 1000);
        assert_eq!(end, 32 + 10 * 32 - 4);
        assert_eq!(p.count, 10);
        // to the byte
        assert_eq!(p.place(0, 28, 10, end), end);
        assert_eq!(p.count, 10);
        assert_eq!(p.place(0, 28, 10, end - 1), end - 32);
        assert_eq!(p.count, 9);
        assert_eq!(p.end, 32 + 9 * 32);
        // not even one
        assert_eq!(p.place(0, 28, 10, 59), 0);
        assert_eq!(p.count, 0);
        assert!(!p.holds(32));
        assert_eq!(p.place(0, 28, 10, 0), 0);
        assert_eq!(p.count, 0);
    }

    /// Memory for a pool, and the pool placed in it.
    fn pool(size: usize, count: usize) -> (Vec<u64>, Pool) {
        let mut memory = vec![0u64; (64 + count * (size + HEADER)) / 8 + 1];
        let mut p = Pool::new();
        let limit = memory.as_ptr() as usize + memory.len() * 8;
        p.place(memory.as_mut_ptr() as usize, size, count, limit);
        assert_eq!(p.count, count);
        unsafe { p.fill(3) };
        (memory, p)
    }

    #[test]
    fn taking_and_giving() {
        let (_memory, mut p) = pool(12, 3);
        assert_eq!((p.free, p.low, p.empty), (3, 3, 0));
        unsafe {
            let a = p.take();
            let b = p.take();
            let c = p.take();
            // in the order they lie
            assert_eq!(a as usize, p.first);
            assert_eq!(b as usize, p.first + 16);
            assert_eq!(c as usize, p.first + 32);
            assert_eq!(a.sub(4).read(), 3);
            assert_eq!(a.sub(3).read(), 0xaa);
            assert_eq!(a.sub(2).read(), 1);
            assert_eq!((p.free, p.low, p.empty), (0, 0, 0));
            assert!(p.take().is_null());
            assert_eq!(p.empty, 1);

            // the one that has been free longest comes first
            assert_eq!(p.give(b), Given::Freed);
            assert_eq!(p.give(a), Given::Freed);
            assert_eq!(b.sub(3).read(), 0x55);
            assert_eq!(p.free, 2);
            assert_eq!(p.take(), b);
            assert_eq!(p.give(c), Given::Freed);
            assert_eq!(p.take(), a);
            assert_eq!(p.take(), c);
            assert!(p.take().is_null());
            assert_eq!((p.free, p.low, p.empty), (0, 0, 2));
            assert_eq!(p.give(c), Given::Freed);
            assert_eq!(p.take(), c);
        }
    }

    #[test]
    fn what_is_not_a_taken_block_is_refused() {
        let (_memory, mut p) = pool(12, 3);
        unsafe {
            let a = p.take();
            assert_eq!(p.give(a.wrapping_add(4)), Given::NotOurs);
            assert_eq!(p.give(a.wrapping_sub(16)), Given::NotOurs);
            assert_eq!(p.give(a.wrapping_add(3 * 16)), Given::NotOurs);
            assert_eq!(p.give(core::ptr::null_mut()), Given::NotOurs);
            assert_eq!(p.give(a), Given::Freed);
            assert_eq!(p.give(a), Given::Twice);
            // a block that was never taken
            assert_eq!(p.give(a.wrapping_add(16)), Given::Twice);
            assert_eq!(p.free, 3);
            // and the queue is whole
            assert_eq!(p.take() as usize, p.first + 16);
            assert_eq!(p.take() as usize, p.first + 32);
            assert_eq!(p.take(), a);
            assert!(p.take().is_null());
        }
    }

    #[test]
    fn the_user_byte_is_the_takers() {
        let (_memory, mut p) = pool(124, 2);
        unsafe {
            let a = p.take();
            a.sub(USER).write(7);
            assert_eq!(p.give(a), Given::Freed);
            let b = p.take();
            let again = p.take();
            assert_eq!(again, a);
            assert_eq!(again.sub(USER).read(), 7);
            assert_eq!(b.sub(USER).read(), 0);
        }
    }
}
