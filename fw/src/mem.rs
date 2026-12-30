// SPDX-License-Identifier: MIT
//! Access to structures that are not ours to declare in full: the vendor
//! firmware's, at offsets read out of its code.
//!
//! The plain accessors need `base + off` aligned for the type; the `u` ones do
//! not (fields the vendor packs at odd offsets, bytes inside a frame).

#[inline(always)]
pub unsafe fn rd8(base: *mut u8, off: usize) -> u8 {
    base.add(off).read()
}

#[inline(always)]
pub unsafe fn wr8(base: *mut u8, off: usize, v: u8) {
    base.add(off).write(v)
}

#[inline(always)]
pub unsafe fn rd16(base: *mut u8, off: usize) -> u16 {
    base.add(off).cast::<u16>().read()
}

#[inline(always)]
pub unsafe fn wr16(base: *mut u8, off: usize, v: u16) {
    base.add(off).cast::<u16>().write(v)
}

#[inline(always)]
pub unsafe fn rd32(base: *mut u8, off: usize) -> u32 {
    base.add(off).cast::<u32>().read()
}

#[inline(always)]
pub unsafe fn wr32(base: *mut u8, off: usize, v: u32) {
    base.add(off).cast::<u32>().write(v)
}

#[inline(always)]
pub unsafe fn rd16u(base: *mut u8, off: usize) -> u16 {
    base.add(off).cast::<u16>().read_unaligned()
}

#[inline(always)]
pub unsafe fn rd32u(base: *mut u8, off: usize) -> u32 {
    base.add(off).cast::<u32>().read_unaligned()
}

/// `memcpy`; the two do not overlap.
#[inline]
pub unsafe fn copy(dst: *mut u8, src: *const u8, n: usize) {
    core::ptr::copy_nonoverlapping(src, dst, n)
}

/// Runs `f` inside a critical section of the vendor code's kind, for calls
/// into vendor functions that expect to be in one. The vendor masks
/// interrupts and counts the nesting in RAM (a flag says that it was the one
/// to mask them); its functions unmask when their own count comes back to
/// zero, so a section of ours around them has to count the same way.
pub unsafe fn vendor_critical<R>(f: impl FnOnce() -> R) -> R {
    use core::arch::asm;
    let primask: u32;
    asm!("mrs {0}, PRIMASK", out(reg) primask, options(nomem, nostack, preserves_flags));
    if primask & 1 == 0 {
        asm!("cpsid i", options(nomem, nostack, preserves_flags));
        (crate::vendor::INT_MASKED_BY_US as *mut u8).write_volatile(1);
    }
    let count = crate::vendor::INT_NESTING as *mut u32;
    count.write_volatile(count.read_volatile().wrapping_add(1));
    let r = f();
    let n = count.read_volatile();
    if n != 0 {
        count.write_volatile(n - 1);
        if n == 1 && (crate::vendor::INT_MASKED_BY_US as *mut u8).read_volatile() != 0 {
            asm!("cpsie i", options(nomem, nostack, preserves_flags));
        }
    }
    r
}

/// Masks interrupts for a short piece of our own code that calls nothing of
/// the vendor's; returns what `irq_restore` puts back.
#[inline(always)]
pub fn irq_save() -> u32 {
    let primask: u32;
    // SAFETY: reads PRIMASK and masks interrupts; undone by irq_restore
    unsafe {
        core::arch::asm!("mrs {0}, PRIMASK", "cpsid i", out(reg) primask, options(nomem, nostack, preserves_flags));
    }
    primask
}

#[inline(always)]
pub fn irq_restore(primask: u32) {
    // SAFETY: puts back what irq_save read
    unsafe {
        core::arch::asm!("msr PRIMASK, {0}", in(reg) primask, options(nomem, nostack, preserves_flags));
    }
}

/// A hardware register.
#[inline(always)]
pub unsafe fn reg_rd(addr: usize) -> u32 {
    (addr as *const u32).read_volatile()
}

#[inline(always)]
pub unsafe fn reg_wr(addr: usize, value: u32) {
    (addr as *mut u32).write_volatile(value)
}
