// SPDX-License-Identifier: MIT
//! The kernel's lists (the vendor's `co_list_*`): a head of
//! two words, the first and the last element; an element's first word points
//! to the next.
//!
//! As the vendor's, `extract` and `pop_front` leave the element's own first
//! word alone, and `pop_front` leaves the "last" word of a list it empties
//! 0. Nothing here masks interrupts: the caller does.

use crate::mem::{rd32, wr32};

const FIRST: usize = 0;
const LAST: usize = 4;
const NEXT: usize = 0;

unsafe fn next(element: *mut u8) -> *mut u8 {
    rd32(element, NEXT) as *mut u8
}

/// An empty list.
pub unsafe extern "C" fn init(list: *mut u8) {
    wr32(list, FIRST, 0);
    wr32(list, LAST, 0);
}

/// `co_list_push_back`.
pub unsafe extern "C" fn push_back(list: *mut u8, element: *mut u8) {
    if rd32(list, FIRST) == 0 {
        wr32(list, FIRST, element as u32);
    } else {
        wr32(rd32(list, LAST) as *mut u8, NEXT, element as u32);
    }
    wr32(list, LAST, element as u32);
    wr32(element, NEXT, 0);
}

/// `co_list_push_front`.
pub unsafe extern "C" fn push_front(list: *mut u8, element: *mut u8) {
    let first = rd32(list, FIRST);
    if first == 0 {
        wr32(list, LAST, element as u32);
    }
    wr32(element, NEXT, first);
    wr32(list, FIRST, element as u32);
}

/// `co_list_pop_front`: the first element, or null.
pub unsafe extern "C" fn pop_front(list: *mut u8) -> *mut u8 {
    let element = rd32(list, FIRST) as *mut u8;
    if !element.is_null() {
        wr32(list, FIRST, next(element) as u32);
        if rd32(list, LAST) == element as u32 {
            wr32(list, LAST, 0);
        }
    }
    element
}

/// `element` out of the list, which `before` (null: the head) points to.
pub unsafe fn unlink(list: *mut u8, before: *mut u8, element: *mut u8) {
    wr32(if before.is_null() { list } else { before }, NEXT, next(element) as u32);
    if rd32(list, LAST) == element as u32 {
        wr32(list, LAST, before as u32);
    }
}

/// `co_list_extract`: `element` taken out wherever it is.
pub unsafe extern "C" fn extract(list: *mut u8, element: *mut u8) {
    let mut before: *mut u8 = core::ptr::null_mut();
    let mut e = rd32(list, FIRST) as *mut u8;
    while !e.is_null() {
        if e == element {
            unlink(list, before, element);
            return;
        }
        before = e;
        e = next(e);
    }
}

/// The first element `wanted` says yes to, taken out; null when there is
/// none.
pub unsafe fn extract_first(list: *mut u8, wanted: impl Fn(*mut u8) -> bool) -> *mut u8 {
    let mut before: *mut u8 = core::ptr::null_mut();
    let mut e = rd32(list, FIRST) as *mut u8;
    while !e.is_null() && !wanted(e) {
        before = e;
        e = next(e);
    }
    if !e.is_null() {
        unlink(list, before, e);
    }
    e
}

/// `element` behind `after` (null: at the front; nowhere when `after` is not
/// in the list).
pub unsafe extern "C" fn insert_after(list: *mut u8, after: *mut u8, element: *mut u8) {
    if after.is_null() {
        push_front(list, element);
        return;
    }
    let mut e = rd32(list, FIRST) as *mut u8;
    while !e.is_null() {
        if e == after {
            wr32(element, NEXT, next(after) as u32);
            wr32(after, NEXT, element as u32);
            if rd32(list, LAST) == after as u32 {
                wr32(list, LAST, element as u32);
            }
            return;
        }
        e = next(e);
    }
}
