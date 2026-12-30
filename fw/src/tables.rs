// SPDX-License-Identifier: MIT
//! What the chip's modem and RF are set up with: values that describe the
//! hardware, for which there is no source but the vendor's firmware. They are not
//! in this repository: `build.rs` takes them out of the vendor's file. `data.rs`
//! puts them where they are used.

/// A DC offset table: 16 entries of five words, by RX gain.
pub type Dc = [[u32; 5]; 16];
/// An RX gain table: 16 entries of three words.
pub type Gain = [[u32; 3]; 16];
/// A TX gain table: a word for each of 32 steps.
pub type TxGain = [u32; 32];

include!(concat!(env!("OUT_DIR"), "/tables.rs"));
