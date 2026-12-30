// SPDX-License-Identifier: MIT
//! The chip's tables, taken out of the vendor's firmware file, and the linker
//! script.
//!
//! How the modem and the RF of this chip are set up (gains, offsets, the program
//! of the gain control, the power levels) has no source but the vendor's
//! firmware. Those values are the vendor's and are not in this repository: they
//! are read here, from the file `scripts/fetch-vendor.sh` fetches (or the one
//! `AIC_VENDOR_FW` names), and become `tables.rs` in cargo's output directory.
//! No code is taken from it.
use std::{env, fmt::Write, fs, path::Path};

const FILE: &str = "../work/vendor/aic8800/src/SDIO/driver_fw/fw/aic8800D80/fmacfw_8800d80_h_u02.bin";
/// Where the file is loaded, how long it is, and a word that says which it is.
const BASE: usize = 0x12_0000;
const LEN: usize = 341_768;
const VERSION: (usize, u32) = (0x12_001c, 0x0609_0101);

/// Name, kind, address, shape (the innermost dimension first), with how many bytes
/// lie between two of the outermost beyond what they hold.
const TABLES: [(&str, &str, usize, &[usize], usize); 14] = [
    ("static AGC_PROGRAM", "u32", 0x12_3994, &[512], 0),
    ("static SCALE_24", "u8", 0x12_4194, &[9], 0),
    ("static SCALE_5", "u8", 0x12_41a0, &[12], 0),
    ("const PREDISTORTION", "u32", 0x16_ea84, &[12], 0),
    ("const TX_GAIN_24", "u32", 0x17_0d04, &[32, 3], 0),
    ("const TX_GAIN_5_THIRD", "u32", 0x17_0e84, &[32, 6], 0),
    ("const TX_GAIN_5", "u32", 0x17_1184, &[32, 3, 6], 0),
    ("const DC_24", "u32", 0x17_1aa4, &[5, 16, 2], 0),
    ("const DC_5", "u32", 0x17_1d38, &[5, 16, 3, 3], 0),
    ("const GAIN_24", "u32", 0x17_287c, &[3, 16, 2], 4),
    ("const GAIN_5_LOW", "u32", 0x17_2a04, &[3, 16, 6], 0),
    ("const GAIN_5_HIGH", "u32", 0x17_2e88, &[3, 16, 6], 0),
    ("const LEVELS", "u8", 0x17_33d2, &[68], 0),
    ("const RESPONSE_POWER", "i8", 0x17_3432, &[2], 0),
];

fn values(out: &mut String, fw: &[u8], kind: &str, at: &mut usize, shape: &[usize], gap: usize) {
    let (n, inner) = shape.split_last().unwrap();
    out.push('[');
    for _ in 0..*n {
        if inner.is_empty() {
            let o = *at - BASE;
            match kind {
                "u32" => write!(out, "{:#010x}", u32::from_le_bytes(fw[o..o + 4].try_into().unwrap())),
                "i8" => write!(out, "{}", fw[o] as i8),
                _ => write!(out, "{}", fw[o]),
            }
            .unwrap();
            *at += if kind == "u32" { 4 } else { 1 };
        } else {
            values(out, fw, kind, at, inner, 0);
            *at += gap;
        }
        out.push(',');
    }
    out.push(']');
}

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    // cargo knows nothing of the linker script otherwise
    println!("cargo:rerun-if-changed=link.ld");
    println!("cargo:rerun-if-env-changed=AIC_VENDOR_FW");
    let path = env::var("AIC_VENDOR_FW").unwrap_or_else(|_| FILE.into());
    println!("cargo:rerun-if-changed={path}");
    let fw = fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}; run scripts/fetch-vendor.sh first"));
    let word = VERSION.0 - BASE;
    assert!(
        fw.len() == LEN && fw[word..word + 4] == VERSION.1.to_le_bytes(),
        "{path} is not the version of the vendor's firmware whose tables are known here"
    );
    let mut out = String::new();
    for (name, kind, addr, shape, gap) in TABLES {
        let ty = shape.iter().fold(kind.to_string(), |t, n| format!("[{t}; {n}]"));
        write!(out, "pub {name}: {ty} = ").unwrap();
        values(&mut out, &fw, kind, &mut { addr }, shape, gap);
        out.push_str(";\n");
    }
    fs::write(Path::new(&env::var("OUT_DIR").unwrap()).join("tables.rs"), out).unwrap();
}
