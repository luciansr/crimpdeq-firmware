//! Publish this controller's flash and RAM map to the linker.
//!
//! `memory.x` lives here, not in the binary crate, because it *is* a property of
//! this controller: where the factory MBR ends, which page the calibration blob
//! and the boot journal sit in, and how much RAM the radio's dynamic allowance
//! leaves. A second board is a different map, and neither the application nor
//! the binary should have to know either.
//!
//! `cargo:rustc-link-search` from a dependency's build script reaches the final
//! link of anything that depends on it, so this covers three cases at once: the
//! firmware binary, and this crate's own bench binaries — which could not link
//! at all while the map lived in the binary crate they sit beside rather than
//! below.

use std::{env, fs, path::PathBuf};

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR is set by Cargo"));
    fs::copy("memory.x", out.join("memory.x")).expect("copy memory.x to OUT_DIR");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
}
