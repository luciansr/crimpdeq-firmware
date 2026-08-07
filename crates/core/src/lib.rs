//! Hardware-agnostic core logic for the Crimpdeq firmware.
//!
//! Modules here have no dependency on `esp-hal`, `trouble-host`, `embassy` or a
//! `defmt` transport, so they compile for the host and are unit-tested with a
//! plain `cargo test`. The firmware plugs its concrete hardware types into these;
//! tests plug in mocks. Logic is extracted here **as the firmware adopts it** —
//! nothing is mirrored here that the firmware does not use.
#![cfg_attr(not(test), no_std)]

pub mod battery;
pub mod calibration;
pub mod progressor;
pub mod rates;
pub mod resample;
pub mod rfd;
pub mod sensor;
#[cfg(feature = "status-led")]
pub mod status;

#[cfg(test)]
pub(crate) mod test_util;
