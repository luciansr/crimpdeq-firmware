//! Hardware-agnostic core logic for the Crimpdeq firmware.
//!
//! This crate exists so the firmware's pure logic can be unit-tested on the
//! host: it has no dependency on `esp-hal`, `trouble-host`, `embassy` or a
//! `defmt` transport, only on the `embedded-hal(-async)` and `embedded-storage`
//! traits. The firmware plugs its concrete hardware types into these; tests
//! plug in mocks.
//!
//! Modules mirror the firmware's logic layers:
//! - [`protocol`] — Tindeq Progressor opcodes, response serialization, control
//!   dispatch.
//! - [`state`] — the [`DeviceState`](state::DeviceState) machine (time injected).
//! - [`ble`] — the BLE advertising-data builder.
//! - [`battery`] — the battery voltage-divider conversion.
//! - [`calibration`] — the calibration factor, its least-squares fit and flash blob.
//! - [`sensor`] — the [`LoadCell`](sensor::LoadCell) trait and per-ADC drivers,
//!   generic over `embedded-hal` traits.
#![cfg_attr(not(test), no_std)]

pub mod battery;
pub mod ble;
pub mod calibration;
pub mod protocol;
pub mod sensor;
pub mod state;

/// Maximum number of calibration points that can be stored.
pub const MAX_CALIBRATION_POINTS: usize = 20;

/// A calibration point: `(raw_value, weight_kg)`.
pub type CalibrationPoint = (f32, f32);
