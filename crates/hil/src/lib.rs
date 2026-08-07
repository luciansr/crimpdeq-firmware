//! Hardware-in-the-loop test harness for the Crimpdeq firmware.
//!
//! Builds a chosen firmware configuration, flashes it over `probe-rs`, reads the
//! boot log over RTT, then connects over BLE and asserts on what the device
//! actually does — observed report rate, timestamp spacing and jitter, dropped
//! or malformed packets, and whether a generated waveform survives the
//! acquisition → resample → report chain.
//!
//! It exists because the interesting failures are invisible in a phone app,
//! which just draws a line, and invisible in host unit tests, which do not run
//! an executor. The bug that motivated it — a mocked `read_raw` with no yield
//! starving embassy's cooperative executor and killing the BLE link with no
//! panic to show for it — could only be caught here.
//!
//! # Running
//!
//! Needs a board attached, so the tests are `#[ignore]`d by default and never
//! run in CI. There is one board and one radio, hence `--test-threads=1`:
//!
//! ```text
//! cargo test -p crimpdeq-hil -- --ignored --test-threads=1 --nocapture
//! CRIMPDEQ_HIL_CONFIG=decimate-4 cargo test -p crimpdeq-hil -- --ignored --test-threads=1
//! ```
//!
//! The pure logic in [`proto`], [`analysis`] and [`config`] is host-tested with
//! no hardware, and those tests do run normally.
//!
//! # Interactive use
//!
//! The `crimpdeq` binary in this crate drives the same code by hand — scanning,
//! reading device info, reconfiguring the synthetic load cell's waveform, and
//! recording a run:
//!
//! ```text
//! cargo run -p crimpdeq-hil -- waveform --shape sine --frequency 3
//! cargo run -p crimpdeq-hil -- measure --seconds 20 --frequency 3
//! ```

//! # Diagnostics and flashing without a probe
//!
//! The nRF52840 board has no SWD probe attached and no USB Serial/JTAG
//! peripheral, so [`serial`] talks to the firmware's own USB CDC console
//! instead. Two binaries drive it:
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin monitor         # stream the console
//! cargo run -p crimpdeq-hil --bin flash           # build, flash, then stream
//! ```
//!
//! Neither needs the reset button: the running application resets itself into
//! the factory bootloader on a 1200-baud touch, and a board that panicked or
//! hung comes back in a console-only safe mode that still accepts it.

pub mod analysis;
pub mod board;
pub mod config;
pub mod device;
pub mod fixture;
pub mod proto;
pub mod serial;
