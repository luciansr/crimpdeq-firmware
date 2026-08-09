//! The Seeed Studio XIAO nRF52840 controller.
//!
//! Everything specific to this silicon is here and nowhere else: the pin map,
//! the load-cell drivers and their buses, the BLE stack, calibration flash, both
//! status LEDs, the USB diagnostics console, and the boot sequence that has to
//! interleave all of it in one particular order.
//!
//! # The boundary
//!
//! The application is `crimpdeq-core`. It cannot name this crate — cargo will
//! not let it, because the dependency points this way — so "no board code in
//! the application" is a property of the build graph rather than a rule someone
//! has to remember. What this crate offers upward is the port implementations in
//! [`ports`] plus [`Board::init`], and the binary above wires the two together.
//!
//! # Why boot is not a trait method
//!
//! [`Board::init`] is inherent rather than something like `Controller::split`,
//! because startup here is genuinely irregular and pretending otherwise would
//! cost more than it bought. It interleaves with the diagnostics console's boot
//! staging; VBUS has to be sampled *before* the radio starts, because reading a
//! SoftDevice-restricted register afterwards returns zero and looks exactly like
//! an unplugged board; and the startup RGB has to be released before the PWM
//! driver can claim the same three pins. The traits exist so the *application*
//! is generic — not to claim that every board comes up the same way.

#![no_std]

pub mod ble;
pub mod bus;
pub mod pins;
pub mod ports;
pub mod progressor;
pub mod rates;
pub mod storage;
pub mod usb_diag;
// One module per light, because each is its own peripheral, its own pins and its
// own brightness. `crimpdeq_core::platform::Lights` composes them.
#[cfg(feature = "status-led-onboard")]
pub mod onboard_light;
#[cfg(feature = "status-led-external")]
pub mod ws2812_light;
// Shared by the external light and the bench diagnostic that exists to tell you
// whether it is wired, so it is gated on either.
#[cfg(any(feature = "status-led-external", feature = "led-self-test"))]
pub mod ws2812;

mod init;

pub use init::{Board, BuildInfo, Parts};
