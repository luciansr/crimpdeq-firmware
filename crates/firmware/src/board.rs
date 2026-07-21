//! Board pin map — the single place GPIOs are named.
//!
//! Exactly one `board-*` feature must be selected. The default is the ESP32-C3
//! DevKit, which keeps the original Crimpdeq wiring. Selecting a board only
//! changes which GPIOs the firmware reaches for; the rest of the firmware is
//! board-agnostic.
//!
//! Both boards expect the same HX711 wiring (clock on GPIO5, data on GPIO4) and
//! the same battery voltage divider (`R1 = 33 kΩ`, `R2 = 10 kΩ`, see
//! [`crimpdeq_core::battery`]). Only the ADC pin the divider feeds differs.

// Exactly one board must be selected.
#[cfg(all(feature = "board-esp32c3-devkit", feature = "board-xiao-esp32c3"))]
compile_error!(
    "Select exactly one board-* feature (board-esp32c3-devkit or board-xiao-esp32c3), not both"
);
#[cfg(not(any(feature = "board-esp32c3-devkit", feature = "board-xiao-esp32c3")))]
compile_error!("Select a board-* feature (board-esp32c3-devkit or board-xiao-esp32c3)");

/// ESP32-C3 DevKit — the original Crimpdeq wiring.
#[cfg(feature = "board-esp32c3-devkit")]
mod selected {
    /// The ADC1 GPIO the battery voltage divider is wired to (DevKit: GPIO1).
    pub type BatteryGpio<'d> = esp_hal::peripherals::GPIO1<'d>;

    macro_rules! hx711_clock_pin {
        ($p:expr) => {
            $p.GPIO5
        };
    }
    macro_rules! hx711_data_pin {
        ($p:expr) => {
            $p.GPIO4
        };
    }
    macro_rules! battery_gpio {
        ($p:expr) => {
            $p.GPIO1
        };
    }
    pub(crate) use battery_gpio;
    pub(crate) use hx711_clock_pin;
    pub(crate) use hx711_data_pin;
}

/// Seeed Studio XIAO ESP32-C3.
///
/// GPIO1 is not broken out on the XIAO, so the battery divider moves to A1
/// (GPIO3, an ADC1 channel). Wire the HX711 to D2/D3 (GPIO4/GPIO5).
#[cfg(feature = "board-xiao-esp32c3")]
mod selected {
    /// The ADC1 GPIO the battery voltage divider is wired to (XIAO: A1 / GPIO3).
    pub type BatteryGpio<'d> = esp_hal::peripherals::GPIO3<'d>;

    macro_rules! hx711_clock_pin {
        ($p:expr) => {
            $p.GPIO5
        };
    }
    macro_rules! hx711_data_pin {
        ($p:expr) => {
            $p.GPIO4
        };
    }
    macro_rules! battery_gpio {
        ($p:expr) => {
            $p.GPIO3
        };
    }
    pub(crate) use battery_gpio;
    pub(crate) use hx711_clock_pin;
    pub(crate) use hx711_data_pin;
}

pub use selected::BatteryGpio;
pub(crate) use selected::{battery_gpio, hx711_clock_pin, hx711_data_pin};
