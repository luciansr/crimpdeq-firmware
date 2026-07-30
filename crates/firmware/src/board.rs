//! Board pin map — the single place GPIOs are named.
//!
//! Exactly one `board-*` feature must be selected. The default is the ESP32-C3
//! DevKit, which keeps the original Crimpdeq wiring. Selecting a board only
//! changes which GPIOs the firmware reaches for; the rest of the firmware is
//! board-agnostic.
//!
//! Only the battery ADC pin differs between the supported boards. The HX711 and
//! I2C pins are the same on both, so they are named once (gated by the sensor
//! that uses them) rather than per board. Each pin macro is gated by its
//! consumer's feature so unused wiring never triggers dead-code warnings.

// Exactly one board must be selected.
#[cfg(all(feature = "board-esp32c3-devkit", feature = "board-xiao-esp32c3"))]
compile_error!(
    "Select exactly one board-* feature (board-esp32c3-devkit or board-xiao-esp32c3), not both"
);
#[cfg(not(any(feature = "board-esp32c3-devkit", feature = "board-xiao-esp32c3")))]
compile_error!("Select a board-* feature (board-esp32c3-devkit or board-xiao-esp32c3)");

/// ESP32-C3 DevKit — the original Crimpdeq wiring (battery divider on GPIO1).
#[cfg(feature = "board-esp32c3-devkit")]
mod selected {
    /// The ADC1 GPIO the battery voltage divider is wired to (DevKit: GPIO1).
    pub type BatteryGpio<'d> = esp_hal::peripherals::GPIO1<'d>;

    macro_rules! battery_gpio {
        ($p:expr) => {
            $p.GPIO1
        };
    }
    pub(crate) use battery_gpio;
}

/// Seeed Studio XIAO ESP32-C3.
///
/// GPIO1 is not broken out on the XIAO, so the battery divider moves to A1
/// (GPIO3, an ADC1 channel).
#[cfg(feature = "board-xiao-esp32c3")]
mod selected {
    /// The ADC1 GPIO the battery voltage divider is wired to (XIAO: A1 / GPIO3).
    pub type BatteryGpio<'d> = esp_hal::peripherals::GPIO3<'d>;

    macro_rules! battery_gpio {
        ($p:expr) => {
            $p.GPIO3
        };
    }
    pub(crate) use battery_gpio;
}

pub use selected::BatteryGpio;
pub(crate) use selected::battery_gpio;

// HX711 bit-bang pins (clock on GPIO5, data on GPIO4). Same on both boards.
#[cfg(feature = "sensor-hx711")]
macro_rules! hx711_clock_pin {
    ($p:expr) => {
        $p.GPIO5
    };
}
#[cfg(feature = "sensor-hx711")]
macro_rules! hx711_data_pin {
    ($p:expr) => {
        $p.GPIO4
    };
}
#[cfg(feature = "sensor-hx711")]
pub(crate) use {hx711_clock_pin, hx711_data_pin};

// I2C bus pins for register-based sensors (NAU7802): GPIO6/GPIO7 (the XIAO's
// D4/D5). Same on both boards.
#[cfg(feature = "sensor-nau7802")]
macro_rules! i2c_sda {
    ($p:expr) => {
        $p.GPIO6
    };
}
#[cfg(feature = "sensor-nau7802")]
macro_rules! i2c_scl {
    ($p:expr) => {
        $p.GPIO7
    };
}
#[cfg(feature = "sensor-nau7802")]
pub(crate) use {i2c_scl, i2c_sda};

// SPI bus + control pins for the ADS1220. GPIO8/9/10 are the XIAO's D8/D9/D10
// SPI pads; CS and DRDY use GPIO4/GPIO5 (the XIAO's D2/D3), which are free when
// the HX711 is not selected and avoid both boards' battery pins.
#[cfg(feature = "sensor-ads1220")]
macro_rules! spi_sck {
    ($p:expr) => {
        $p.GPIO8
    };
}
#[cfg(feature = "sensor-ads1220")]
macro_rules! spi_miso {
    ($p:expr) => {
        $p.GPIO9
    };
}
#[cfg(feature = "sensor-ads1220")]
macro_rules! spi_mosi {
    ($p:expr) => {
        $p.GPIO10
    };
}
#[cfg(feature = "sensor-ads1220")]
macro_rules! spi_cs {
    ($p:expr) => {
        $p.GPIO4
    };
}
#[cfg(feature = "sensor-ads1220")]
macro_rules! ads_drdy {
    ($p:expr) => {
        $p.GPIO5
    };
}
#[cfg(feature = "sensor-ads1220")]
pub(crate) use {ads_drdy, spi_cs, spi_miso, spi_mosi, spi_sck};

// Addressable status-LED data pin. GPIO21 (the XIAO's D6) by default.
//
// Free in every sensor combination: the HX711 uses GPIO4/5, I2C uses GPIO6/7,
// SPI uses GPIO8/9/10 plus CS on GPIO4 and DRDY on GPIO5, and the battery
// divider sits on GPIO1 (DevKit) or GPIO3 (XIAO). GPIO20/21 are UART0, which
// this firmware never claims — logging goes over RTT through the C3's built-in
// USB Serial/JTAG, not UART0.
//
// `status-led-gpio2` moves the pin to GPIO2 (the XIAO's D0) instead. GPIO2 works
// electrically, but it is an ESP32-C3 **strapping pin**: it is sampled at reset
// and must read high for both SPI boot and download boot, and unlike GPIO9 it
// has no internal pull-up. A WS2812 data input is high-impedance, so the pin
// floats at reset unless an external ~10k pull-up to 3V3 is fitted. Once the RMT
// peripheral owns the pin it drives push-pull and overrides that pull-up
// easily, so the >50 us low reset pulse the LED needs to latch still works. See
// `docs/hardware/status-led.md`.
#[cfg(all(feature = "status-led", feature = "status-led-gpio2"))]
macro_rules! status_led_pin {
    ($p:expr) => {
        $p.GPIO2
    };
}
#[cfg(all(feature = "status-led", not(feature = "status-led-gpio2")))]
macro_rules! status_led_pin {
    ($p:expr) => {
        $p.GPIO21
    };
}
#[cfg(feature = "status-led")]
pub(crate) use status_led_pin;

#[cfg(all(feature = "status-led-gpio2", not(feature = "status-led")))]
compile_error!("status-led-gpio2 only selects a pin; enable the status-led feature too");
