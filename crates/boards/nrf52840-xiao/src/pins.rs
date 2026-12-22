//! Seeed Studio XIAO nRF52840 pin map.
//!
//! The logical D-number follows the labels printed on the XIAO board. Keeping
//! every mapping here makes the sensor setup in `main.rs` independent of the
//! package-level nRF GPIO names.

#[cfg(not(feature = "board-xiao-nrf52840"))]
compile_error!("Select the board-xiao-nrf52840 feature");

/// The built-in battery divider output (AIN7_BAT).
pub type BatteryGpio = embassy_nrf::peripherals::P0_31;
/// Active-low enable for the built-in battery divider.
pub type BatteryEnableGpio = embassy_nrf::peripherals::P0_14;

macro_rules! battery_gpio {
    ($p:expr) => {
        $p.P0_31
    };
}
macro_rules! battery_enable_pin {
    ($p:expr) => {
        $p.P0_14
    };
}
/// Charge-current select for the built-in charger (HICHG). Low is 100 mA,
/// floating is 50 mA.
macro_rules! charge_current_pin {
    ($p:expr) => {
        $p.P0_13
    };
}
pub(crate) use battery_enable_pin;
pub(crate) use battery_gpio;
pub(crate) use charge_current_pin;

// HX711 on D3 (clock) and D2 (data), matching the two adjacent analog pads
// used by the XIAO nRF52840 build.
#[cfg(feature = "sensor-hx711")]
macro_rules! hx711_clock_pin {
    ($p:expr) => {
        $p.P0_29
    };
}
#[cfg(feature = "sensor-hx711")]
macro_rules! hx711_data_pin {
    ($p:expr) => {
        $p.P0_28
    };
}
#[cfg(feature = "sensor-hx711")]
pub(crate) use {hx711_clock_pin, hx711_data_pin};

// NAU7802 on the XIAO's dedicated I2C pads: D4/SDA and D5/SCL.
#[cfg(feature = "sensor-nau7802")]
macro_rules! i2c_sda {
    ($p:expr) => {
        $p.P0_04
    };
}
#[cfg(feature = "sensor-nau7802")]
macro_rules! i2c_scl {
    ($p:expr) => {
        $p.P0_05
    };
}
#[cfg(feature = "sensor-nau7802")]
pub(crate) use {i2c_scl, i2c_sda};

// ADS1220 on D8/D9/D10, with CS and DRDY on D2/D3.
#[cfg(feature = "sensor-ads1220")]
macro_rules! spi_sck {
    ($p:expr) => {
        $p.P1_13
    };
}
#[cfg(feature = "sensor-ads1220")]
macro_rules! spi_miso {
    ($p:expr) => {
        $p.P1_14
    };
}
#[cfg(feature = "sensor-ads1220")]
macro_rules! spi_mosi {
    ($p:expr) => {
        $p.P1_15
    };
}
#[cfg(feature = "sensor-ads1220")]
macro_rules! spi_cs {
    ($p:expr) => {
        $p.P0_28
    };
}
#[cfg(feature = "sensor-ads1220")]
macro_rules! ads_drdy {
    ($p:expr) => {
        $p.P0_29
    };
}
#[cfg(feature = "sensor-ads1220")]
pub(crate) use {ads_drdy, spi_cs, spi_miso, spi_mosi, spi_sck};

// External addressable RGB LED data line on D6. Gated separately from the
// onboard channels, so a production board that fits no WS2812 leaves both D6 and
// PWM0 free rather than driving an 800 kHz waveform into open air.
#[cfg(feature = "status-led-external")]
macro_rules! status_led_data_pin {
    ($p:expr) => {
        $p.P1_11
    };
}
#[cfg(feature = "status-led-external")]
pub(crate) use status_led_data_pin;

// XIAO built-in active-low RGB LED.
#[cfg(feature = "status-led-onboard")]
macro_rules! status_led_red_pin {
    ($p:expr) => {
        $p.P0_26
    };
}
#[cfg(feature = "status-led-onboard")]
macro_rules! status_led_green_pin {
    ($p:expr) => {
        $p.P0_30
    };
}
#[cfg(feature = "status-led-onboard")]
macro_rules! status_led_blue_pin {
    ($p:expr) => {
        $p.P0_06
    };
}
#[cfg(feature = "status-led-onboard")]
pub(crate) use {status_led_blue_pin, status_led_green_pin, status_led_red_pin};
