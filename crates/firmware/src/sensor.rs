//! Sensor selection — exactly one sensor feature picks the load-cell source.
//!
//! The measurement loop drives whatever `Sensor` resolves to through the core
//! [`LoadCell`](crimpdeq_core::sensor::LoadCell) trait, so it never mentions a
//! concrete ADC. The default is the bit-banged HX711 (upstream behavior).
//!
//! `test-mode` counts as a sensor choice rather than a modifier, so it is
//! mutually exclusive with every real driver: a production build cannot acquire
//! a mocked sensor by adding a flag, only by explicitly dropping the real one.
//!
//! The acquisition and report rates live in [`crate::rates`].

// Exactly one sensor must be selected. Test mode is one of the options, not an
// addition to them.
#[cfg(not(any(
    feature = "sensor-hx711",
    feature = "sensor-nau7802",
    feature = "sensor-ads1220",
    feature = "test-mode"
)))]
compile_error!("Select a sensor (sensor-hx711, sensor-nau7802, sensor-ads1220) or test-mode");
#[cfg(any(
    all(feature = "sensor-hx711", feature = "sensor-nau7802"),
    all(feature = "sensor-hx711", feature = "sensor-ads1220"),
    all(feature = "sensor-nau7802", feature = "sensor-ads1220"),
))]
compile_error!("Select exactly one sensor-* feature, not several");
#[cfg(any(
    all(feature = "test-mode", feature = "sensor-hx711"),
    all(feature = "test-mode", feature = "sensor-nau7802"),
    all(feature = "test-mode", feature = "sensor-ads1220"),
))]
compile_error!(
    "test-mode replaces the sensor and cannot be combined with a sensor-* feature. \
     Build it with --no-default-features, e.g. \
     --features board-xiao-esp32c3,test-mode"
);

/// Number of samples packed into each BLE weight-measurement packet.
///
/// Re-exported from [`crate::rates`], where it is derived from the **report**
/// rate rather than the ADC rate.
pub use crate::rates::SAMPLES_PER_PACKET;

/// The selected load-cell driver (HX711 by default).
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub type Sensor<'d> = crate::hx711::Hx711<'d>;

#[cfg(feature = "sensor-nau7802")]
mod nau {
    // At most one rate; default to 80 SPS when none is given.
    #[cfg(all(feature = "nau-rate-80", feature = "nau-rate-320"))]
    compile_error!("Select at most one NAU7802 rate (nau-rate-80 or nau-rate-320)");

    use crimpdeq_core::sensor::nau7802::{Config, Gain, Nau7802, SampleRate};

    #[cfg(feature = "nau-rate-320")]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps320,
    };
    #[cfg(not(feature = "nau-rate-320"))]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps80,
    };

    pub type Sensor<'d> = Nau7802<
        esp_hal::i2c::master::I2c<'d, esp_hal::Async>,
        embassy_time::Delay,
        esp_storage::FlashStorage<'d>,
    >;
}

#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
pub use nau::{CONFIG as NAU_CONFIG, Sensor};

#[cfg(feature = "sensor-ads1220")]
mod ads {
    // At most one rate; default to 90 SPS when none is given.
    #[cfg(all(feature = "ads-rate-90", feature = "ads-rate-1000"))]
    compile_error!("Select at most one ADS1220 rate (ads-rate-90 or ads-rate-1000)");

    use crimpdeq_core::sensor::ads1220::{Ads1220, Config, Gain, SampleRate};
    use embedded_hal_bus::spi::ExclusiveDevice;
    use esp_hal::{
        Async,
        gpio::{Input, Output},
        spi::master::Spi,
    };

    #[cfg(feature = "ads-rate-1000")]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps1000,
    };
    #[cfg(not(feature = "ads-rate-1000"))]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps90,
    };

    /// SPI bus + software chip-select wrapped as an `embedded-hal` SPI device.
    pub type SpiDev<'d> = ExclusiveDevice<Spi<'d, Async>, Output<'d>, embassy_time::Delay>;

    pub type Sensor<'d> =
        Ads1220<SpiDev<'d>, Input<'d>, embassy_time::Delay, esp_storage::FlashStorage<'d>>;
}

#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub use ads::{CONFIG as ADS_CONFIG, Sensor};

/// The synthetic load cell used by test mode.
#[cfg(feature = "test-mode")]
mod mock {
    use crimpdeq_core::sensor::{mock::MockLoadCell, waveform::WaveformConfig};

    /// The waveform the device starts up generating.
    ///
    /// A slow sine is the most useful default: it is obviously synthetic, it
    /// exercises the whole dynamic range, and it makes the status LED visibly
    /// pulse so the board's state is readable with no app attached. Change it
    /// live with the `0x7F` control-point opcode — see
    /// [`crimpdeq_core::progressor::TestCommand`].
    pub const STARTUP_WAVEFORM: WaveformConfig = WaveformConfig {
        waveform: crimpdeq_core::sensor::waveform::Waveform::Sine,
        amplitude_kg: 20.0,
        offset_kg: 25.0,
        frequency_hz: 1.0,
        chirp_end_hz: 20.0,
        period_s: 10.0,
        noise_kg: 0.05,
        table: crimpdeq_core::sensor::waveform::DEFAULT_TABLE,
    };

    pub type Sensor<'d> = MockLoadCell<esp_storage::FlashStorage<'d>>;
}

#[cfg(feature = "test-mode")]
pub use mock::{STARTUP_WAVEFORM, Sensor};
