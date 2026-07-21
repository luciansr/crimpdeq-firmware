//! Sensor selection — exactly one `sensor-*` feature picks the load-cell ADC.
//!
//! The measurement loop drives whatever `Sensor` resolves to through the core
//! [`LoadCell`](crimpdeq_core::sensor::LoadCell) trait, so it never mentions a
//! concrete ADC. The default is the bit-banged HX711 (upstream behavior).

// Exactly one sensor must be selected.
#[cfg(not(any(
    feature = "sensor-hx711",
    feature = "sensor-nau7802",
    feature = "sensor-ads1220"
)))]
compile_error!("Select a sensor-* feature (sensor-hx711, sensor-nau7802 or sensor-ads1220)");
#[cfg(any(
    all(feature = "sensor-hx711", feature = "sensor-nau7802"),
    all(feature = "sensor-hx711", feature = "sensor-ads1220"),
    all(feature = "sensor-nau7802", feature = "sensor-ads1220"),
))]
compile_error!("Select exactly one sensor-* feature, not several");

/// Number of samples packed into each BLE weight-measurement packet.
///
/// Faster sample rates pack more samples per packet so the BLE radio wakes less
/// often (fewer notifications = less power). Each packet still fits inside a
/// single ATT notification, so no L2CAP fragmentation is needed.
#[cfg(feature = "ads-rate-1000")]
pub const SAMPLES_PER_PACKET: usize = 22;
#[cfg(all(feature = "nau-rate-320", not(feature = "ads-rate-1000")))]
pub const SAMPLES_PER_PACKET: usize = 20;
#[cfg(not(any(feature = "nau-rate-320", feature = "ads-rate-1000")))]
pub const SAMPLES_PER_PACKET: usize = 5;

/// The selected load-cell driver (HX711 by default).
#[cfg(feature = "sensor-hx711")]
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

#[cfg(feature = "sensor-nau7802")]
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

#[cfg(feature = "sensor-ads1220")]
pub use ads::{CONFIG as ADS_CONFIG, Sensor};
