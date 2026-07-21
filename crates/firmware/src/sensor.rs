//! Sensor selection — exactly one `sensor-*` feature picks the load-cell ADC.
//!
//! The measurement loop drives whatever `Sensor` resolves to through the core
//! [`LoadCell`](crimpdeq_core::sensor::LoadCell) trait, so it never mentions a
//! concrete ADC. The default is the bit-banged HX711 (upstream behavior).

// Exactly one sensor must be selected.
#[cfg(all(feature = "sensor-hx711", feature = "sensor-nau7802"))]
compile_error!("Select exactly one sensor-* feature (sensor-hx711 or sensor-nau7802), not both");
#[cfg(not(any(feature = "sensor-hx711", feature = "sensor-nau7802")))]
compile_error!("Select a sensor-* feature (sensor-hx711 or sensor-nau7802)");

/// Number of samples packed into each BLE weight-measurement packet.
///
/// Faster sample rates pack more samples per packet so the BLE radio wakes less
/// often (fewer notifications = less power). Each packet still fits inside a
/// single ATT notification, so no L2CAP fragmentation is needed.
#[cfg(feature = "nau-rate-320")]
pub const SAMPLES_PER_PACKET: usize = 20;
#[cfg(not(feature = "nau-rate-320"))]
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
