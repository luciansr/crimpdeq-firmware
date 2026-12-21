//! Which converter this build talks to, and how it is composed.
//!
//! The board brings up a *bus* — I2C at D4/D5, SPI at D8/D9/D10, two GPIOs at
//! D2/D3 — and stops there, because a bus is wiring and a driver is not. I2C,
//! SPI and the HX711's two-wire clocking are protocols any controller can
//! speak; that an NAU7802 is the thing answering on this one is an application
//! fact, and this is where it is stated.
//!
//! Three things live here that could not live anywhere else:
//!
//! - **The register configuration** (`CONFIG`): gain and output data rate. It
//!   is a build-time choice, and the binary is what declares and forwards the
//!   `sensor-*` and `*-rate-*` features that make it.
//! - **`SENSOR_NAME`**, handed to the board so startup can say what it is
//!   driving. A mocked build and a real one are otherwise indistinguishable in
//!   a capture, and mistaking one for the other is how synthetic numbers get
//!   believed.
//! - **`type Sensor`**, which has to stay concrete *somewhere*:
//!   `#[embassy_executor::task]` needs a concrete type, async trait methods are
//!   not object-safe, and there is no allocator to box one with.
//!
//! Nothing here names a peripheral. The bus types come from
//! [`crate::board::bus`], which is what lets an alias be spelled without the
//! binary knowing that "I2C on this controller" means `Twim`.

use crate::board::{bus, rates};

// ---------------------------------------------------------------------------
// What this build is driving, for the startup banner.
// ---------------------------------------------------------------------------

/// Which converter this build talks to.
#[cfg(feature = "test-mode")]
pub const SENSOR_NAME: &str = "MOCK (test-mode)";
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub const SENSOR_NAME: &str = "HX711";
#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
pub const SENSOR_NAME: &str = "NAU7802";
#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub const SENSOR_NAME: &str = "ADS1220";

/// How long this converter runs with nothing to read before it is powered down.
///
/// Only the ADS1220, for now. Resting needs a driver whose first reading after
/// `power_up` is good, and the other two are not there: an HX711 comes back at
/// gain 128 whatever it was using before, so its first conversion would be
/// scaled wrong, and the NAU7802 is not given time for its analog supply to
/// settle. Thirty seconds is long enough not to interrupt a set.
#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub const REST_AFTER_MS: Option<u32> = Some(30_000);
#[cfg(any(not(feature = "sensor-ads1220"), feature = "test-mode"))]
pub const REST_AFTER_MS: Option<u32> = None;

// ---------------------------------------------------------------------------
// HX711 — bit-banged over two GPIOs.
// ---------------------------------------------------------------------------

#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
mod hx711 {
    use crimpdeq_core::sensor::hx711::Hx711;

    use super::{bus, rates};

    /// The driver, resolved over this board's two GPIOs.
    pub type Sensor = Hx711<bus::DataPin, bus::ClockPin, bus::Delay, bus::Storage>;

    /// Compose the driver onto the bus the board brought up.
    pub async fn build(bus: bus::SensorBus) -> Sensor {
        Hx711::new(
            bus.data,
            bus.clock,
            bus.delay,
            bus.storage,
            super::bus::SECTOR_SIZE,
        )
        .expect("HX711 initialization failed")
    }

    /// The HX711 is free-running at its nominal 80 SPS and has no rate register,
    /// so the board's number is the only one there is. Asserted anyway, so that
    /// a future rate-selectable part cannot inherit this line silently.
    const _: () = assert!(
        rates::ADC_RATE_HZ == 80,
        "the HX711 free-runs at 80 SPS; `rates::ADC_RATE_HZ` disagrees"
    );
}

// ---------------------------------------------------------------------------
// NAU7802 — I2C.
// ---------------------------------------------------------------------------

#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
mod nau7802 {
    use crimpdeq_core::sensor::nau7802::{Config, DEFAULT_ADDRESS, Gain, Nau7802, SampleRate};

    use super::{bus, rates};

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

    /// The driver, resolved over this board's I2C bus.
    pub type Sensor = Nau7802<bus::I2c, bus::Delay, bus::Storage>;

    /// Compose the driver onto the bus the board brought up.
    pub async fn build(bus: bus::SensorBus) -> Sensor {
        Nau7802::new(
            bus.i2c,
            bus.delay,
            DEFAULT_ADDRESS,
            CONFIG,
            bus.storage,
            bus::SECTOR_SIZE,
        )
        .await
        .expect("NAU7802 initialization failed")
    }

    /// The rate the board resamples against and the rate the driver actually
    /// programs must be the same number.
    ///
    /// `rates::ADC_RATE_HZ` used to *be* `CONFIG.rate.samples_per_second()`,
    /// which made agreement automatic — and coupled the board to a driver it
    /// has no business naming. The coupling moved here rather than going away:
    /// this is the one place both are visible, and a mismatch would resample by
    /// the wrong ratio and stamp every timestamp wrong with nothing failing.
    const _: () = assert!(
        CONFIG.rate.samples_per_second() == rates::ADC_RATE_HZ,
        "the NAU7802 rate feature and `rates::ADC_RATE_HZ` disagree"
    );
}

// ---------------------------------------------------------------------------
// ADS1220 — SPI, ratiometric.
// ---------------------------------------------------------------------------

#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
mod ads1220 {
    use crimpdeq_core::sensor::ads1220::{Ads1220, Config, Gain, SampleRate};

    use super::{bus, rates};

    #[cfg(feature = "ads-rate-1000")]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps1000,
    };
    /// The quiet one, and the only turbo-mode entry here.
    #[cfg(all(feature = "ads-rate-350", not(feature = "ads-rate-1000")))]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps350Turbo,
    };
    #[cfg(all(
        feature = "ads-rate-330",
        not(any(feature = "ads-rate-350", feature = "ads-rate-1000"))
    ))]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps330,
    };
    #[cfg(not(any(
        feature = "ads-rate-330",
        feature = "ads-rate-350",
        feature = "ads-rate-1000"
    )))]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps90,
    };

    /// The driver, resolved over this board's SPI bus and data-ready pin.
    pub type Sensor = Ads1220<bus::Spi, bus::Drdy, bus::Delay, bus::Storage>;

    /// Compose the driver onto the bus the board brought up.
    pub async fn build(bus: bus::SensorBus) -> Sensor {
        Ads1220::new(
            bus.spi,
            bus.drdy,
            bus.delay,
            CONFIG,
            bus.storage,
            bus::SECTOR_SIZE,
        )
        .await
        .expect("ADS1220 initialization failed")
    }

    /// See the NAU7802 assertion: same reason, same failure if it ever drifts.
    const _: () = assert!(
        CONFIG.rate.samples_per_second() == rates::ADC_RATE_HZ,
        "the ADS1220 rate feature and `rates::ADC_RATE_HZ` disagree"
    );
}

// ---------------------------------------------------------------------------
// Test mode — a synthetic cell, paced by the board's clock.
// ---------------------------------------------------------------------------

#[cfg(feature = "test-mode")]
mod mock {
    use crimpdeq_core::sensor::{
        mock::MockLoadCell,
        paced::Paced,
        waveform::{DEFAULT_TABLE, Waveform, WaveformConfig},
    };

    use super::{bus, rates};

    /// The waveform the device starts up generating.
    ///
    /// A hangboard repeater: `peak = offset + amplitude` = 45 kg over a 10 s
    /// cycle, which is 0.4 s of pull, a 6.6 s hold with 9 Hz tremor and a
    /// fatigue sag, a 1 s release, then 2 s of rest — the 7-on/3-off shape the
    /// device exists to measure.
    ///
    /// It replaced a slow sine, which exercised the dynamic range but was a poor
    /// default for the thing most people do first: open an app and look. A sine
    /// spends half its time below the tare point, so a freshly booted board
    /// plots a curve swinging negative, which reads as broken. A repeater rests
    /// at zero and pulls positive, so the trace looks like what an app is built
    /// to show, and it exercises the rise rate the peak-RFD path measures.
    ///
    /// Change it live with the `0x7F` control-point opcode — see
    /// [`crimpdeq_core::progressor::TestCommand`].
    pub const STARTUP_WAVEFORM: WaveformConfig = WaveformConfig {
        waveform: Waveform::Hangboard,
        amplitude_kg: 20.0,
        offset_kg: 25.0,
        frequency_hz: 1.0,
        chirp_end_hz: 20.0,
        period_s: 10.0,
        noise_kg: 0.05,
        table: DEFAULT_TABLE,
    };

    /// The synthetic cell, paced so that it behaves like a real converter.
    ///
    /// Pacing is not optional. The measurement loop has no timer of its own: it
    /// relies on `read_raw` blocking until the ADC has a conversion ready, which
    /// is what every real driver does and what paces the loop at
    /// [`rates::ADC_RATE_HZ`]. Used bare, the mock returns instantly and turns
    /// that loop into an `await`-free spin that starves every other task. See
    /// [`crimpdeq_core::sensor::paced`] for the full account and the tests.
    pub type Sensor = Paced<MockLoadCell<bus::Storage>, bus::TimerPacer>;

    /// Compose the synthetic cell onto the clock the board brought up.
    pub async fn build(bus: bus::SensorBus) -> Sensor {
        Paced::new(
            MockLoadCell::new(
                STARTUP_WAVEFORM,
                rates::ADC_RATE_HZ,
                bus.storage,
                bus::SECTOR_SIZE,
            ),
            bus.pacer,
        )
    }
}

#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub use ads1220::{Sensor, build};
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub use hx711::{Sensor, build};
#[cfg(feature = "test-mode")]
pub use mock::{Sensor, build};
#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
pub use nau7802::{Sensor, build};

/// Whatever was selected has to be drivable by the measurement loop.
///
/// The loop's bound is `crimpdeq_core::sensor::Sensor`, which in a test-mode
/// build additionally requires `Configurable` — so this line is what stops a
/// real driver ever being paired with the vendor test opcode, and it fails here
/// rather than inside a monomorphised task shim.
const fn _selected_sensor_satisfies_the_loop<S: crimpdeq_core::sensor::Sensor>() {}
const _: () = _selected_sensor_satisfies_the_loop::<Sensor>();
