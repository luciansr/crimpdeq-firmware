//! What a load cell is attached *to* on this controller.
//!
//! A board legitimately knows "there is a device on I2C at D4/D5, and here is a
//! store to persist its calibration in". It does not know that the device is an
//! NAU7802. I2C, SPI and the HX711's two-wire clocking are **protocols** — any
//! controller can speak them — so the driver that speaks one is application
//! code, composed in the binary from what this module hands up.
//!
//! What is genuinely wiring, and therefore stays here, is the `#[cfg]` deciding
//! *which bus to bring up*: an I2C part, an SPI part and a part clocked over two
//! GPIOs are physically different boards, not a runtime choice.
//!
//! [`crates/layering`]'s `no_board_crate_names_a_driver` is what keeps this
//! inversion from quietly reverting.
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
     --features board-xiao-nrf52840,test-mode"
);

// At most one NAU7802 rate; the default is 80 SPS. The rate is *wiring* in the
// sense that matters here — it is a build configuration this crate declares —
// but which register value expresses it belongs to the driver, so only the
// resulting number appears in `crate::rates`.
#[cfg(all(feature = "nau-rate-80", feature = "nau-rate-320"))]
compile_error!("Select at most one NAU7802 rate (nau-rate-80 or nau-rate-320)");
#[cfg(any(
    all(feature = "ads-rate-90", feature = "ads-rate-330"),
    all(feature = "ads-rate-90", feature = "ads-rate-350"),
    all(feature = "ads-rate-90", feature = "ads-rate-1000"),
    all(feature = "ads-rate-330", feature = "ads-rate-350"),
    all(feature = "ads-rate-330", feature = "ads-rate-1000"),
    all(feature = "ads-rate-350", feature = "ads-rate-1000"),
))]
compile_error!(
    "Select at most one ADS1220 rate (ads-rate-90, ads-rate-330, ads-rate-350 or \
     ads-rate-1000). Note ads-rate-350 is turbo mode and the rest are normal mode, \
     so they are not interchangeable register values."
);

/// The delay a driver on this board blocks on.
pub type Delay = embassy_time::Delay;

/// The calibration store a driver on this board persists to.
pub type Storage = crate::storage::FlashStorage;

/// Bytes reserved for the calibration blob, i.e. one erase page.
pub const SECTOR_SIZE: u32 = Storage::SECTOR_SIZE;

// ---------------------------------------------------------------------------
// Two GPIOs, clocked by whatever driver speaks that protocol (D3 clock, D2 data).
// ---------------------------------------------------------------------------

/// The data line, driven by the converter and sampled by the driver.
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub type DataPin = embassy_nrf::gpio::Input<'static>;
/// The clock line, driven by the driver.
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub type ClockPin = embassy_nrf::gpio::Output<'static>;

/// A converter clocked over two GPIOs, plus the store its calibration lives in.
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub struct SensorBus {
    /// Data in, from the converter.
    pub data: DataPin,
    /// Clock out, to the converter.
    pub clock: ClockPin,
    /// A blocking delay, for the driver's bit timing.
    pub delay: Delay,
    /// Where a fitted calibration is persisted.
    pub storage: Storage,
}

// ---------------------------------------------------------------------------
// I2C (D4 SDA, D5 SCL).
// ---------------------------------------------------------------------------

/// The I2C bus, as an `embedded-hal` master.
#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
pub type I2c = embassy_nrf::twim::Twim<'static>;

/// A converter on I2C, plus the store its calibration lives in.
#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
pub struct SensorBus {
    /// The bus the converter answers on.
    pub i2c: I2c,
    /// A blocking delay, for the driver's settling waits.
    pub delay: Delay,
    /// Where a fitted calibration is persisted.
    pub storage: Storage,
}

// ---------------------------------------------------------------------------
// SPI (D8 SCK, D9 MISO, D10 MOSI, D2 CS) with a data-ready input on D3.
// ---------------------------------------------------------------------------

/// The SPI bus with its software chip-select, as an `embedded-hal` device.
#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub type Spi = embedded_hal_bus::spi::ExclusiveDevice<
    embassy_nrf::spim::Spim<'static>,
    embassy_nrf::gpio::Output<'static>,
    Delay,
>;
/// The converter's data-ready line, as an interrupt-backed wait.
///
/// A [`Drdy`] rather than a bare `Input` because polling a level is the wrong
/// tool on a controller that has GPIOTE. At 350 SPS a 50 us poll is twenty timer
/// wakeups per sample; at 1000 SPS it is twenty thousand a second, all of them
/// to notice an edge the hardware could have delivered. `crimpdeq-core` keeps
/// the portable polling implementation for its host tests.
#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub struct Drdy {
    pin: embassy_nrf::gpio::Input<'static>,
}

#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
impl Drdy {
    /// Wrap the converter's active-low ready pin.
    pub fn new(pin: embassy_nrf::gpio::Input<'static>) -> Self {
        Self { pin }
    }
}

#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
impl crimpdeq_core::sensor::ready::DataReady for Drdy {
    /// GPIOTE waits are infallible, so there is no error to report.
    type Error = core::convert::Infallible;

    async fn wait_ready(&mut self, attempts: usize) -> Result<bool, Self::Error> {
        // Level first, edge second. A conversion completed while the caller was
        // busy has already pulled DRDY low, and an edge wait would then block
        // until the *next* one — losing a sample per late poll, silently,
        // because counter-derived timestamps stay perfectly spaced through it.
        if self.pin.is_low() {
            return Ok(true);
        }

        // Bounded, so a converter that is absent or unpowered reports a timeout
        // instead of parking the measurement task forever. Each attempt is one
        // conversion period at the slowest rate offered.
        let budget = embassy_time::Duration::from_micros(
            crimpdeq_core::sensor::ready::POLL_INTERVAL_US as u64 * attempts as u64,
        );
        Ok(embassy_time::with_timeout(budget, self.pin.wait_for_low())
            .await
            .is_ok())
    }
}

/// A converter on SPI with a data-ready pin, plus its calibration store.
#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub struct SensorBus {
    /// The bus the converter answers on.
    pub spi: Spi,
    /// Asserted low by the converter when a conversion is ready.
    pub drdy: Drdy,
    /// A blocking delay, for the driver's reset and poll waits.
    pub delay: Delay,
    /// Where a fitted calibration is persisted.
    pub storage: Storage,
}

// ---------------------------------------------------------------------------
// No bus at all: test mode's synthetic cell, which needs a clock instead.
// ---------------------------------------------------------------------------

#[cfg(feature = "test-mode")]
mod mock {
    use crimpdeq_core::sensor::paced::{Pacer, Schedule};
    use embassy_time::{Instant, Timer};

    /// Paces a synthetic cell from the embassy timer.
    ///
    /// This is the half of the pacing that needs a clock, which is why it lives
    /// here — `crates/core` is deliberately clock-free, and holds the `Paced`
    /// wrapper, the [`Schedule`] arithmetic and the host tests for both.
    ///
    /// Deliberately **not** an embassy `Ticker`. A `Ticker` advances its
    /// deadline by one period per tick and never skips, so the ticks that came
    /// due while a run was stopped were all still owed and got read back to back
    /// at the start of the next run. [`Schedule`] documents the measurements.
    pub struct TimerPacer(Schedule);

    impl TimerPacer {
        /// A pacer ticking at `rate_hz`, starting now.
        pub fn at_rate(rate_hz: u32) -> Self {
            Self(Schedule::new(rate_hz, Instant::now().as_micros()))
        }
    }

    impl Pacer for TimerPacer {
        /// The deadline is always in the future, so this always suspends.
        async fn wait_next(&mut self) {
            let deadline = self.0.next_deadline(Instant::now().as_micros());
            Timer::at(Instant::from_micros(deadline)).await;
        }

        fn reset(&mut self) {
            self.0.reset(Instant::now().as_micros());
        }
    }
}

#[cfg(feature = "test-mode")]
pub use mock::TimerPacer;

/// No converter at all: a clock to pace a synthetic one, and the real store.
///
/// The store is deliberately the real flash page rather than a stub, so tare and
/// calibration commands in test mode drive exactly the path a production build
/// drives.
#[cfg(feature = "test-mode")]
pub struct SensorBus {
    /// Supplies the suspension point a real converter's ready signal would.
    pub pacer: TimerPacer,
    /// Where a fitted calibration is persisted.
    pub storage: Storage,
}
