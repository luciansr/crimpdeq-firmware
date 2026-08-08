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
     --features board-xiao-nrf52840,test-mode"
);

/// Number of samples packed into each BLE weight-measurement packet.
///
/// Re-exported from [`crate::rates`], where it is derived from the **report**
/// rate rather than the ADC rate.
pub use crate::rates::SAMPLES_PER_PACKET;

/// Which converter this build talks to, for startup logs.
///
/// A mocked build and a real one are otherwise indistinguishable in a capture,
/// and mistaking one for the other is how synthetic numbers get believed.
#[cfg(feature = "test-mode")]
pub const SENSOR_NAME: &str = "MOCK (test-mode)";
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub const SENSOR_NAME: &str = "HX711";
#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
pub const SENSOR_NAME: &str = "NAU7802";
#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub const SENSOR_NAME: &str = "ADS1220";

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

    // embassy-nrf 0.11 moved the peripheral instance off the bus type and onto
    // its constructor, so `Twim` carries only a lifetime now.
    pub type Sensor<'d> =
        Nau7802<embassy_nrf::twim::Twim<'d>, embassy_time::Delay, crate::storage::FlashStorage>;
}

#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
pub use nau::{CONFIG as NAU_CONFIG, Sensor};

#[cfg(feature = "sensor-ads1220")]
mod ads {
    // At most one rate; default to 90 SPS when none is given.
    #[cfg(any(
        all(feature = "ads-rate-90", feature = "ads-rate-330"),
        all(feature = "ads-rate-90", feature = "ads-rate-1000"),
        all(feature = "ads-rate-330", feature = "ads-rate-1000"),
    ))]
    compile_error!("Select at most one ADS1220 rate (ads-rate-90, ads-rate-330 or ads-rate-1000)");

    use crimpdeq_core::sensor::ads1220::{Ads1220, Config, Gain, SampleRate};
    use embassy_nrf::{
        gpio::{Input, Output},
        spim::Spim,
    };
    use embedded_hal_bus::spi::ExclusiveDevice;

    #[cfg(feature = "ads-rate-1000")]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps1000,
    };
    #[cfg(feature = "ads-rate-330")]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps330,
    };
    #[cfg(not(any(feature = "ads-rate-330", feature = "ads-rate-1000")))]
    pub const CONFIG: Config = Config {
        gain: Gain::X128,
        rate: SampleRate::Sps90,
    };

    /// SPI bus + software chip-select wrapped as an `embedded-hal` SPI device.
    ///
    /// `Spim` carries only a lifetime since embassy-nrf 0.11; the peripheral
    /// instance is a parameter of its constructor instead.
    pub type SpiDev<'d> = ExclusiveDevice<Spim<'d>, Output<'d>, embassy_time::Delay>;

    pub type Sensor<'d> =
        Ads1220<SpiDev<'d>, Input<'d>, embassy_time::Delay, crate::storage::FlashStorage>;
}

#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub use ads::{CONFIG as ADS_CONFIG, Sensor};

/// The synthetic load cell used by test mode.
#[cfg(feature = "test-mode")]
mod mock {
    use crimpdeq_core::sensor::{
        LoadCell,
        mock::MockLoadCell,
        paced::{Paced, Pacer, Schedule},
        waveform::WaveformConfig,
    };
    use embassy_time::{Instant, Timer};

    use crate::rates::ADC_RATE_HZ;

    /// The waveform the device starts up generating.
    ///
    /// A hangboard repeater: `peak = offset + amplitude` = 45 kg over a 10 s
    /// cycle, which is 0.4 s of pull, a 6.6 s hold with 9 Hz tremor and a fatigue
    /// sag, a 1 s release, then 2 s of rest — the 7-on/3-off shape the device
    /// exists to measure.
    ///
    /// It replaced a slow sine, which exercised the dynamic range but was a poor
    /// default for the thing most people do first: open an app and look. A sine
    /// spends half its time below the tare point, so a freshly booted board plots
    /// a curve swinging negative, which reads as broken. A repeater rests at zero
    /// and pulls positive, so the trace looks like what an app is built to show,
    /// and it exercises the rise rate the peak-RFD path measures.
    ///
    /// Change it live with the `0x7F` control-point opcode — see
    /// [`crimpdeq_core::progressor::TestCommand`].
    pub const STARTUP_WAVEFORM: WaveformConfig = WaveformConfig {
        waveform: crimpdeq_core::sensor::waveform::Waveform::Hangboard,
        amplitude_kg: 20.0,
        offset_kg: 25.0,
        frequency_hz: 1.0,
        chirp_end_hz: 20.0,
        period_s: 10.0,
        noise_kg: 0.05,
        table: crimpdeq_core::sensor::waveform::DEFAULT_TABLE,
    };

    /// Paces the mock from the embassy timer at the acquisition rate.
    ///
    /// This is the half of the pacing that needs a clock, which is why it lives
    /// here — `crates/core` is deliberately clock-free, and holds the [`Paced`]
    /// wrapper, the [`Schedule`] arithmetic and the host tests for both.
    ///
    /// Deliberately **not** an embassy `Ticker`. A `Ticker` advances its
    /// deadline by one period per tick and never skips, so the ticks that came
    /// due while a run was stopped were all still owed and got read back to back
    /// at the start of the next run. [`Schedule`] documents the measurements.
    pub struct TimerPacer(Schedule);

    impl TimerPacer {
        /// A pacer ticking at the compile-time acquisition rate.
        pub fn at_adc_rate() -> Self {
            Self(Schedule::new(ADC_RATE_HZ, Instant::now().as_micros()))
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

    /// The synthetic load cell, paced so that it behaves like a real converter.
    ///
    /// Wrapping is not optional. The measurement loop has no timer of its own:
    /// it relies on `read_raw` blocking until the ADC has a conversion ready,
    /// which is what every real driver does and what paces the loop at
    /// [`ADC_RATE_HZ`]. Used bare, the mock returns instantly and turns that loop
    /// into an `await`-free spin that starves every other task. See
    /// [`crimpdeq_core::sensor::paced`] for the full account and the tests.
    pub struct MockSensor<'d>(
        Paced<MockLoadCell<crate::storage::FlashStorage>, TimerPacer>,
        core::marker::PhantomData<&'d ()>,
    );

    impl<'d> MockSensor<'d> {
        /// Wrap a mock, pacing it at the compile-time acquisition rate.
        pub fn new(inner: MockLoadCell<crate::storage::FlashStorage>) -> Self {
            Self(
                Paced::new(inner, TimerPacer::at_adc_rate()),
                core::marker::PhantomData,
            )
        }

        /// The waveform currently being generated.
        pub fn config(&self) -> &WaveformConfig {
            self.0.inner().config()
        }

        /// Replace the waveform being generated.
        pub fn set_config(&mut self, config: WaveformConfig) {
            self.0.inner_mut().set_config(config);
        }
    }

    /// The waveform, reachable through the port the measurement loop uses.
    ///
    /// The inherent methods above stay for local callers; this is what satisfies
    /// `crimpdeq_core::sensor::Sensor`, whose test-mode bound is what stops a
    /// real driver ever being paired with the vendor test opcode.
    impl crimpdeq_core::sensor::Configurable for MockSensor<'_> {
        fn config(&self) -> &WaveformConfig {
            MockSensor::config(self)
        }

        fn set_config(&mut self, config: WaveformConfig) {
            MockSensor::set_config(self, config)
        }
    }

    impl LoadCell for MockSensor<'_> {
        type Error = <MockLoadCell<crate::storage::FlashStorage> as LoadCell>::Error;

        async fn read_raw(&mut self) -> Result<i32, Self::Error> {
            self.0.read_raw().await
        }

        /// Resynchronise the pacer and restart the waveform, via [`Paced`].
        fn start_run(&mut self) {
            self.0.start_run();
        }

        fn to_kg(&self, raw: i32) -> f32 {
            self.0.to_kg(raw)
        }

        async fn tare(&mut self) -> Result<(), Self::Error> {
            self.0.tare().await
        }

        async fn perform_calibration(&mut self) -> Result<f32, Self::Error> {
            self.0.perform_calibration().await
        }

        fn apply_multi_point_calibration(&mut self, points: &[(f32, f32)]) -> bool {
            self.0.apply_multi_point_calibration(points)
        }

        fn current_calibration_factor(&self) -> f32 {
            self.0.current_calibration_factor()
        }

        fn get_calibration_factor(&mut self) -> Result<f32, Self::Error> {
            self.0.get_calibration_factor()
        }

        fn default_calibration_factor(&mut self) -> Result<(), Self::Error> {
            self.0.default_calibration_factor()
        }

        async fn power_up(&mut self) -> Result<(), Self::Error> {
            self.0.power_up().await
        }

        async fn power_down(&mut self) -> Result<(), Self::Error> {
            self.0.power_down().await
        }
    }

    pub type Sensor<'d> = MockSensor<'d>;
}

#[cfg(feature = "test-mode")]
pub use mock::{STARTUP_WAVEFORM, Sensor};
