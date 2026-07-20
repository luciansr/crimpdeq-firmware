//! Load-cell ADC backends.
//!
//! The firmware supports three interchangeable load-cell ADCs. Exactly one is
//! selected at compile time through a Cargo feature because each uses a
//! different peripheral and pin set:
//!
//! | Feature          | ADC     | Interface         |
//! |------------------|---------|-------------------|
//! | `sensor-hx711`   | HX711   | bit-banged 2-wire |
//! | `sensor-nau7802` | NAU7802 | I2C               |
//! | `sensor-ads1220` | ADS1220 | SPI               |
//!
//! All backends implement [`LoadCell`], which the measurement task drives
//! without knowing which sensor is present. [`ActiveLoadCell`] is the concrete
//! type of the selected backend; `main` builds one and hands it to the task.
//!
//! Adding a new sensor is a matter of implementing the small required part of
//! [`LoadCell`] (raw sampling + power control) — the shared taring,
//! calibration and unit-conversion logic comes for free from the default
//! methods and [`crate::calibration`].
use crate::calibration::{CalibrationError, CalibrationStore};

// Exactly one sensor backend must be selected.
#[cfg(not(any(
    feature = "sensor-hx711",
    feature = "sensor-nau7802",
    feature = "sensor-ads1220"
)))]
compile_error!(
    "No sensor backend selected. Enable exactly one of: \
     `sensor-hx711`, `sensor-nau7802` or `sensor-ads1220`."
);

#[cfg(any(
    all(feature = "sensor-hx711", feature = "sensor-nau7802"),
    all(feature = "sensor-hx711", feature = "sensor-ads1220"),
    all(feature = "sensor-nau7802", feature = "sensor-ads1220"),
))]
compile_error!(
    "Multiple sensor backends selected. Enable exactly one of: \
     `sensor-hx711`, `sensor-nau7802` or `sensor-ads1220` \
     (e.g. `--no-default-features --features sensor-nau7802`)."
);

pub mod hx711;

#[cfg(feature = "sensor-nau7802")]
pub mod nau7802;

#[cfg(feature = "sensor-ads1220")]
pub mod ads1220;

/// Concrete type of the load cell selected at compile time.
#[cfg(feature = "sensor-hx711")]
pub type ActiveLoadCell = hx711::Hx711<'static>;

/// Concrete type of the load cell selected at compile time.
#[cfg(feature = "sensor-nau7802")]
pub type ActiveLoadCell = nau7802::Nau7802<esp_hal::i2c::master::I2c<'static, esp_hal::Async>>;

/// Concrete type of the load cell selected at compile time.
#[cfg(feature = "sensor-ads1220")]
pub type ActiveLoadCell = ads1220::Ads1220<
    esp_hal::spi::master::Spi<'static, esp_hal::Async>,
    esp_hal::gpio::Output<'static>,
    esp_hal::gpio::Input<'static>,
>;

/// Number of samples averaged when taring the scale.
pub const TARING_SAMPLES: usize = 16;
/// Number of samples averaged when capturing a calibration point.
pub const CALIBRATION_SAMPLES: usize = 100;

/// Errors that can be produced by any load-cell backend.
#[derive(Debug)]
pub enum SensorError {
    /// The underlying bus (I2C/SPI) reported an error.
    Bus,
    /// Timed out waiting for the ADC to signal a ready conversion.
    NotReadyTimeout,
    /// Sensor initialization or self-calibration failed.
    Init,
    /// A calibration read/write error.
    Calibration(CalibrationError),
}

impl From<CalibrationError> for SensorError {
    fn from(error: CalibrationError) -> Self {
        SensorError::Calibration(error)
    }
}

/// A load-cell ADC that streams calibrated weight readings.
///
/// A backend only has to provide the sensor-specific pieces — access to its
/// [`CalibrationStore`], the tare offset accessors, a single raw sample, and
/// power control. Taring, calibrated reads and calibration-point capture are
/// provided here so every backend behaves identically.
#[allow(async_fn_in_trait)]
pub trait LoadCell {
    /// Shared calibration store owned by the backend.
    fn calibration(&self) -> &CalibrationStore;
    /// Mutable access to the shared calibration store.
    fn calibration_mut(&mut self) -> &mut CalibrationStore;
    /// Current tare offset, in raw ADC counts.
    fn tare_value(&self) -> i32;
    /// Set the tare offset, in raw ADC counts.
    fn set_tare_value(&mut self, value: i32);

    /// Read a single raw, sign-extended sample, waiting for data-ready.
    ///
    /// The value must not have the tare offset applied.
    async fn read_raw_sample(&mut self) -> Result<i32, SensorError>;

    /// Put the ADC into its lowest-power state.
    async fn power_down(&mut self) -> Result<(), SensorError>;
    /// Bring the ADC back from its low-power state.
    async fn power_up(&mut self) -> Result<(), SensorError>;

    /// Average `num_samples` raw readings.
    async fn take_samples(&mut self, num_samples: usize) -> Result<f32, SensorError> {
        let mut total = 0.0f32;
        for _ in 0..num_samples {
            total += self.read_raw_sample().await? as f32;
        }
        Ok(total / num_samples as f32)
    }

    /// Zero the scale by averaging several readings into the tare offset.
    async fn tare(&mut self) -> Result<(), SensorError> {
        let average = self.take_samples(TARING_SAMPLES).await?;
        self.set_tare_value(average as i32);
        Ok(())
    }

    /// Read a calibrated weight, in kilograms.
    async fn read_calibrated(&mut self) -> Result<f32, SensorError> {
        let raw = self.read_raw_sample().await?;
        let raw_tared = raw - self.tare_value();
        Ok(self.calibration().calibrated(raw_tared))
    }

    /// Capture a calibration point: the averaged raw value under a known load.
    async fn perform_calibration(&mut self) -> Result<f32, SensorError> {
        self.take_samples(CALIBRATION_SAMPLES).await
    }

    /// Fit and apply calibration from `(raw_value, weight_kg)` reference points.
    fn apply_multi_point_calibration(&mut self, points: &[(f32, f32)]) -> bool {
        self.calibration_mut().apply_multi_point(points)
    }

    /// Restore and persist the factory default calibration factor.
    fn default_calibration_factor(&mut self) -> Result<(), SensorError> {
        self.calibration_mut().reset_to_default()?;
        Ok(())
    }

    /// The currently active calibration factor.
    fn current_calibration_factor(&self) -> f32 {
        self.calibration().factor()
    }

    /// Return the persisted calibration factor, or the default when none.
    fn get_calibration_factor(&mut self) -> Result<f32, SensorError> {
        Ok(self.calibration_mut().stored_or_default()?)
    }
}
