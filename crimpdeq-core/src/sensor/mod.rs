//! Load-cell ADC drivers and the [`LoadCell`] abstraction.
//!
//! Drivers are generic over the `embedded-hal(-async)` bus/pin/delay traits, so
//! the firmware plugs in esp-hal types while tests plug in mocks. A backend only
//! implements the sensor-specific pieces (calibration-store access, tare-offset
//! accessors, a single raw sample and power control); taring, calibrated reads,
//! calibration capture and unit conversion come from the trait's default methods
//! and [`crate::calibration`].
use embedded_storage::Storage;

use crate::calibration::{CalibrationError, CalibrationStore};

pub mod hx711;

/// Number of samples averaged when taring the scale.
pub const TARING_SAMPLES: usize = 16;
/// Number of samples averaged when capturing a calibration point.
pub const CALIBRATION_SAMPLES: usize = 100;

/// Errors that can be produced by any load-cell backend.
#[derive(Debug, PartialEq, Eq)]
pub enum SensorError {
    /// The underlying bus/pin reported an error.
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

/// A load-cell ADC that yields calibrated weight readings.
#[allow(async_fn_in_trait)]
pub trait LoadCell {
    /// Backing storage type for the calibration factor.
    type Storage: Storage;

    /// Shared calibration store owned by the backend.
    fn calibration(&self) -> &CalibrationStore<Self::Storage>;
    /// Mutable access to the shared calibration store.
    fn calibration_mut(&mut self) -> &mut CalibrationStore<Self::Storage>;
    /// Current tare offset, in raw ADC counts.
    fn tare_value(&self) -> i32;
    /// Set the tare offset, in raw ADC counts.
    fn set_tare_value(&mut self, value: i32);

    /// Read one raw, sign-extended sample, waiting for data-ready.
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
