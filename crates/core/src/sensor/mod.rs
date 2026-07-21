//! Load-cell drivers behind a common async trait.
//!
//! The firmware drives whichever sensor is selected through [`LoadCell`], so the
//! measurement loop is written once and is agnostic to the concrete ADC. Drivers
//! that are register-based over a generic bus (I2C/SPI) live here and are
//! mock-bus tested on the host; the bit-banged HX711 stays a firmware-native
//! driver but implements the same trait.

pub mod nau7802;

/// A load-cell ADC the firmware can drive uniformly.
///
/// Calibration (fit, tare, persisted factor, raw→kg) is shared across drivers
/// via [`crate::calibration::Calibration`]; each implementor only has to talk to
/// its own hardware.
#[allow(async_fn_in_trait)]
pub trait LoadCell {
    /// Driver-specific error (bus faults, timeouts, calibration errors).
    type Error: core::fmt::Debug;

    /// Zero the scale by averaging several no-load readings.
    async fn tare(&mut self) -> Result<(), Self::Error>;

    /// Read one calibrated measurement, in kilograms.
    async fn read_calibrated(&mut self) -> Result<f32, Self::Error>;

    /// Collect one averaged raw sample for a calibration point.
    async fn perform_calibration(&mut self) -> Result<f32, Self::Error>;

    /// Fit and persist a calibration factor from `(raw, weight_kg)` points.
    /// Returns `true` if a valid factor was applied.
    fn apply_multi_point_calibration(&mut self, points: &[(f32, f32)]) -> bool;

    /// The calibration factor currently held in memory.
    fn current_calibration_factor(&self) -> f32;

    /// The persisted calibration factor (falls back to the default).
    fn get_calibration_factor(&mut self) -> Result<f32, Self::Error>;

    /// Restore, persist and adopt the default calibration factor.
    fn default_calibration_factor(&mut self) -> Result<(), Self::Error>;

    /// Bring the ADC out of its low-power state.
    async fn power_up(&mut self) -> Result<(), Self::Error>;

    /// Put the ADC into its low-power state before sleep.
    async fn power_down(&mut self) -> Result<(), Self::Error>;
}
