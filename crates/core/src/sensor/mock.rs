//! A synthetic load cell for the firmware's test mode.
//!
//! Implements the same [`LoadCell`] trait as the real drivers and routes
//! everything through the same flash-backed [`Calibration`], so tare and
//! calibration commands exercise the production code path rather than a
//! parallel one. There is no bus and no hardware, so it is fully host-testable.
//!
//! The generator produces **kilograms**, which this module converts *back* into
//! raw ADC counts through the inverse of the calibration. That is deliberate:
//! the firmware then decimates raw counts and converts to kilograms exactly as
//! it does for a real sensor, so the mock validates the whole
//! acquisition → resample → report chain instead of short-circuiting it.

use embedded_storage::Storage;

use super::LoadCell;
use crate::{
    calibration::{Calibration, CalibrationError},
    sensor::waveform::{WaveformConfig, WaveformGenerator},
};

/// Raw counts reported when the calibration factor cannot be inverted.
const UNINVERTIBLE_RAW: i32 = 0;

/// Number of samples averaged for a tare, matching the real drivers.
const TARING_SAMPLES: usize = 16;
/// Number of samples averaged for a calibration point, matching the real drivers.
const CALIBRATION_SAMPLES: usize = 100;

/// Errors the mock can report.
///
/// It has no bus to fail on, so the only failure mode is the shared calibration
/// store — which is a real flash on device and therefore really can fail.
#[derive(Debug)]
pub enum MockError {
    /// A calibration store (flash) error.
    Calibration(CalibrationError),
}

impl From<CalibrationError> for MockError {
    fn from(error: CalibrationError) -> Self {
        MockError::Calibration(error)
    }
}

/// A load cell that synthesises its readings from a [`WaveformGenerator`].
pub struct MockLoadCell<S> {
    generator: WaveformGenerator,
    calibration: Calibration<S>,
}

impl<S: Storage> MockLoadCell<S> {
    /// Create a mock producing `config` at `sample_rate_hz`, backed by `storage`
    /// for its calibration blob.
    pub fn new(config: WaveformConfig, sample_rate_hz: u32, storage: S, sector_size: u32) -> Self {
        Self {
            generator: WaveformGenerator::new(config, sample_rate_hz),
            calibration: Calibration::new(
                storage,
                sector_size,
                crate::calibration::DEFAULT_CALIBRATION_FACTOR,
            ),
        }
    }

    /// The waveform currently being generated.
    pub fn config(&self) -> &WaveformConfig {
        self.generator.config()
    }

    /// Switch to a different waveform, restarting its phase.
    pub fn set_config(&mut self, config: WaveformConfig) {
        self.generator.set_config(config);
    }

    /// Restart the waveform phase without changing the configuration.
    pub fn restart(&mut self) {
        self.generator.restart();
    }

    /// The simulated ADC acquisition rate.
    pub const fn sample_rate_hz(&self) -> u32 {
        self.generator.sample_rate_hz()
    }

    /// Convert kilograms into the raw count that would produce them.
    ///
    /// The inverse of the scaling half of [`Calibration::to_kg`], which computes
    /// `(raw - tare) * factor / 1000`. The tare is deliberately **not** applied
    /// here: a real ADC's raw output does not move when the firmware re-zeroes
    /// itself, because the tare is a software offset subtracted downstream. Only
    /// the calibration factor participates, which is what makes a factor change
    /// visibly rescale the counts the mock emits.
    fn kg_to_raw(&self, kilograms: f32) -> i32 {
        let factor = self.calibration.factor();
        if !factor.is_finite() || factor == 0.0 {
            return UNINVERTIBLE_RAW;
        }
        let counts = kilograms * 1000.0 / factor;
        if !counts.is_finite() {
            return UNINVERTIBLE_RAW;
        }
        // Clamp to the 24-bit range a real ADC in this firmware would report.
        counts.clamp(-8_388_608.0, 8_388_607.0) as i32
    }

    /// Generate one raw sample, advancing the waveform by one ADC period.
    fn next_raw(&mut self) -> i32 {
        let kilograms = self.generator.next_kg();
        self.kg_to_raw(kilograms)
    }

    fn average_raw(&mut self, samples: usize) -> f32 {
        let mut total = 0.0f32;
        for _ in 0..samples {
            total += self.next_raw() as f32;
        }
        total / samples as f32
    }
}

impl<S: Storage> crate::sensor::Configurable for MockLoadCell<S> {
    fn config(&self) -> &WaveformConfig {
        MockLoadCell::config(self)
    }

    fn set_config(&mut self, config: WaveformConfig) {
        MockLoadCell::set_config(self, config)
    }
}

impl<S: Storage> LoadCell for MockLoadCell<S> {
    type Error = MockError;

    async fn read_raw(&mut self) -> Result<i32, Self::Error> {
        Ok(self.next_raw())
    }

    /// Begin the waveform at the top of its cycle.
    ///
    /// Joining a free-running generator means a run can open halfway up a
    /// plateau — different every time, and nothing like a pull.
    fn start_run(&mut self) {
        self.restart();
    }

    fn to_kg(&self, raw: i32) -> f32 {
        self.calibration.to_kg(raw)
    }

    async fn tare(&mut self) -> Result<(), Self::Error> {
        // Same shape as the real drivers: average untared raw counts and adopt
        // the mean as the new zero.
        let average = self.average_raw(TARING_SAMPLES);
        self.calibration.set_tare(average as i32);
        Ok(())
    }

    async fn perform_calibration(&mut self) -> Result<f32, Self::Error> {
        Ok(self.average_raw(CALIBRATION_SAMPLES))
    }

    fn apply_multi_point_calibration(&mut self, points: &[(f32, f32)]) -> bool {
        self.calibration.apply_points(points).is_ok()
    }

    fn current_calibration_factor(&self) -> f32 {
        self.calibration.factor()
    }

    fn get_calibration_factor(&mut self) -> Result<f32, Self::Error> {
        Ok(self.calibration.stored_factor()?)
    }

    fn default_calibration_factor(&mut self) -> Result<(), Self::Error> {
        self.calibration.reset_to_default()?;
        Ok(())
    }

    async fn power_up(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }

    async fn power_down(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        resample::Decimator,
        sensor::waveform::{Waveform, WaveformConfig},
        test_util::MemStorage,
    };

    fn mock(config: WaveformConfig, rate: u32) -> MockLoadCell<MemStorage> {
        MockLoadCell::new(config, rate, MemStorage::new(), MemStorage::SECTOR)
    }

    #[test]
    fn readings_round_trip_through_the_calibration_path() {
        // A constant 30 kg must come back as 30 kg after raw -> counts -> kg.
        let mut device = mock(WaveformConfig::constant(30.0), 80);
        for _ in 0..10 {
            let kilograms = pollster::block_on(device.read_calibrated()).unwrap();
            assert!((kilograms - 30.0).abs() < 0.01, "got {kilograms}");
        }
    }

    #[test]
    fn tare_rezeroes_a_constant_load() {
        let mut device = mock(WaveformConfig::constant(12.5), 80);
        assert!((pollster::block_on(device.read_calibrated()).unwrap() - 12.5).abs() < 0.01);
        pollster::block_on(device.tare()).unwrap();
        // After taring under a 12.5 kg load, that load reads as zero.
        let kilograms = pollster::block_on(device.read_calibrated()).unwrap();
        assert!(kilograms.abs() < 0.01, "got {kilograms} after tare");
    }

    #[test]
    fn a_new_calibration_factor_rescales_the_raw_counts() {
        // The mock inverts through the *current* factor, so changing the factor
        // changes the raw counts it emits, not the kilograms it represents.
        let mut device = mock(WaveformConfig::constant(20.0), 80);
        let raw_default = pollster::block_on(device.read_raw()).unwrap();

        // Halving the factor doubles the counts needed for the same weight.
        device.calibration.update_factor(0.04).unwrap();
        let raw_halved = pollster::block_on(device.read_raw()).unwrap();
        assert!(
            (raw_halved as f32 / raw_default as f32 - 2.0).abs() < 0.01,
            "{raw_default} -> {raw_halved}"
        );

        // And the weight still reads correctly through the new factor.
        let kilograms = pollster::block_on(device.read_calibrated()).unwrap();
        assert!((kilograms - 20.0).abs() < 0.01, "got {kilograms}");
    }

    #[test]
    fn calibration_points_can_be_collected_and_applied() {
        let mut device = mock(WaveformConfig::constant(10.0), 80);
        let raw_at_10kg = pollster::block_on(device.perform_calibration()).unwrap();
        assert!(raw_at_10kg.is_finite());
        assert!(device.apply_multi_point_calibration(&[(0.0, 0.0), (raw_at_10kg, 10.0)]));
        assert!(device.current_calibration_factor().is_finite());
    }

    #[test]
    fn power_cycling_is_a_no_op_that_keeps_the_waveform_running() {
        let mut device = mock(WaveformConfig::constant(5.0), 80);
        pollster::block_on(device.power_down()).unwrap();
        pollster::block_on(device.power_up()).unwrap();
        let kilograms = pollster::block_on(device.read_calibrated()).unwrap();
        assert!((kilograms - 5.0).abs() < 0.01);
    }

    #[test]
    fn a_sine_survives_the_full_acquisition_resample_report_chain() {
        // This is the end-to-end check the test mode exists for: generate a
        // 3 Hz sine at 1000 Hz, run it through the real decimator down to
        // 250 Hz, and confirm the tone comes out at the right amplitude.
        let frequency = 3.0f32;
        let amplitude = 15.0f32;
        let mut device = mock(WaveformConfig::sine(frequency, amplitude), 1000);
        let mut decimator = Decimator::new(1000, 250);

        let mut reported = Vec::new();
        for _ in 0..1000 {
            let raw = pollster::block_on(device.read_raw()).unwrap();
            if let Some(output) = decimator.push(raw) {
                reported.push((
                    output.timestamp_us as f64 * 1e-6,
                    device.to_kg(output.raw) as f64,
                ));
            }
        }
        assert_eq!(reported.len(), 250);

        let mut real = 0.0f64;
        let mut imaginary = 0.0f64;
        for (t, kilograms) in &reported {
            real += kilograms * (core::f64::consts::TAU * frequency as f64 * t).cos();
            imaginary += kilograms * (core::f64::consts::TAU * frequency as f64 * t).sin();
        }
        let magnitude = 2.0 * (real * real + imaginary * imaginary).sqrt() / reported.len() as f64;
        let error = (magnitude - amplitude as f64).abs() / amplitude as f64;
        assert!(error < 0.03, "amplitude off by {:.1}%", error * 100.0);
    }

    #[test]
    fn decimation_reduces_noise_by_the_square_root_of_the_ratio() {
        // The reason for averaging rather than dropping samples: 16:1
        // decimation of a noisy constant should cut the spread by ~4x.
        let config = WaveformConfig {
            waveform: Waveform::Constant,
            offset_kg: 20.0,
            noise_kg: 2.0,
            ..WaveformConfig::default()
        };

        let spread = |ratio: u32| {
            let mut device = mock(config, 1280);
            let mut decimator = Decimator::new(1280, 1280 / ratio);
            let mut values = Vec::new();
            for _ in 0..12_800 {
                let raw = pollster::block_on(device.read_raw()).unwrap();
                if let Some(output) = decimator.push(raw) {
                    values.push(device.to_kg(output.raw) as f64);
                }
            }
            let mean = values.iter().sum::<f64>() / values.len() as f64;
            let variance =
                values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / values.len() as f64;
            variance.sqrt()
        };

        let undecimated = spread(1);
        let decimated = spread(16);
        let improvement = undecimated / decimated;
        // sqrt(16) == 4; allow generous slack for a finite sample count.
        assert!(
            (3.0..=5.5).contains(&improvement),
            "noise fell by {improvement:.2}x, expected ~4x"
        );
    }

    #[test]
    fn generated_load_is_reproducible_across_instances() {
        let config = WaveformConfig {
            noise_kg: 0.5,
            ..WaveformConfig::default()
        };
        let mut first = mock(config, 320);
        let mut second = mock(config, 320);
        for _ in 0..200 {
            let a = pollster::block_on(first.read_calibrated()).unwrap();
            let b = pollster::block_on(second.read_calibrated()).unwrap();
            assert_eq!(a.to_bits(), b.to_bits());
        }
    }
}
