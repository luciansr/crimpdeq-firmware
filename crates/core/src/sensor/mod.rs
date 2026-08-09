//! Load-cell drivers behind a common async trait.
//!
//! The firmware drives whichever sensor is selected through [`LoadCell`], so the
//! measurement loop is written once and is agnostic to the concrete ADC.
//!
//! Every driver lives here, and every one of them is host-tested against a mock
//! bus or mock pins. I2C, SPI and the HX711's two-wire clocking are *protocols*;
//! a board supplies the bus and this crate supplies whatever speaks it, which is
//! why none of these files names a chip vendor's HAL.

pub mod ads1220;
pub mod hx711;
#[cfg(feature = "test-mode")]
pub mod mock;
pub mod nau7802;
#[cfg(feature = "test-mode")]
pub mod paced;
pub mod ready;
#[cfg(feature = "test-mode")]
pub mod waveform;

/// Assemble three big-endian bytes (MSB first) from a 24-bit ADC into a
/// sign-extended [`i32`]. Shared by the register-based drivers.
pub(crate) fn assemble_i24(bytes: [u8; 3]) -> i32 {
    let raw = ((bytes[0] as u32) << 16) | ((bytes[1] as u32) << 8) | (bytes[2] as u32);
    if raw & 0x80_0000 != 0 {
        (raw | 0xFF00_0000) as i32
    } else {
        raw as i32
    }
}

/// A load-cell ADC the firmware can drive uniformly.
///
/// Calibration (fit, tare, persisted factor, raw→kg) is shared across drivers
/// via [`crate::calibration::Calibration`]; each implementor only has to talk to
/// its own hardware.
///
/// The measurement pipeline is built on [`read_raw`](LoadCell::read_raw) plus
/// [`to_kg`](LoadCell::to_kg) rather than on `read_calibrated`, so the firmware
/// can decimate raw counts in integer arithmetic and pay for the raw→kg
/// conversion once per *reported* sample instead of once per *acquired* one —
/// see [`crate::resample`]. `read_calibrated` remains as the convenience
/// composition of the two.
#[allow(async_fn_in_trait)]
pub trait LoadCell {
    /// Driver-specific error (bus faults, timeouts, calibration errors).
    type Error: core::fmt::Debug;

    /// Read one raw, untared ADC sample, in counts.
    ///
    /// Waits for the converter to signal a fresh conversion, so calling this in
    /// a loop paces the caller at the ADC's acquisition rate.
    async fn read_raw(&mut self) -> Result<i32, Self::Error>;

    /// Prepare for the first sample of a measurement run.
    ///
    /// The measurement loop calls this when it observes a new measurement epoch,
    /// alongside resetting the resampler and before the run's first
    /// [`read_raw`](LoadCell::read_raw). It makes the run boundary — which the
    /// firmware already knows about — visible to the driver.
    ///
    /// Real drivers need nothing here, hence the no-op default: they wait on the
    /// converter's own ready signal, and none of the supported chips has a
    /// conversion FIFO, so an idle stretch leaves at most one conversion waiting.
    /// A driver that keeps a schedule of its own must resynchronise it here —
    /// see `paced::Schedule` for what goes wrong otherwise.
    fn start_run(&mut self) {}

    /// Convert an untared raw reading to kilograms with the current tare and
    /// calibration factor.
    fn to_kg(&self, raw: i32) -> f32;

    /// Zero the scale by averaging several no-load readings.
    async fn tare(&mut self) -> Result<(), Self::Error>;

    /// Read one calibrated measurement, in kilograms.
    async fn read_calibrated(&mut self) -> Result<f32, Self::Error> {
        let raw = self.read_raw().await?;
        Ok(self.to_kg(raw))
    }

    /// Collect one averaged raw sample for a calibration point.
    async fn perform_calibration(&mut self) -> Result<f32, Self::Error>;

    /// Fit and persist a calibration factor from `(raw, weight_kg)` points.
    /// Returns `true` if a valid factor was applied.
    fn apply_multi_point_calibration(&mut self, points: &[(f32, f32)]) -> bool;

    /// The calibration factor currently held in memory.
    fn current_calibration_factor(&self) -> f32;

    /// Whether this device is running on its driver's *default* factor.
    ///
    /// True means flash held no fitted calibration, so reported kilograms come
    /// from an assumed cell rather than a measurement of the one attached. Worth
    /// surfacing loudly at startup: the numbers look entirely reasonable and are
    /// simply scaled wrong, which no downstream check can distinguish from a
    /// correct reading.
    ///
    /// Defaults to `false` for drivers with no persisted calibration at all —
    /// notably the mock, whose factor is by construction the one it generates
    /// against.
    fn is_uncalibrated(&self) -> bool {
        false
    }

    /// The persisted calibration factor (falls back to the default).
    fn get_calibration_factor(&mut self) -> Result<f32, Self::Error>;

    /// Restore, persist and adopt the default calibration factor.
    fn default_calibration_factor(&mut self) -> Result<(), Self::Error>;

    /// Bring the ADC out of its low-power state.
    async fn power_up(&mut self) -> Result<(), Self::Error>;

    /// Put the ADC into its low-power state before sleep.
    async fn power_down(&mut self) -> Result<(), Self::Error>;
}

/// A sensor whose synthetic waveform can be reconfigured while it runs.
///
/// Test-mode only, and separate from [`LoadCell`] because no real converter has
/// anything to answer here: what a strain gauge reads is the load on it. The
/// measurement loop needs it because the sensor is the one thing that task owns
/// exclusively — a control-point write can only queue the command, never apply
/// it.
#[cfg(feature = "test-mode")]
pub trait Configurable {
    /// The waveform currently being generated.
    fn config(&self) -> &waveform::WaveformConfig;

    /// Replace the waveform.
    fn set_config(&mut self, config: waveform::WaveformConfig);
}

/// What the measurement loop requires of a sensor.
///
/// One name so the loop has one bound, and the `#[cfg]` lives here rather than
/// being duplicated across an entire `impl` block. In a production build this is
/// exactly [`LoadCell`]; a test-mode build additionally requires
/// [`Configurable`], which only the mock can satisfy — so a real driver can
/// never be paired with the vendor test opcode by accident.
#[cfg(feature = "test-mode")]
pub trait Sensor: LoadCell + Configurable {}
#[cfg(feature = "test-mode")]
impl<T: LoadCell + Configurable> Sensor for T {}

/// What the measurement loop requires of a sensor. See the test-mode variant.
#[cfg(not(feature = "test-mode"))]
pub trait Sensor: LoadCell {}
#[cfg(not(feature = "test-mode"))]
impl<T: LoadCell> Sensor for T {}

#[cfg(test)]
mod tests {
    use super::assemble_i24;

    /// The two front ends span the same differential range, which is why they
    /// can share a calibration factor fitted against one cell.
    ///
    /// ```text
    /// HX711 at gain 64:      FS = +-0.5 * AVDD / 64  = +-AVDD/128
    /// ADS1220 at gain 128:   FS = +-VREF / 128       = +-AVDD/128
    /// ```
    ///
    /// This lives here rather than in either driver on purpose. It is a claim
    /// about *both*, so putting it in one would make that driver reference the
    /// other for no reason a production image benefits from — and each driver
    /// writes its own constant out rather than borrowing its neighbour's.
    ///
    /// Change either gain and the equality stops holding. That failure is worth
    /// catching here because it is invisible everywhere else: every reported
    /// weight stays perfectly plausible and merely scales.
    #[test]
    fn both_front_ends_span_the_same_range_and_so_share_a_factor() {
        let hx711_span = 0.5 / super::hx711::GainMode::A64.amplification() as f32;
        let ads1220_span = 1.0 / 128.0; // `Gain::X128`, every ADS1220 `CONFIG`.
        assert!(
            (hx711_span - ads1220_span).abs() < 1e-9,
            "HX711 spans {hx711_span} of excitation, ADS1220 spans {ads1220_span}"
        );
        assert_eq!(
            super::hx711::DEFAULT_CALIBRATION_FACTOR,
            super::ads1220::DEFAULT_CALIBRATION_FACTOR,
            "equal spans against one cell must give one factor"
        );
    }

    #[test]
    fn assemble_i24_sign_extends() {
        assert_eq!(assemble_i24([0x12, 0x34, 0x56]), 0x0012_3456);
        assert_eq!(assemble_i24([0x00, 0x00, 0x00]), 0);
        assert_eq!(assemble_i24([0xFF, 0xFF, 0xFF]), -1);
        assert_eq!(assemble_i24([0x80, 0x00, 0x00]), -8_388_608);
    }
}
