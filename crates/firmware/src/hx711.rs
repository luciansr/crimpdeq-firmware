/// HX711 driver
///
/// A driver for the HX711 24-bit ADC commonly used with load cells.
/// This driver provides functions for reading data, calibration, and taring.
///
/// Based on [loadcell] crate.
///
/// [loadcell]: https://crates.io/crates/loadcell
use core::fmt;

use crimpdeq_core::calibration::{
    CalibrationError,
    CalibrationStore,
    DEFAULT_CALIBRATION_FACTOR,
    fit_calibration_factor,
    raw_tared_to_kg,
};
use defmt::{debug, error, info};
use embassy_time::{Duration, with_timeout};
use embedded_hal::delay::DelayNs;
use esp_hal::{
    delay::Delay,
    gpio::{Input, Output},
};
use esp_storage::FlashStorage;

/// The absolute minimum readings. A smaller value should be clamped.
const HX711_MINIMUM: i32 = -(2i32.saturating_pow(24 - 1));
/// The absolute maximum readings. A greater value should be clamped.
const HX711_MAXIMUM: i32 = 2i32.saturating_pow(24 - 1) - 1;
/// The default delay time in microseconds for the HX711.
const HX711_DELAY_TIME_US: u32 = 1;
/// The number of bits in the HX711 reading
const HX711_DATA_BITS: usize = 24;
/// The sign bit position in the HX711 reading
const HX711_SIGN_BIT: u32 = 0x800000;
/// Timeout waiting for the HX711 data pin to signal readiness.
const HX711_READY_TIMEOUT: Duration = Duration::from_millis(500);

/// The default number of samples for taring
const DEFAULT_TARING_SAMPLES: usize = 16;
/// The default number of samples for calibration
const DEFAULT_CALIBRATION_SAMPLES: usize = 100;

/// Custom error type for HX711 operations
#[derive(Debug)]
pub enum Hx711Error {
    /// Flash storage error
    FlashError,
    /// Invalid calibration value
    InvalidCalibration,
    /// Timed out waiting for the HX711 to become ready.
    NotReadyTimeout,
}

impl From<CalibrationError> for Hx711Error {
    fn from(error: CalibrationError) -> Self {
        match error {
            CalibrationError::Flash => Hx711Error::FlashError,
            CalibrationError::InvalidCalibration => Hx711Error::InvalidCalibration,
        }
    }
}

impl fmt::Display for Hx711Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Hx711Error::FlashError => write!(f, "Flash storage error"),
            Hx711Error::InvalidCalibration => write!(f, "Invalid calibration value"),
            Hx711Error::NotReadyTimeout => write!(f, "HX711 ready timeout"),
        }
    }
}

/// The HX711 has different amplifier gain settings.
/// The choice of gain settings is controlled by writing a fixed number of
/// extra pulses after a read.
#[repr(u8)]
#[derive(Clone, Copy, Debug)]
pub enum GainMode {
    /// Amplification gain of 128 on channel A.
    A128 = 1,
    /// Amplification gain of 32 on channel B.
    B32 = 2,
    /// Amplification gain of 64 on channel A.
    A64 = 3,
}

/// HX711 24-bit ADC driver
pub struct Hx711<'d> {
    /// Data pin
    data: Input<'d>,
    /// Clock pin
    clock: Output<'d>,
    /// Delay instance
    delay: Delay,
    /// Persisted calibration factor, backed by the on-chip flash.
    calibration: CalibrationStore<FlashStorage<'d>>,
    /// Gain mode
    gain_mode: GainMode,
    /// Tare value
    tare_value: i32,
    /// Calibration factor currently held in memory.
    calibration_factor: f32,
}

impl<'d> Hx711<'d> {
    /// Create a new HX711 driver.
    pub fn new(
        data: Input<'d>,
        mut clock: Output<'d>,
        delay: Delay,
        flash: FlashStorage<'d>,
    ) -> Self {
        info!("HX711 initialized");
        clock.set_low();

        let mut calibration = CalibrationStore::new(flash, FlashStorage::SECTOR_SIZE);
        let calibration_factor = calibration
            .load_or_default()
            .unwrap_or(DEFAULT_CALIBRATION_FACTOR);

        Self {
            data,
            clock,
            delay,
            calibration,
            gain_mode: GainMode::A64,
            tare_value: 0,
            calibration_factor,
        }
    }

    /// Update the calibration factor in memory and flash.
    pub fn update_calibration_factor(&mut self, factor: f32) -> Result<(), Hx711Error> {
        info!("Updating calibration factor: {}", factor);
        self.calibration.save(factor)?;
        self.calibration_factor = factor;
        Ok(())
    }

    /// Read the calibration factor from flash, falling back to the default.
    pub fn get_calibration_factor(&mut self) -> Result<f32, Hx711Error> {
        Ok(self.calibration.load_or_default()?)
    }

    /// Get the current calibration factor.
    pub fn current_calibration_factor(&self) -> f32 {
        self.calibration_factor
    }

    /// Restore, persist and adopt the default calibration factor.
    pub fn default_calibration_factor(&mut self) -> Result<(), Hx711Error> {
        debug!("Restoring default calibration factor");
        self.calibration.save(DEFAULT_CALIBRATION_FACTOR)?;
        self.calibration_factor = DEFAULT_CALIBRATION_FACTOR;
        Ok(())
    }

    /// Put the HX711 into its low-power power-down mode.
    pub fn power_down(&mut self) {
        debug!("Powering down HX711");
        self.clock.set_high();
        self.delay.delay_us(80);
    }

    /// Wake the HX711 back up after power-down.
    pub fn power_up(&mut self) {
        debug!("Powering up HX711");
        self.clock.set_low();
        self.delay.delay_us(80);
    }

    /// Reads a single bit from the data pin.
    #[inline]
    fn read_data_bit(&mut self) -> bool {
        self.clock.set_high();
        self.delay.delay_us(HX711_DELAY_TIME_US);

        let bit = self.data.is_high();

        self.clock.set_low();
        self.delay.delay_us(HX711_DELAY_TIME_US);

        bit
    }

    /// Toggles the clock pin to prepare for the next gain mode.
    fn send_gain_pulses(&mut self) {
        critical_section::with(|_| {
            let pulses = self.gain_mode as u8;
            for _ in 0..pulses {
                self.clock.set_high();
                self.delay.delay_us(HX711_DELAY_TIME_US);
                self.clock.set_low();
                self.delay.delay_us(HX711_DELAY_TIME_US);
            }
        });
    }

    /// Sets the gain mode for the next reading.
    pub fn set_gain_mode(&mut self, gain_mode: GainMode) {
        self.gain_mode = gain_mode;
    }

    /// Gets the current gain mode.
    pub fn gain_mode(&self) -> GainMode {
        self.gain_mode
    }

    /// Reads 24 bits from the HX711 within a critical section.
    fn read_raw(&mut self) -> i32 {
        let value = critical_section::with(|_| {
            let mut result: u32 = 0;
            for _ in 0..HX711_DATA_BITS {
                result = (result << 1) | (self.read_data_bit() as u32);
            }
            result
        });

        self.send_gain_pulses();

        // Handle sign extension for 24-bit signed values
        let extended_value = if value & HX711_SIGN_BIT != 0 {
            value | 0xFF000000 // Negative value, extend the sign bit
        } else {
            value // Positive value, no change
        };

        // Clamp to valid range and return as signed 32-bit
        (extended_value as i32).clamp(HX711_MINIMUM, HX711_MAXIMUM)
    }

    /// Waits until the data is ready to be read.
    async fn wait_for_ready(&mut self) -> Result<(), Hx711Error> {
        with_timeout(HX711_READY_TIMEOUT, self.data.wait_for_low())
            .await
            .map_err(|_| {
                error!("Timed out waiting for HX711 ready signal");
                Hx711Error::NotReadyTimeout
            })
    }

    /// Takes multiple samples and returns the average
    async fn take_samples(&mut self, num_samples: usize) -> Result<f32, Hx711Error> {
        let mut total: f32 = 0.0;

        for _ in 0..num_samples {
            self.wait_for_ready().await?;
            total += self.read_raw() as f32;
        }

        Ok(total / num_samples as f32)
    }

    /// Tares the sensor by measuring the average of several readings.
    pub async fn tare(&mut self) -> Result<(), Hx711Error> {
        debug!("Taring the scale");
        let average = self.take_samples(DEFAULT_TARING_SAMPLES).await?;
        self.tare_value = average as i32;
        debug!("Tare value set to: {}", self.tare_value);
        Ok(())
    }

    /// Reads a raw value without calibration
    pub async fn read_raw_value(&mut self) -> Result<i32, Hx711Error> {
        self.wait_for_ready().await?;
        Ok(self.read_raw())
    }

    /// Reads a tared raw value (raw value minus tare value)
    pub async fn read_tared(&mut self) -> Result<i32, Hx711Error> {
        self.wait_for_ready().await?;
        Ok(self.read_raw() - self.tare_value)
    }

    /// Reads a calibrated value, in kg.
    pub async fn read_calibrated(&mut self) -> Result<f32, Hx711Error> {
        let raw_tared = self.read_tared().await?;
        Ok(raw_tared_to_kg(raw_tared, self.calibration_factor))
    }

    /// Perform two-point calibration with a known target weight
    ///
    /// This method collects raw values for calibration by taking multiple samples
    /// and averaging them for stability.
    ///
    /// Returns the average raw value for the calibration point.
    pub async fn perform_calibration(&mut self) -> Result<f32, Hx711Error> {
        // Take multiple readings and average them for stability using raw values.
        let average_value = self.take_samples(DEFAULT_CALIBRATION_SAMPLES).await?;
        debug!("Calibration point collected: {}", average_value);

        Ok(average_value)
    }

    /// Apply multi-point calibration using the collected calibration points.
    ///
    /// This fits a best-fit calibration factor to the provided
    /// `(raw_value, weight)` pairs (see [`fit_calibration_factor`]) and, if a
    /// valid factor is found, persists and adopts it.
    ///
    /// Returns true if calibration was successfully applied, false otherwise.
    pub fn apply_multi_point_calibration(&mut self, calibration_points: &[(f32, f32)]) -> bool {
        let Some(scale_factor) = fit_calibration_factor(calibration_points) else {
            error!("Could not fit a valid calibration factor from the points provided");
            return false;
        };

        match self.update_calibration_factor(scale_factor) {
            Ok(_) => {
                info!(
                    "Calibration factor successfully applied: {:?}",
                    scale_factor
                );
                true
            }
            Err(e) => {
                error!(
                    "Failed to apply calibration factor: {:?}",
                    defmt::Debug2Format(&e)
                );
                false
            }
        }
    }
}
