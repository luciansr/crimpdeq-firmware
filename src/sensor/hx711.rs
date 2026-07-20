//! HX711 driver
//!
//! A driver for the HX711 24-bit ADC commonly used with load cells. It speaks a
//! simple bit-banged two-wire protocol (a clock output and a data input) and
//! supports selectable amplifier gain.
//!
//! Sensor-agnostic calibration and taring live in [`crate::sensor::LoadCell`]
//! and [`crate::calibration`]; this module only implements the raw HX711 I/O.
//!
//! Based on the [loadcell] crate.
//!
//! [loadcell]: https://crates.io/crates/loadcell
use defmt::{debug, error, info};
use embassy_time::{Duration, with_timeout};
use embedded_hal::delay::DelayNs;
use esp_hal::{
    delay::Delay,
    gpio::{Input, Output},
};
use esp_storage::FlashStorage;

use crate::{
    calibration::{CalibrationStore, HX711_STORAGE_MAGIC},
    sensor::{LoadCell, SensorError},
};

/// The absolute minimum reading. A smaller value is clamped.
const HX711_MINIMUM: i32 = -(2i32.saturating_pow(24 - 1));
/// The absolute maximum reading. A greater value is clamped.
const HX711_MAXIMUM: i32 = 2i32.saturating_pow(24 - 1) - 1;
/// The default delay time in microseconds for the HX711.
const HX711_DELAY_TIME_US: u32 = 1;
/// The number of bits in the HX711 reading.
const HX711_DATA_BITS: usize = 24;
/// The sign bit position in the HX711 reading.
const HX711_SIGN_BIT: u32 = 0x800000;
/// Timeout waiting for the HX711 data pin to signal readiness.
const HX711_READY_TIMEOUT: Duration = Duration::from_millis(500);
/// The default calibration factor (raw counts -> grams) for the HX711.
const DEFAULT_CALIBRATION_FACTOR: f32 = 0.08;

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

/// HX711 24-bit ADC driver.
pub struct Hx711<'d> {
    /// Data pin.
    data: Input<'d>,
    /// Clock pin.
    clock: Output<'d>,
    /// Delay instance.
    delay: Delay,
    /// Gain mode.
    gain_mode: GainMode,
    /// Tare value, in raw ADC counts.
    tare_value: i32,
    /// Shared calibration store.
    calibration: CalibrationStore,
}

impl<'d> Hx711<'d> {
    /// Create a new HX711 driver.
    pub fn new(
        data: Input<'d>,
        mut clock: Output<'d>,
        delay: Delay,
        flash: FlashStorage<'static>,
    ) -> Self {
        info!("HX711 initialized");
        clock.set_low();

        Self {
            data,
            clock,
            delay,
            gain_mode: GainMode::A64,
            tare_value: 0,
            calibration: CalibrationStore::new(
                flash,
                DEFAULT_CALIBRATION_FACTOR,
                HX711_STORAGE_MAGIC,
            ),
        }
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

    /// Toggles the clock pin to select the gain mode for the next reading.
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
    async fn wait_for_ready(&mut self) -> Result<(), SensorError> {
        with_timeout(HX711_READY_TIMEOUT, self.data.wait_for_low())
            .await
            .map_err(|_| {
                error!("Timed out waiting for HX711 ready signal");
                SensorError::NotReadyTimeout
            })
    }
}

impl LoadCell for Hx711<'_> {
    fn calibration(&self) -> &CalibrationStore {
        &self.calibration
    }

    fn calibration_mut(&mut self) -> &mut CalibrationStore {
        &mut self.calibration
    }

    fn tare_value(&self) -> i32 {
        self.tare_value
    }

    fn set_tare_value(&mut self, value: i32) {
        self.tare_value = value;
    }

    async fn read_raw_sample(&mut self) -> Result<i32, SensorError> {
        self.wait_for_ready().await?;
        Ok(self.read_raw())
    }

    /// Put the HX711 into its low-power power-down mode.
    async fn power_down(&mut self) -> Result<(), SensorError> {
        debug!("Powering down HX711");
        self.clock.set_high();
        self.delay.delay_us(80);
        Ok(())
    }

    /// Wake the HX711 back up after power-down.
    async fn power_up(&mut self) -> Result<(), SensorError> {
        debug!("Powering up HX711");
        self.clock.set_low();
        self.delay.delay_us(80);
        Ok(())
    }
}
