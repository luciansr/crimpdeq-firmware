//! ADS1220 driver
//!
//! A driver for the Texas Instruments ADS1220 24-bit ADC, a low-noise front end
//! for bridge sensors, controlled over SPI (mode 1). The device is configured
//! for a differential AIN0/AIN1 input with the PGA at gain 128 in continuous
//! conversion mode, and a dedicated DRDY line signals when a sample is ready.
//!
//! Sensor-agnostic calibration and taring live in [`crate::sensor::LoadCell`]
//! and [`crate::calibration`]; this module only implements the raw ADS1220 I/O.
use defmt::{debug, info};
use embassy_time::{Duration, Timer, with_timeout};
use embedded_hal::digital::OutputPin;
use embedded_hal_async::{digital::Wait, spi::SpiBus};
use esp_storage::FlashStorage;

use crate::{
    calibration::{ADS1220_STORAGE_MAGIC, CalibrationStore},
    sensor::{LoadCell, SensorError},
};

// SPI command set.
/// Reset the device to its power-on defaults.
const CMD_RESET: u8 = 0x06;
/// Start or restart conversions (SYNC).
const CMD_START: u8 = 0x08;
/// Enter power-down mode.
const CMD_POWERDOWN: u8 = 0x02;
/// Read the latest conversion result.
const CMD_RDATA: u8 = 0x10;
/// Write configuration registers. Encoding: `0x40 | (start_reg << 2) |
/// (count - 1)`, here starting at register 0 and writing all 4 registers.
const CMD_WREG_ALL: u8 = 0x40 | (4 - 1);

// Configuration register contents.
/// REG0: MUX = AIN0/AIN1, gain = 128, PGA enabled.
const REG0: u8 = 0x0E;
/// REG1: data rate 90 SPS (normal mode), continuous conversion mode.
const REG1: u8 = 0x44;
/// REG2: internal 2.048 V reference, no filter, no IDAC.
const REG2: u8 = 0x00;
/// REG3: DRDY signalled on the dedicated pin only.
const REG3: u8 = 0x00;

/// The default calibration factor (raw counts -> grams) for the ADS1220.
///
/// This is only a starting point; the device must be calibrated with known
/// weights for accurate readings.
const DEFAULT_CALIBRATION_FACTOR: f32 = 0.0005;

/// Timeout waiting for the DRDY line to signal a ready conversion.
const ADS1220_READY_TIMEOUT: Duration = Duration::from_millis(500);
/// Settle time after issuing a reset command.
const ADS1220_RESET_DELAY: Duration = Duration::from_millis(5);

/// ADS1220 24-bit ADC driver.
pub struct Ads1220<SPI, CS, DRDY> {
    /// SPI bus the sensor is attached to.
    spi: SPI,
    /// Chip-select output (active low).
    cs: CS,
    /// Data-ready input (active low).
    drdy: DRDY,
    /// Tare value, in raw ADC counts.
    tare_value: i32,
    /// Shared calibration store.
    calibration: CalibrationStore,
}

impl<SPI, CS, DRDY> Ads1220<SPI, CS, DRDY>
where
    SPI: SpiBus,
    CS: OutputPin,
    DRDY: Wait,
{
    /// Create and initialize an ADS1220 driver.
    pub async fn new(
        spi: SPI,
        mut cs: CS,
        drdy: DRDY,
        flash: FlashStorage<'static>,
    ) -> Result<Self, SensorError> {
        // Idle chip-select high.
        cs.set_high().map_err(|_| SensorError::Bus)?;

        let mut sensor = Self {
            spi,
            cs,
            drdy,
            tare_value: 0,
            calibration: CalibrationStore::new(
                flash,
                DEFAULT_CALIBRATION_FACTOR,
                ADS1220_STORAGE_MAGIC,
            ),
        };
        sensor.init().await?;
        info!("ADS1220 initialized");
        Ok(sensor)
    }

    /// Assert chip-select (active low).
    fn select(&mut self) -> Result<(), SensorError> {
        self.cs.set_low().map_err(|_| SensorError::Bus)
    }

    /// Deassert chip-select.
    fn deselect(&mut self) -> Result<(), SensorError> {
        self.cs.set_high().map_err(|_| SensorError::Bus)
    }

    /// Send a single-byte command framed by chip-select.
    async fn command(&mut self, cmd: u8) -> Result<(), SensorError> {
        self.select()?;
        let result = self.spi.write(&[cmd]).await.map_err(|_| SensorError::Bus);
        let _ = self.spi.flush().await;
        self.deselect()?;
        result
    }

    /// Configure all four registers.
    async fn write_config(&mut self) -> Result<(), SensorError> {
        self.select()?;
        let result = self
            .spi
            .write(&[CMD_WREG_ALL, REG0, REG1, REG2, REG3])
            .await
            .map_err(|_| SensorError::Bus);
        let _ = self.spi.flush().await;
        self.deselect()?;
        result
    }

    /// Reset, configure and start continuous conversions.
    async fn init(&mut self) -> Result<(), SensorError> {
        self.command(CMD_RESET).await?;
        Timer::after(ADS1220_RESET_DELAY).await;
        self.write_config().await?;
        self.command(CMD_START).await?;
        Ok(())
    }

    /// Wait for the DRDY line to go low, signalling a ready conversion.
    async fn wait_for_ready(&mut self) -> Result<(), SensorError> {
        with_timeout(ADS1220_READY_TIMEOUT, self.drdy.wait_for_low())
            .await
            .map_err(|_| SensorError::NotReadyTimeout)?
            .map_err(|_| SensorError::Bus)
    }

    /// Read the 24-bit conversion result, sign-extended into an `i32`.
    async fn read_conversion(&mut self) -> Result<i32, SensorError> {
        let mut buf = [0u8; 3];
        self.select()?;
        let result = async {
            self.spi
                .write(&[CMD_RDATA])
                .await
                .map_err(|_| SensorError::Bus)?;
            self.spi.read(&mut buf).await.map_err(|_| SensorError::Bus)
        }
        .await;
        let _ = self.spi.flush().await;
        self.deselect()?;
        result?;

        let raw = ((buf[0] as u32) << 16) | ((buf[1] as u32) << 8) | (buf[2] as u32);
        // Sign-extend the 24-bit two's-complement value.
        let extended = if raw & 0x0080_0000 != 0 {
            raw | 0xFF00_0000
        } else {
            raw
        };
        Ok(extended as i32)
    }
}

impl<SPI, CS, DRDY> LoadCell for Ads1220<SPI, CS, DRDY>
where
    SPI: SpiBus,
    CS: OutputPin,
    DRDY: Wait,
{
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
        self.read_conversion().await
    }

    /// Put the ADS1220 into power-down mode.
    async fn power_down(&mut self) -> Result<(), SensorError> {
        debug!("Powering down ADS1220");
        self.command(CMD_POWERDOWN).await
    }

    /// Restart continuous conversions.
    async fn power_up(&mut self) -> Result<(), SensorError> {
        debug!("Powering up ADS1220");
        self.command(CMD_START).await
    }
}
