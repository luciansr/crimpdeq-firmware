//! NAU7802 driver
//!
//! A driver for the Nuvoton NAU7802 24-bit ADC, a common load-cell front end
//! with an integrated PGA and LDO, controlled over I2C. The register sequence
//! mirrors the well-established SparkFun/Nuvoton bring-up: reset, power up,
//! configure gain/LDO/rate, run the internal analog front-end calibration, then
//! start continuous conversions.
//!
//! Sensor-agnostic calibration and taring live in [`crate::sensor::LoadCell`]
//! and [`crate::calibration`]; this module only implements the raw NAU7802 I/O.
use defmt::{debug, error, info};
use embassy_time::{Duration, Timer, with_timeout};
use embedded_hal_async::i2c::I2c;
use esp_storage::FlashStorage;

use crate::{
    calibration::{CalibrationStore, NAU7802_STORAGE_MAGIC},
    sensor::{LoadCell, SensorError},
};

/// I2C address of the NAU7802 (fixed).
const NAU7802_ADDRESS: u8 = 0x2A;

// Register map (subset used here).
/// Power control / status register.
const REG_PU_CTRL: u8 = 0x00;
/// Control register 1 (gain, LDO).
const REG_CTRL1: u8 = 0x01;
/// Control register 2 (conversion rate, self-calibration).
const REG_CTRL2: u8 = 0x02;
/// First (MSB) of the three 24-bit conversion result registers.
const REG_ADCO_B2: u8 = 0x12;
/// ADC configuration register (chopper control).
const REG_ADC: u8 = 0x15;
/// PGA power register (decoupling cap enable).
const REG_PGA_PWR: u8 = 0x1C;

// PU_CTRL bit masks.
/// Register reset.
const PU_CTRL_RR: u8 = 1 << 0;
/// Power up digital.
const PU_CTRL_PUD: u8 = 1 << 1;
/// Power up analog.
const PU_CTRL_PUA: u8 = 1 << 2;
/// Power up ready (read-only status).
const PU_CTRL_PUR: u8 = 1 << 3;
/// Cycle start (begin conversions).
const PU_CTRL_CS: u8 = 1 << 4;
/// Cycle ready (read-only: conversion data available).
const PU_CTRL_CR: u8 = 1 << 5;
/// Use the internal LDO as the analog supply.
const PU_CTRL_AVDDS: u8 = 1 << 7;

/// CTRL2 self-calibration start / busy flag.
const CTRL2_CALS: u8 = 1 << 2;
/// CTRL2 self-calibration error flag.
const CTRL2_CAL_ERR: u8 = 1 << 3;

/// CTRL1 value: LDO 3.3V (VLDO=0b100) and gain x128 (0b111).
const CTRL1_LDO_3V3_GAIN_128: u8 = (0b100 << 3) | 0b111;
/// CTRL2 value: conversion rate 80 SPS (CRS=0b011).
const CTRL2_RATE_80SPS: u8 = 0b011 << 4;
/// ADC register value that disables the input chopper (REG_CHP=0b11).
const ADC_DISABLE_CHOPPER: u8 = 0x30;
/// PGA power register bit enabling the PGA output decoupling capacitor.
const PGA_PWR_CAP_EN: u8 = 1 << 7;

/// The default calibration factor (raw counts -> grams) for the NAU7802.
///
/// This is only a starting point; the device must be calibrated with known
/// weights for accurate readings.
const DEFAULT_CALIBRATION_FACTOR: f32 = 0.004;

/// Timeout waiting for a power-up-ready or data-ready flag.
const NAU7802_READY_TIMEOUT: Duration = Duration::from_millis(500);
/// Timeout waiting for the internal analog front-end calibration to finish.
const NAU7802_CALIBRATION_TIMEOUT: Duration = Duration::from_millis(1000);
/// Delay between status-register polls.
const NAU7802_POLL_INTERVAL: Duration = Duration::from_millis(1);

/// NAU7802 24-bit ADC driver.
pub struct Nau7802<I2C> {
    /// I2C bus the sensor is attached to.
    i2c: I2C,
    /// Tare value, in raw ADC counts.
    tare_value: i32,
    /// Shared calibration store.
    calibration: CalibrationStore,
}

impl<I2C> Nau7802<I2C>
where
    I2C: I2c,
{
    /// Create and initialize a NAU7802 driver.
    pub async fn new(i2c: I2C, flash: FlashStorage<'static>) -> Result<Self, SensorError> {
        let mut sensor = Self {
            i2c,
            tare_value: 0,
            calibration: CalibrationStore::new(
                flash,
                DEFAULT_CALIBRATION_FACTOR,
                NAU7802_STORAGE_MAGIC,
            ),
        };
        sensor.init().await?;
        info!("NAU7802 initialized");
        Ok(sensor)
    }

    /// Write a single register.
    async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), SensorError> {
        self.i2c
            .write(NAU7802_ADDRESS, &[reg, value])
            .await
            .map_err(|_| SensorError::Bus)
    }

    /// Read a single register.
    async fn read_reg(&mut self, reg: u8) -> Result<u8, SensorError> {
        let mut buf = [0u8; 1];
        self.i2c
            .write_read(NAU7802_ADDRESS, &[reg], &mut buf)
            .await
            .map_err(|_| SensorError::Bus)?;
        Ok(buf[0])
    }

    /// Set the given bits in a register (read-modify-write).
    async fn set_bits(&mut self, reg: u8, mask: u8) -> Result<(), SensorError> {
        let value = self.read_reg(reg).await?;
        self.write_reg(reg, value | mask).await
    }

    /// Clear the given bits in a register (read-modify-write).
    async fn clear_bits(&mut self, reg: u8, mask: u8) -> Result<(), SensorError> {
        let value = self.read_reg(reg).await?;
        self.write_reg(reg, value & !mask).await
    }

    /// Poll a register until all `mask` bits are set, or time out.
    async fn wait_for_bits(
        &mut self,
        reg: u8,
        mask: u8,
        timeout: Duration,
    ) -> Result<(), SensorError> {
        with_timeout(timeout, async {
            loop {
                if self.read_reg(reg).await? & mask == mask {
                    return Ok::<(), SensorError>(());
                }
                Timer::after(NAU7802_POLL_INTERVAL).await;
            }
        })
        .await
        .map_err(|_| SensorError::NotReadyTimeout)?
    }

    /// Full power-up and configuration sequence.
    async fn init(&mut self) -> Result<(), SensorError> {
        // Reset all registers.
        self.set_bits(REG_PU_CTRL, PU_CTRL_RR).await?;
        Timer::after(NAU7802_POLL_INTERVAL).await;
        self.clear_bits(REG_PU_CTRL, PU_CTRL_RR).await?;

        // Power up digital + analog and wait for the power-up-ready flag.
        self.set_bits(REG_PU_CTRL, PU_CTRL_PUD | PU_CTRL_PUA)
            .await?;
        self.wait_for_bits(REG_PU_CTRL, PU_CTRL_PUR, NAU7802_READY_TIMEOUT)
            .await?;

        // Use the internal LDO as the analog supply.
        self.set_bits(REG_PU_CTRL, PU_CTRL_AVDDS).await?;

        // Gain, LDO voltage and conversion rate.
        self.write_reg(REG_CTRL1, CTRL1_LDO_3V3_GAIN_128).await?;
        self.write_reg(REG_CTRL2, CTRL2_RATE_80SPS).await?;

        // Recommended analog tweaks: disable the chopper and enable the PGA
        // output decoupling capacitor for lower noise.
        self.write_reg(REG_ADC, ADC_DISABLE_CHOPPER).await?;
        self.set_bits(REG_PGA_PWR, PGA_PWR_CAP_EN).await?;

        // Run the internal analog front-end (offset/gain) calibration.
        self.calibrate_afe().await?;

        // Start continuous conversions.
        self.set_bits(REG_PU_CTRL, PU_CTRL_CS).await?;

        Ok(())
    }

    /// Trigger and wait for the internal analog front-end calibration.
    async fn calibrate_afe(&mut self) -> Result<(), SensorError> {
        self.set_bits(REG_CTRL2, CTRL2_CALS).await?;
        // CALS clears when calibration completes.
        with_timeout(NAU7802_CALIBRATION_TIMEOUT, async {
            loop {
                let ctrl2 = self.read_reg(REG_CTRL2).await?;
                if ctrl2 & CTRL2_CAL_ERR != 0 {
                    error!("NAU7802 analog front-end calibration failed");
                    return Err(SensorError::Init);
                }
                if ctrl2 & CTRL2_CALS == 0 {
                    return Ok::<(), SensorError>(());
                }
                Timer::after(NAU7802_POLL_INTERVAL).await;
            }
        })
        .await
        .map_err(|_| SensorError::NotReadyTimeout)?
    }

    /// Read the 24-bit conversion result, sign-extended into an `i32`.
    async fn read_conversion(&mut self) -> Result<i32, SensorError> {
        let mut buf = [0u8; 3];
        self.i2c
            .write_read(NAU7802_ADDRESS, &[REG_ADCO_B2], &mut buf)
            .await
            .map_err(|_| SensorError::Bus)?;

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

impl<I2C> LoadCell for Nau7802<I2C>
where
    I2C: I2c,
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
        self.wait_for_bits(REG_PU_CTRL, PU_CTRL_CR, NAU7802_READY_TIMEOUT)
            .await?;
        self.read_conversion().await
    }

    /// Power down the analog and digital sections.
    async fn power_down(&mut self) -> Result<(), SensorError> {
        debug!("Powering down NAU7802");
        self.clear_bits(REG_PU_CTRL, PU_CTRL_PUA | PU_CTRL_PUD)
            .await
    }

    /// Power the sensor back up and restart conversions.
    async fn power_up(&mut self) -> Result<(), SensorError> {
        debug!("Powering up NAU7802");
        self.set_bits(REG_PU_CTRL, PU_CTRL_PUD | PU_CTRL_PUA)
            .await?;
        self.wait_for_bits(REG_PU_CTRL, PU_CTRL_PUR, NAU7802_READY_TIMEOUT)
            .await?;
        self.set_bits(REG_PU_CTRL, PU_CTRL_CS).await
    }
}
