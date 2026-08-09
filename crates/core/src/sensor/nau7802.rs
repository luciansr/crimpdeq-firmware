//! NAU7802 24-bit I2C load-cell ADC driver.
//!
//! Generic over an async I2C bus, an async delay, and a flash-backed
//! [`Calibration`] store, so it is unit-tested on the host with a mock bus.

use embedded_hal_async::{delay::DelayNs, i2c::I2c};
use embedded_storage::Storage;

use super::{LoadCell, assemble_i24};
use crate::calibration::{Calibration, CalibrationError};

/// Default 7-bit I2C address of the NAU7802.
pub const DEFAULT_ADDRESS: u8 = 0x2A;

/// Grams per raw count for an uncalibrated NAU7802.
///
/// **Inherited, not derived.** This is the value every driver shared before the
/// default became per-driver, and it is kept unchanged so this driver's
/// behaviour does not move as a side effect of fixing the ADS1220's. The
/// NAU7802 has not been characterised against a real cell here, so unlike
/// `ads1220::DEFAULT_CALIBRATION_FACTOR` there is no derivation to show — which
/// is exactly why a device on it reports
/// [`Calibration::is_uncalibrated`](crate::calibration::Calibration::is_uncalibrated).
pub const DEFAULT_CALIBRATION_FACTOR: f32 = 0.08;

// Registers.
const REG_PU_CTRL: u8 = 0x00;
const REG_CTRL1: u8 = 0x01;
const REG_CTRL2: u8 = 0x02;
const REG_ADCO_B2: u8 = 0x12;

// PU_CTRL bits.
const PU_CTRL_RR: u8 = 1 << 0; // register reset
const PU_CTRL_PUD: u8 = 1 << 1; // power up digital
const PU_CTRL_PUA: u8 = 1 << 2; // power up analog
const PU_CTRL_PUR: u8 = 1 << 3; // power up ready (read-only)
const PU_CTRL_CS: u8 = 1 << 4; // cycle start
const PU_CTRL_CR: u8 = 1 << 5; // cycle ready / data ready (read-only)
const PU_CTRL_AVDDS: u8 = 1 << 7; // AVDD from internal LDO

// CTRL2 bits.
const CTRL2_CALS: u8 = 1 << 2; // start internal calibration (self-clears)
const CTRL2_CAL_ERR: u8 = 1 << 3; // calibration error

/// CTRL1 VLDO field (bits 5:3) selecting the 3.3 V internal LDO output.
const CTRL1_VLDO_3V3: u8 = 0b100 << 3;

/// PU_CTRL value for "running": digital + analog + internal LDO + cycle start.
const PU_CTRL_RUNNING: u8 = PU_CTRL_PUD | PU_CTRL_PUA | PU_CTRL_AVDDS | PU_CTRL_CS;

const TARING_SAMPLES: usize = 16;
const CALIBRATION_SAMPLES: usize = 100;
const POWER_UP_POLL_ATTEMPTS: usize = 100;
const OFFSET_CAL_POLL_ATTEMPTS: usize = 1000;
const DATA_READY_POLL_ATTEMPTS: usize = 400;
const DATA_READY_POLL_DELAY_US: u32 = 200;

/// PGA gain applied to the load-cell signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Gain {
    X1 = 0,
    X2 = 1,
    X4 = 2,
    X8 = 3,
    X16 = 4,
    X32 = 5,
    X64 = 6,
    X128 = 7,
}

/// Output data rate (samples per second).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SampleRate {
    Sps10 = 0,
    Sps20 = 1,
    Sps40 = 2,
    Sps80 = 3,
    Sps320 = 7,
}

impl SampleRate {
    /// Nominal samples per second, for the acquisition→report rate maths.
    pub const fn samples_per_second(self) -> u32 {
        match self {
            SampleRate::Sps10 => 10,
            SampleRate::Sps20 => 20,
            SampleRate::Sps40 => 40,
            SampleRate::Sps80 => 80,
            SampleRate::Sps320 => 320,
        }
    }
}

/// Compile-time NAU7802 configuration.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// PGA gain (128 suits most strain-gauge load cells).
    pub gain: Gain,
    /// Output data rate.
    pub rate: SampleRate,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            gain: Gain::X128,
            rate: SampleRate::Sps80,
        }
    }
}

/// The `CTRL1` byte for a given gain (3.3 V LDO, gain in bits 2:0).
fn ctrl1_byte(gain: Gain) -> u8 {
    CTRL1_VLDO_3V3 | gain as u8
}

/// The `CTRL2` byte for a given rate (conversion-rate select in bits 6:4).
fn ctrl2_byte(rate: SampleRate) -> u8 {
    (rate as u8) << 4
}

/// Errors returned by the NAU7802 driver.
#[derive(Debug)]
pub enum Nau7802Error<E> {
    /// Underlying I2C bus error.
    I2c(E),
    /// A calibration store (flash) error.
    Calibration(CalibrationError),
    /// The device never signalled data-ready within the polling budget.
    NotReady,
    /// The device never signalled power-up-ready within the polling budget.
    PowerUpTimeout,
    /// The internal offset calibration reported an error or never completed.
    OffsetCalibrationFailed,
}

impl<E> From<CalibrationError> for Nau7802Error<E> {
    fn from(error: CalibrationError) -> Self {
        Nau7802Error::Calibration(error)
    }
}

/// NAU7802 driver over an async I2C bus.
pub struct Nau7802<I, D, S> {
    i2c: I,
    delay: D,
    address: u8,
    calibration: Calibration<S>,
}

impl<I, D, S, E> Nau7802<I, D, S>
where
    I: I2c<Error = E>,
    D: DelayNs,
    S: Storage,
{
    /// Create and initialise a NAU7802 at the given address.
    ///
    /// Runs the reset / power-up / configure / internal-offset-calibration
    /// sequence and starts continuous conversions.
    pub async fn new(
        i2c: I,
        delay: D,
        address: u8,
        config: Config,
        storage: S,
        sector_size: u32,
    ) -> Result<Self, Nau7802Error<E>> {
        let calibration = Calibration::new(storage, sector_size, DEFAULT_CALIBRATION_FACTOR);
        let mut device = Self {
            i2c,
            delay,
            address,
            calibration,
        };
        device.init(config).await?;
        Ok(device)
    }

    async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Nau7802Error<E>> {
        self.i2c
            .write(self.address, &[reg, value])
            .await
            .map_err(Nau7802Error::I2c)
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, Nau7802Error<E>> {
        let mut buffer = [0u8; 1];
        self.i2c
            .write_read(self.address, &[reg], &mut buffer)
            .await
            .map_err(Nau7802Error::I2c)?;
        Ok(buffer[0])
    }

    async fn init(&mut self, config: Config) -> Result<(), Nau7802Error<E>> {
        // Reset the whole device, then release the reset.
        self.write_reg(REG_PU_CTRL, PU_CTRL_RR).await?;
        self.write_reg(REG_PU_CTRL, 0).await?;

        // Power up the digital section and wait for the power-up-ready flag.
        self.write_reg(REG_PU_CTRL, PU_CTRL_PUD).await?;
        let mut powered = false;
        for _ in 0..POWER_UP_POLL_ATTEMPTS {
            if self.read_reg(REG_PU_CTRL).await? & PU_CTRL_PUR != 0 {
                powered = true;
                break;
            }
            self.delay.delay_us(100).await;
        }
        if !powered {
            return Err(Nau7802Error::PowerUpTimeout);
        }

        // Power up analog with the internal LDO, then set gain and rate.
        self.write_reg(REG_PU_CTRL, PU_CTRL_PUD | PU_CTRL_PUA | PU_CTRL_AVDDS)
            .await?;
        self.write_reg(REG_CTRL1, ctrl1_byte(config.gain)).await?;
        self.write_reg(REG_CTRL2, ctrl2_byte(config.rate)).await?;

        // Kick off the internal offset calibration and wait for it to finish.
        self.write_reg(REG_CTRL2, ctrl2_byte(config.rate) | CTRL2_CALS)
            .await?;
        let mut calibrated = false;
        for _ in 0..OFFSET_CAL_POLL_ATTEMPTS {
            let ctrl2 = self.read_reg(REG_CTRL2).await?;
            if ctrl2 & CTRL2_CALS == 0 {
                if ctrl2 & CTRL2_CAL_ERR != 0 {
                    return Err(Nau7802Error::OffsetCalibrationFailed);
                }
                calibrated = true;
                break;
            }
            self.delay.delay_us(1000).await;
        }
        if !calibrated {
            return Err(Nau7802Error::OffsetCalibrationFailed);
        }

        // Start continuous conversions.
        self.write_reg(REG_PU_CTRL, PU_CTRL_RUNNING).await
    }

    /// Poll until a sample is ready, then read the 24-bit result.
    async fn read_conversion(&mut self) -> Result<i32, Nau7802Error<E>> {
        for _ in 0..DATA_READY_POLL_ATTEMPTS {
            if self.read_reg(REG_PU_CTRL).await? & PU_CTRL_CR != 0 {
                let mut buffer = [0u8; 3];
                self.i2c
                    .write_read(self.address, &[REG_ADCO_B2], &mut buffer)
                    .await
                    .map_err(Nau7802Error::I2c)?;
                return Ok(assemble_i24(buffer));
            }
            self.delay.delay_us(DATA_READY_POLL_DELAY_US).await;
        }
        Err(Nau7802Error::NotReady)
    }

    async fn average_raw(&mut self, samples: usize) -> Result<f32, Nau7802Error<E>> {
        let mut total = 0.0f32;
        for _ in 0..samples {
            total += self.read_conversion().await? as f32;
        }
        Ok(total / samples as f32)
    }

    async fn set_running(&mut self, running: bool) -> Result<(), Nau7802Error<E>> {
        let value = if running { PU_CTRL_RUNNING } else { 0 };
        self.write_reg(REG_PU_CTRL, value).await
    }
}

impl<I, D, S, E> LoadCell for Nau7802<I, D, S>
where
    I: I2c<Error = E>,
    D: DelayNs,
    S: Storage,
    E: core::fmt::Debug,
{
    type Error = Nau7802Error<E>;

    async fn read_raw(&mut self) -> Result<i32, Self::Error> {
        self.read_conversion().await
    }

    fn to_kg(&self, raw: i32) -> f32 {
        self.calibration.to_kg(raw)
    }

    async fn tare(&mut self) -> Result<(), Self::Error> {
        let average = self.average_raw(TARING_SAMPLES).await?;
        self.calibration.set_tare(average as i32);
        Ok(())
    }

    async fn perform_calibration(&mut self) -> Result<f32, Self::Error> {
        self.average_raw(CALIBRATION_SAMPLES).await
    }

    fn apply_multi_point_calibration(&mut self, points: &[(f32, f32)]) -> bool {
        self.calibration.apply_points(points).is_ok()
    }

    fn current_calibration_factor(&self) -> f32 {
        self.calibration.factor()
    }

    fn is_uncalibrated(&self) -> bool {
        self.calibration.is_uncalibrated()
    }

    fn get_calibration_factor(&mut self) -> Result<f32, Self::Error> {
        Ok(self.calibration.stored_factor()?)
    }

    fn default_calibration_factor(&mut self) -> Result<(), Self::Error> {
        self.calibration.reset_to_default()?;
        Ok(())
    }

    async fn power_up(&mut self) -> Result<(), Self::Error> {
        self.set_running(true).await
    }

    async fn power_down(&mut self) -> Result<(), Self::Error> {
        self.set_running(false).await
    }
}

#[cfg(test)]
mod tests {
    use embedded_hal_mock::eh1::{
        delay::NoopDelay,
        i2c::{Mock as I2cMock, Transaction as I2cTransaction},
    };

    use super::*;
    use crate::test_util::MemStorage;

    /// Build a driver around a mock bus without running the init sequence, so a
    /// test can pin exactly the transactions it cares about.
    fn device(i2c: I2cMock) -> Nau7802<I2cMock, NoopDelay, MemStorage> {
        Nau7802 {
            i2c,
            delay: NoopDelay::new(),
            address: DEFAULT_ADDRESS,
            calibration: Calibration::new(
                MemStorage::new(),
                MemStorage::SECTOR,
                DEFAULT_CALIBRATION_FACTOR,
            ),
        }
    }

    #[test]
    fn config_bytes_encode_gain_and_rate() {
        // 3.3 V LDO (0b100 << 3 = 0x20) | gain 128 (0b111).
        assert_eq!(ctrl1_byte(Gain::X128), 0x27);
        assert_eq!(ctrl1_byte(Gain::X1), 0x20);
        // Conversion-rate select in bits 6:4.
        assert_eq!(ctrl2_byte(SampleRate::Sps320), 0x70);
        assert_eq!(ctrl2_byte(SampleRate::Sps80), 0x30);
        assert_eq!(ctrl2_byte(SampleRate::Sps10), 0x00);
    }

    #[test]
    fn read_conversion_polls_for_ready_then_reads_result() {
        let expected = [
            // First poll: data not ready.
            I2cTransaction::write_read(DEFAULT_ADDRESS, vec![REG_PU_CTRL], vec![0x00]),
            // Second poll: cycle-ready set.
            I2cTransaction::write_read(DEFAULT_ADDRESS, vec![REG_PU_CTRL], vec![PU_CTRL_CR]),
            // Read the 24-bit result.
            I2cTransaction::write_read(DEFAULT_ADDRESS, vec![REG_ADCO_B2], vec![0x12, 0x34, 0x56]),
        ];
        let mut dev = device(I2cMock::new(&expected));
        let raw = pollster::block_on(dev.read_conversion()).unwrap();
        assert_eq!(raw, 0x0012_3456);
        dev.i2c.done();
    }

    #[test]
    fn read_calibrated_applies_tare_and_factor() {
        let expected = [
            I2cTransaction::write_read(DEFAULT_ADDRESS, vec![REG_PU_CTRL], vec![PU_CTRL_CR]),
            I2cTransaction::write_read(DEFAULT_ADDRESS, vec![REG_ADCO_B2], vec![0x00, 0x07, 0xD0]),
        ];
        let mut dev = device(I2cMock::new(&expected));
        // tare = 1000 counts, factor = default 0.08 g/count.
        dev.calibration.set_tare(1000);
        dev.calibration.update_factor(0.08).unwrap();
        // Raw 0x0007D0 = 2000 counts; (2000 - 1000) * 0.08 g = 80 g = 0.08 kg.
        let kg = pollster::block_on(dev.read_calibrated()).unwrap();
        assert!((kg - 0.08).abs() < 1e-6, "got {kg}");
        dev.i2c.done();
    }

    #[test]
    fn power_down_then_up_writes_pu_ctrl() {
        let expected = [
            I2cTransaction::write(DEFAULT_ADDRESS, vec![REG_PU_CTRL, 0x00]),
            I2cTransaction::write(DEFAULT_ADDRESS, vec![REG_PU_CTRL, PU_CTRL_RUNNING]),
        ];
        let mut dev = device(I2cMock::new(&expected));
        pollster::block_on(dev.power_down()).unwrap();
        pollster::block_on(dev.power_up()).unwrap();
        dev.i2c.done();
    }
}
