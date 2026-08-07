//! ADS1220 24-bit SPI load-cell ADC driver, wired **ratiometrically**.
//!
//! The reference is the bridge excitation itself (external REFP0/REFN0), so the
//! measurement tracks supply variation and cancels it. Generic over an async
//! SPI device, a data-ready input pin, an async delay, and a flash-backed
//! [`Calibration`] store, so it is unit-tested on the host with a mock bus.

use embedded_hal::digital::InputPin;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use embedded_storage::Storage;

use super::{LoadCell, assemble_i24};
use crate::calibration::{Calibration, CalibrationError};

// SPI commands.
const CMD_RESET: u8 = 0x06;
const CMD_START: u8 = 0x08;
const CMD_POWERDOWN: u8 = 0x02;
/// WREG writing 4 registers starting at register 0: `0100 rrnn` = `0x40 | 0<<2 | (4-1)`.
const CMD_WREG_ALL: u8 = 0x40 | (4 - 1);

/// Register 2, ratiometric: external reference on REFP0/REFN0 (VREF = 0b01).
const REG2_RATIOMETRIC: u8 = 0b01 << 6;
/// Register 3: default (no IDAC, DRDY on the dedicated pin).
const REG3_DEFAULT: u8 = 0x00;

const TARING_SAMPLES: usize = 16;
const CALIBRATION_SAMPLES: usize = 100;
const RESET_DELAY_US: u32 = 500;
const DATA_READY_POLL_ATTEMPTS: usize = 4000;
const DATA_READY_POLL_DELAY_US: u32 = 50;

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

/// `MODE[1:0]` in configuration register 1 — the modulator clock, which scales
/// the whole data-rate ladder.
///
/// The driver runs in normal mode only. Turbo (`0b10`, 512 kHz modulator) would
/// double every rate to a 2000 SPS maximum, but it also doubles the analog power
/// and halves the per-sample settling, and this design deliberately tops out at
/// 1000 SPS. The field is still written explicitly so register 1 is fully
/// specified rather than relying on a reset default.
const MODE_NORMAL: u8 = 0b00;

/// Output data rate (samples per second), as the `DR[2:0]` code producing it.
///
/// Normal mode only — see [`MODE_NORMAL`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SampleRate {
    /// 90 SPS: `DR = 0b010`.
    Sps90 = 0b010,
    /// 330 SPS: `DR = 0b100`.
    ///
    /// The middle of the ladder, and the useful one for a hangboard: fast
    /// enough to resolve the rise of a maximal pull, slow enough that the
    /// converter's own noise is still well below a strain gauge's.
    Sps330 = 0b100,
    /// 1000 SPS: `DR = 0b110` — the fastest rate the driver allows.
    Sps1000 = 0b110,
}

impl SampleRate {
    /// Nominal samples per second, for the acquisition→report rate maths.
    pub const fn samples_per_second(self) -> u32 {
        match self {
            SampleRate::Sps90 => 90,
            SampleRate::Sps330 => 330,
            SampleRate::Sps1000 => 1000,
        }
    }
}

/// Compile-time ADS1220 configuration.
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
            rate: SampleRate::Sps90,
        }
    }
}

/// Register 0: MUX = AIN0/AIN1 (0b0000), gain in bits 3:1, PGA enabled.
fn reg0_byte(gain: Gain) -> u8 {
    (gain as u8) << 1
}

/// Register 1: `DR[2:0]` in bits 7:5, `MODE[1:0]` in bits 4:3, continuous
/// conversion (`CM` = 1, bit 2); `TS` and `BCS` stay off.
fn reg1_byte(rate: SampleRate) -> u8 {
    ((rate as u8) << 5) | (MODE_NORMAL << 3) | 0x04
}

/// Errors returned by the ADS1220 driver.
#[derive(Debug)]
pub enum Ads1220Error<SpiE, PinE> {
    /// Underlying SPI error.
    Spi(SpiE),
    /// Data-ready pin error.
    Pin(PinE),
    /// A calibration store (flash) error.
    Calibration(CalibrationError),
    /// The device never signalled data-ready within the polling budget.
    NotReady,
}

impl<SpiE, PinE> From<CalibrationError> for Ads1220Error<SpiE, PinE> {
    fn from(error: CalibrationError) -> Self {
        Ads1220Error::Calibration(error)
    }
}

/// ADS1220 driver over an async SPI device with a data-ready pin.
pub struct Ads1220<SPI, DRDY, D, S> {
    spi: SPI,
    drdy: DRDY,
    delay: D,
    calibration: Calibration<S>,
}

impl<SPI, DRDY, D, S, SpiE, PinE> Ads1220<SPI, DRDY, D, S>
where
    SPI: SpiDevice<u8, Error = SpiE>,
    DRDY: InputPin<Error = PinE>,
    D: DelayNs,
    S: Storage,
{
    /// Create and initialise an ADS1220 in ratiometric, continuous-conversion mode.
    pub async fn new(
        spi: SPI,
        drdy: DRDY,
        delay: D,
        config: Config,
        storage: S,
        sector_size: u32,
    ) -> Result<Self, Ads1220Error<SpiE, PinE>> {
        let calibration = Calibration::new(storage, sector_size);
        let mut device = Self {
            spi,
            drdy,
            delay,
            calibration,
        };
        device.init(config).await?;
        Ok(device)
    }

    async fn command(&mut self, command: u8) -> Result<(), Ads1220Error<SpiE, PinE>> {
        self.spi.write(&[command]).await.map_err(Ads1220Error::Spi)
    }

    async fn init(&mut self, config: Config) -> Result<(), Ads1220Error<SpiE, PinE>> {
        self.command(CMD_RESET).await?;
        self.delay.delay_us(RESET_DELAY_US).await;

        // Write all four configuration registers in one WREG.
        self.spi
            .write(&[
                CMD_WREG_ALL,
                reg0_byte(config.gain),
                reg1_byte(config.rate),
                REG2_RATIOMETRIC,
                REG3_DEFAULT,
            ])
            .await
            .map_err(Ads1220Error::Spi)?;

        // Begin continuous conversions.
        self.command(CMD_START).await
    }

    /// Poll the data-ready pin, then clock out the 24-bit result.
    async fn read_conversion(&mut self) -> Result<i32, Ads1220Error<SpiE, PinE>> {
        for _ in 0..DATA_READY_POLL_ATTEMPTS {
            if self.drdy.is_low().map_err(Ads1220Error::Pin)? {
                let mut buffer = [0u8; 3];
                self.spi
                    .read(&mut buffer)
                    .await
                    .map_err(Ads1220Error::Spi)?;
                return Ok(assemble_i24(buffer));
            }
            self.delay.delay_us(DATA_READY_POLL_DELAY_US).await;
        }
        Err(Ads1220Error::NotReady)
    }

    async fn average_raw(&mut self, samples: usize) -> Result<f32, Ads1220Error<SpiE, PinE>> {
        let mut total = 0.0f32;
        for _ in 0..samples {
            total += self.read_conversion().await? as f32;
        }
        Ok(total / samples as f32)
    }
}

impl<SPI, DRDY, D, S, SpiE, PinE> LoadCell for Ads1220<SPI, DRDY, D, S>
where
    SPI: SpiDevice<u8, Error = SpiE>,
    DRDY: InputPin<Error = PinE>,
    D: DelayNs,
    S: Storage,
    SpiE: core::fmt::Debug,
    PinE: core::fmt::Debug,
{
    type Error = Ads1220Error<SpiE, PinE>;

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

    fn get_calibration_factor(&mut self) -> Result<f32, Self::Error> {
        Ok(self.calibration.stored_factor()?)
    }

    fn default_calibration_factor(&mut self) -> Result<(), Self::Error> {
        self.calibration.reset_to_default()?;
        Ok(())
    }

    async fn power_up(&mut self) -> Result<(), Self::Error> {
        // Resume continuous conversions.
        self.command(CMD_START).await
    }

    async fn power_down(&mut self) -> Result<(), Self::Error> {
        self.command(CMD_POWERDOWN).await
    }
}

#[cfg(test)]
mod tests {
    use embedded_hal_mock::eh1::{
        delay::NoopDelay,
        digital::{Mock as PinMock, State as PinState, Transaction as PinTransaction},
        spi::{Mock as SpiMock, Transaction as SpiTransaction},
    };

    use super::*;
    use crate::test_util::MemStorage;

    fn device(
        spi: SpiMock<u8>,
        drdy: PinMock,
    ) -> Ads1220<SpiMock<u8>, PinMock, NoopDelay, MemStorage> {
        Ads1220 {
            spi,
            drdy,
            delay: NoopDelay::new(),
            calibration: Calibration::new(MemStorage::new(), MemStorage::SECTOR),
        }
    }

    #[test]
    fn config_registers_encode_gain_rate_and_ratiometric_ref() {
        // MUX AIN0/AIN1 (0), gain 128 (0b111) in bits 3:1, PGA enabled.
        assert_eq!(reg0_byte(Gain::X128), 0x0E);
        assert_eq!(reg0_byte(Gain::X1), 0x00);
        // Data rate in bits 7:5, normal mode + continuous conversion (CM = 1).
        assert_eq!(reg1_byte(SampleRate::Sps90), 0x44);
        assert_eq!(reg1_byte(SampleRate::Sps330), 0x84);
        assert_eq!(reg1_byte(SampleRate::Sps1000), 0xC4);
        // External reference REFP0/REFN0 -> ratiometric.
        assert_eq!(REG2_RATIOMETRIC, 0x40);
    }

    /// Register 1 is `DR[2:0] << 5 | MODE[1:0] << 3 | CM << 2 | TS << 1 | BCS`
    /// (ADS1220 datasheet, configuration register 1). Pin every field, so a
    /// future rate addition cannot silently disturb the mode or conversion bits.
    #[test]
    fn register_one_fields_match_the_datasheet_layout() {
        for (rate, dr, sps) in [
            (SampleRate::Sps90, 0b010u8, 90u32),
            (SampleRate::Sps330, 0b100, 330),
            (SampleRate::Sps1000, 0b110, 1000),
        ] {
            let byte = reg1_byte(rate);
            assert_eq!(byte >> 5, dr, "DR bits for {rate:?}");
            assert_eq!(
                (byte >> 3) & 0b11,
                MODE_NORMAL,
                "MODE must stay normal for {rate:?}"
            );
            assert_eq!((byte >> 2) & 0b1, 1, "CM (continuous) for {rate:?}");
            assert_eq!(byte & 0b11, 0, "TS/BCS must stay off for {rate:?}");
            assert_eq!(rate.samples_per_second(), sps);
        }
    }

    #[test]
    fn read_conversion_waits_for_drdy_then_clocks_out_the_sample() {
        // DRDY high (not ready) then low (ready).
        let drdy = PinMock::new(&[
            PinTransaction::get(PinState::High),
            PinTransaction::get(PinState::Low),
        ]);
        let spi = SpiMock::new(&[
            SpiTransaction::transaction_start(),
            SpiTransaction::read_vec(vec![0x12, 0x34, 0x56]),
            SpiTransaction::transaction_end(),
        ]);
        let mut dev = device(spi, drdy);
        let raw = pollster::block_on(dev.read_conversion()).unwrap();
        assert_eq!(raw, 0x0012_3456);
        dev.spi.done();
        dev.drdy.done();
    }

    #[test]
    fn read_calibrated_applies_tare_and_factor() {
        let drdy = PinMock::new(&[PinTransaction::get(PinState::Low)]);
        let spi = SpiMock::new(&[
            SpiTransaction::transaction_start(),
            SpiTransaction::read_vec(vec![0x00, 0x07, 0xD0]), // 2000 counts
            SpiTransaction::transaction_end(),
        ]);
        let mut dev = device(spi, drdy);
        dev.calibration.set_tare(1000);
        dev.calibration.update_factor(0.08).unwrap();
        // (2000 - 1000) * 0.08 g = 80 g = 0.08 kg.
        let kg = pollster::block_on(dev.read_calibrated()).unwrap();
        assert!((kg - 0.08).abs() < 1e-6, "got {kg}");
        dev.spi.done();
        dev.drdy.done();
    }

    #[test]
    fn power_down_and_up_issue_commands() {
        let spi = SpiMock::new(&[
            SpiTransaction::transaction_start(),
            SpiTransaction::write_vec(vec![CMD_POWERDOWN]),
            SpiTransaction::transaction_end(),
            SpiTransaction::transaction_start(),
            SpiTransaction::write_vec(vec![CMD_START]),
            SpiTransaction::transaction_end(),
        ]);
        let drdy = PinMock::new(&[]);
        let mut dev = device(spi, drdy);
        pollster::block_on(dev.power_down()).unwrap();
        pollster::block_on(dev.power_up()).unwrap();
        dev.spi.done();
        dev.drdy.done();
    }
}
