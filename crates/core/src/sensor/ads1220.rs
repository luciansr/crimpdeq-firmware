//! ADS1220 24-bit SPI load-cell ADC driver, wired **ratiometrically**.
//!
//! The reference is the bridge excitation itself (external REFP0/REFN0), so the
//! measurement tracks supply variation and cancels it. Generic over an async
//! SPI device, a data-ready input pin, an async delay, and a flash-backed
//! [`Calibration`] store, so it is unit-tested on the host with a mock bus.

use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use embedded_storage::Storage;

use super::{LoadCell, assemble_i24, ready::DataReady};
use crate::calibration::{Calibration, CalibrationError};

// SPI commands.
const CMD_RESET: u8 = 0x06;
const CMD_START: u8 = 0x08;
const CMD_POWERDOWN: u8 = 0x02;
/// WREG writing 4 registers starting at register 0: `0100 rrnn` = `0x40 | 0<<2 | (4-1)`.
const CMD_WREG_ALL: u8 = 0x40 | (4 - 1);

/// Register 2, ratiometric: external reference on REFP0/REFN0 (VREF = 0b01).
const REG2_RATIOMETRIC: u8 = 0b01 << 6;
/// Register 2, `PSW`: let the converter switch the bridge's low side.
///
/// With this set, the switch between AIN3/REFN1 and AVSS closes on `START` and
/// opens on `POWERDOWN`. A bridge whose E- returns through AIN3/REFN1 is then
/// powered only while the converter runs; one tied straight to ground draws
/// milliamps for as long as the 3V3 rail is up, System OFF included. On a board
/// wired that second way the bit switches a pin with nothing on it, so one image
/// serves both.
const REG2_BRIDGE_SWITCH: u8 = 1 << 3;
/// Register 3: default (no IDAC, DRDY on the dedicated pin).
const REG3_DEFAULT: u8 = 0x00;

/// Rated capacity of the load cell the default factor is characterised against.
///
/// The cell salvaged from a **WeiHeng WH-C100** hanging scale, rated 150 kg,
/// which is what this firmware is built around. Documented here because nothing
/// in the repo named a load cell at all before, and that absence is how the
/// default factor became folklore.
pub const CELL_CAPACITY_KG: f32 = 150.0;

/// Rated output of that cell, in mV/V — **back-derived, not from a datasheet**.
///
/// WeiHeng publish nothing for the cell inside a WH-C100, so this is what the
/// HX711's empirically fitted factor implies: at gain 64 the fitted 0.08 g/count
/// works out to 12 500 counts/kg, and
///
/// ```text
/// counts_per_kg = (S / 1000) * 128 * 2^23 / capacity_kg
///        12_500 = (S / 1000) * 128 * 8_388_608 / 150   ->   S = 1.75 mV/V
/// ```
///
/// which is an unremarkable figure for a cheap bridge and sits where you would
/// expect between the common 1.0 and 2.0 ratings. It is recorded for
/// cross-checking, not relied on: the default below needs no sensitivity at all.
pub const CELL_SENSITIVITY_MV_PER_V: f32 = 1.75;

/// Grams per raw count for an uncalibrated ADS1220.
///
/// # Where this number comes from
///
/// It is an **empirical fit against the WH-C100 cell**, which is what makes it
/// better grounded than anything derived: the manufacturer publishes no
/// sensitivity, so a figure computed from a nominal mV/V would have been an
/// invention dressed as arithmetic.
///
/// The fit was taken on a different front end, and transfers because the two
/// span the same differential range for the same excitation:
///
/// ```text
/// this driver, gain 128:    FS = +-VREF / 128       = +-AVDD/128
/// a 0.5-scaled front end
/// at gain 64:               FS = +-0.5 * AVDD / 64  = +-AVDD/128
/// ```
///
/// The `AVDD/128` here is because the reference *is* the bridge excitation —
/// that is what the ratiometric wiring buys. Both map that span to +-2^23
/// counts, and in both the excitation cancels out of the measurement entirely,
/// so the same cell yields the same counts per kilogram either way.
///
/// The value is written out rather than borrowed from the other driver: they are
/// equal today because of the gains each happens to use, not because one depends
/// on the other, and a production image should not carry a second driver's
/// constants to explain its own. `sensor::tests` checks the two agree, which is
/// where a claim about *both* front ends belongs.
///
/// **An earlier version of this constant was 0.04657**, derived from an assumed
/// 100 kg 2.0 mV/V cell. Both assumptions were wrong, and so was the reasoning —
/// it treated the two front ends as needing different factors when the arithmetic
/// says they need the same one.
///
/// Still only a starting point: a fitted factor belongs to the individual cell it
/// was fitted against, so a device on this reports
/// [`Calibration::is_uncalibrated`].
pub const DEFAULT_CALIBRATION_FACTOR: f32 = 0.08;

const TARING_SAMPLES: usize = 16;
const CALIBRATION_SAMPLES: usize = 100;
const RESET_DELAY_US: u32 = 500;
/// How long the bridge is given to settle after its supply is switched on.
///
/// Generous against the electrical time constants (a 1 kOhm / 100 nF input
/// filter settles in about a millisecond). It does not cover the cell warming
/// up, which is slower and shows as a small drift instead.
const BRIDGE_SETTLE_US: u32 = 10_000;
/// Readiness waits before a conversion is declared lost.
///
/// With the portable polling implementation this is 4000 x 50 us = 200 ms; with
/// an edge wait each attempt is one edge plus its own timeout. Either way it is
/// a bounded budget, so an absent or unpowered converter reports `NotReady`
/// rather than hanging — and since `new` writes registers to a bus that always
/// "succeeds", a missing chip is the ordinary case here, not an exotic one.
const DATA_READY_ATTEMPTS: usize = 4000;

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
/// Normal clocks the ΔΣ modulator at 256 kHz; turbo doubles it to 512 kHz and
/// with it every rate the `DR` field selects. Duty-cycle mode (`0b01`), which
/// quarters it, is not offered.
///
/// **The mode is not a free choice alongside the rate.** The same `DR` code
/// means a different number of samples per second in each, so pairing them is
/// how you get a build whose `ADC_RATE_HZ` and actual converter disagree.
/// [`SampleRate`] therefore carries both, and neither of these is ever selected
/// on its own.
const MODE_NORMAL: u8 = 0b00;
const MODE_TURBO: u8 = 0b10;

/// Output data rate, as the (`MODE[1:0]`, `DR[2:0]`) pair producing it.
///
/// # Why turbo is here
///
/// This driver used to be normal-mode only, on the reasoning that turbo doubles
/// the analog supply current for rates the design did not need. That was the
/// wrong way round for a load cell: what turbo actually buys at a *fixed* output
/// rate is oversampling ratio, and OSR is the whole noise story.
///
/// Turbo at 350 SPS runs the modulator at 512 kHz for an OSR of ~1463 — the same
/// as *normal mode at 175 SPS* — so its noise matches normal-175 rather than
/// normal-330, roughly a 1.4x improvement, while giving slightly more bandwidth
/// than 330. The price is the analog supply current roughly doubling (order
/// 400 µA against 200 µA at gain 128), which is small beside the radio.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SampleRate {
    /// 90 SPS, normal mode: `MODE = 0b00`, `DR = 0b010`.
    Sps90,
    /// 330 SPS, normal mode: `MODE = 0b00`, `DR = 0b100`.
    Sps330,
    /// 1000 SPS, normal mode: `MODE = 0b00`, `DR = 0b110` — the fastest normal rate.
    Sps1000,
    /// 350 SPS, turbo mode: `MODE = 0b10`, `DR = 0b011`.
    ///
    /// The best operating point this driver offers for a hangboard. The turbo
    /// ladder is the normal one doubled, so `DR = 0b011` — normal mode's
    /// 175 SPS — is 350 SPS here. Fast enough to resolve the rise of a maximal
    /// pull, and quieter than normal mode's neighbouring 330 SPS for the reason
    /// in the type's own docs.
    Sps350Turbo,
}

impl SampleRate {
    /// Nominal samples per second, for the acquisition→report rate maths.
    pub const fn samples_per_second(self) -> u32 {
        match self {
            SampleRate::Sps90 => 90,
            SampleRate::Sps330 => 330,
            SampleRate::Sps1000 => 1000,
            SampleRate::Sps350Turbo => 350,
        }
    }

    /// The `DR[2:0]` code, which only means a rate together with [`Self::mode`].
    const fn dr_code(self) -> u8 {
        match self {
            SampleRate::Sps90 => 0b010,
            SampleRate::Sps330 => 0b100,
            SampleRate::Sps1000 => 0b110,
            SampleRate::Sps350Turbo => 0b011,
        }
    }

    /// The `MODE[1:0]` field this rate is defined against.
    const fn mode(self) -> u8 {
        match self {
            SampleRate::Sps90 | SampleRate::Sps330 | SampleRate::Sps1000 => MODE_NORMAL,
            SampleRate::Sps350Turbo => MODE_TURBO,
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
///
/// Both fields come from the one [`SampleRate`], so a rate cannot be written
/// against the wrong modulator clock.
fn reg1_byte(rate: SampleRate) -> u8 {
    (rate.dr_code() << 5) | (rate.mode() << 3) | 0x04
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

/// ADS1220 driver over an async SPI device with a data-ready signal.
///
/// The readiness signal is a [`DataReady`] rather than a bare input pin, so a
/// board can supply an interrupt-backed edge wait while host tests keep the
/// portable [`PolledReady`](super::ready::PolledReady) against a mock pin.
pub struct Ads1220<SPI, RDY, D, S> {
    spi: SPI,
    ready: RDY,
    delay: D,
    calibration: Calibration<S>,
}

impl<SPI, RDY, D, S, SpiE, PinE> Ads1220<SPI, RDY, D, S>
where
    SPI: SpiDevice<u8, Error = SpiE>,
    RDY: DataReady<Error = PinE>,
    D: DelayNs,
    S: Storage,
{
    /// Create and initialise an ADS1220 in ratiometric, continuous-conversion mode.
    pub async fn new(
        spi: SPI,
        ready: RDY,
        delay: D,
        config: Config,
        storage: S,
        sector_size: u32,
    ) -> Result<Self, Ads1220Error<SpiE, PinE>> {
        let calibration = Calibration::new(storage, sector_size, DEFAULT_CALIBRATION_FACTOR);
        let mut device = Self {
            spi,
            ready,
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
                REG2_RATIOMETRIC | REG2_BRIDGE_SWITCH,
                REG3_DEFAULT,
            ])
            .await
            .map_err(Ads1220Error::Spi)?;

        self.start_conversions().await
    }

    /// Power the bridge and begin continuous conversions on a settled signal.
    ///
    /// `START` twice, on purpose. The first closes the bridge switch, and also
    /// starts converting while the bridge is still coming up; the second resets
    /// the digital filter, so no conversion that saw the transient is ever read.
    async fn start_conversions(&mut self) -> Result<(), Ads1220Error<SpiE, PinE>> {
        self.command(CMD_START).await?;
        self.delay.delay_us(BRIDGE_SETTLE_US).await;
        self.command(CMD_START).await
    }

    /// Wait for a conversion, then clock out the 24-bit result.
    ///
    /// In continuous-conversion mode (`CM = 1`) the result is read by clocking
    /// out 24 bits with no `RDATA` command, provided the read starts after the
    /// ready signal.
    async fn read_conversion(&mut self) -> Result<i32, Ads1220Error<SpiE, PinE>> {
        if !self
            .ready
            .wait_ready(DATA_READY_ATTEMPTS)
            .await
            .map_err(Ads1220Error::Pin)?
        {
            return Err(Ads1220Error::NotReady);
        }
        let mut buffer = [0u8; 3];
        self.spi
            .read(&mut buffer)
            .await
            .map_err(Ads1220Error::Spi)?;
        Ok(assemble_i24(buffer))
    }

    async fn average_raw(&mut self, samples: usize) -> Result<f32, Ads1220Error<SpiE, PinE>> {
        let mut total = 0.0f32;
        for _ in 0..samples {
            total += self.read_conversion().await? as f32;
        }
        Ok(total / samples as f32)
    }
}

impl<SPI, RDY, D, S, SpiE, PinE> LoadCell for Ads1220<SPI, RDY, D, S>
where
    SPI: SpiDevice<u8, Error = SpiE>,
    RDY: DataReady<Error = PinE>,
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
        // `POWERDOWN` keeps the registers, so there is nothing to rewrite.
        self.start_conversions().await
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

    use super::{super::ready::PolledReady, *};
    use crate::test_util::MemStorage;

    /// The portable readiness implementation, which is what makes this driver
    /// testable on a laptop at all: a mock pin plus a no-op delay.
    type TestReady = PolledReady<PinMock, NoopDelay>;

    fn device(
        spi: SpiMock<u8>,
        drdy: PinMock,
    ) -> Ads1220<SpiMock<u8>, TestReady, NoopDelay, MemStorage> {
        Ads1220 {
            spi,
            ready: PolledReady::new(drdy, NoopDelay::new()),
            delay: NoopDelay::new(),
            calibration: Calibration::new(
                MemStorage::new(),
                MemStorage::SECTOR,
                DEFAULT_CALIBRATION_FACTOR,
            ),
        }
    }

    #[test]
    fn config_registers_encode_gain_rate_and_ratiometric_ref() {
        // MUX AIN0/AIN1 (0), gain 128 (0b111) in bits 3:1, PGA enabled.
        assert_eq!(reg0_byte(Gain::X128), 0x0E);
        assert_eq!(reg0_byte(Gain::X1), 0x00);
        // Data rate in bits 7:5, mode in 4:3, continuous conversion (CM = 1).
        assert_eq!(reg1_byte(SampleRate::Sps90), 0x44);
        assert_eq!(reg1_byte(SampleRate::Sps330), 0x84);
        assert_eq!(reg1_byte(SampleRate::Sps1000), 0xC4);
        // Turbo: DR 0b011 << 5 | MODE 0b10 << 3 | CM.
        assert_eq!(reg1_byte(SampleRate::Sps350Turbo), 0x74);
        // External reference REFP0/REFN0 -> ratiometric.
        assert_eq!(REG2_RATIOMETRIC, 0x40);
        // PSW is bit 3; bits 2:0 (IDAC) and 5:4 (50/60 Hz) stay clear.
        assert_eq!(REG2_RATIOMETRIC | REG2_BRIDGE_SWITCH, 0x48);
    }

    /// The bridge switch has to be configured before the first `START`, because
    /// `START` is what closes it.
    #[test]
    fn init_enables_the_bridge_switch_and_restarts_on_a_settled_bridge() {
        let write = |bytes: Vec<u8>| {
            [
                SpiTransaction::transaction_start(),
                SpiTransaction::write_vec(bytes),
                SpiTransaction::transaction_end(),
            ]
        };
        let expected: Vec<_> = [
            write(vec![CMD_RESET]),
            write(vec![CMD_WREG_ALL, 0x0E, 0x74, 0x48, 0x00]),
            write(vec![CMD_START]),
            write(vec![CMD_START]),
        ]
        .concat();
        let mut dev = device(SpiMock::new(&expected), PinMock::new(&[]));
        pollster::block_on(dev.init(Config {
            gain: Gain::X128,
            rate: SampleRate::Sps350Turbo,
        }))
        .unwrap();
        dev.spi.done();
        dev.ready.pin_mut().done();
    }

    /// Register 1 is `DR[2:0] << 5 | MODE[1:0] << 3 | CM << 2 | TS << 1 | BCS`
    /// (ADS1220 datasheet, configuration register 1). Pin every field, so a
    /// future rate addition cannot silently disturb the mode or conversion bits.
    #[test]
    fn register_one_fields_match_the_datasheet_layout() {
        for (rate, dr, mode, sps) in [
            (SampleRate::Sps90, 0b010u8, MODE_NORMAL, 90u32),
            (SampleRate::Sps330, 0b100, MODE_NORMAL, 330),
            (SampleRate::Sps1000, 0b110, MODE_NORMAL, 1000),
            (SampleRate::Sps350Turbo, 0b011, MODE_TURBO, 350),
        ] {
            let byte = reg1_byte(rate);
            assert_eq!(byte >> 5, dr, "DR bits for {rate:?}");
            assert_eq!((byte >> 3) & 0b11, mode, "MODE bits for {rate:?}");
            assert_eq!((byte >> 2) & 0b1, 1, "CM (continuous) for {rate:?}");
            assert_eq!(byte & 0b11, 0, "TS/BCS must stay off for {rate:?}");
            assert_eq!(rate.samples_per_second(), sps);
        }
    }

    /// The turbo ladder is the normal one doubled, and that relationship is what
    /// makes `DR = 0b011` mean 350 SPS rather than the 175 it means in normal
    /// mode. Getting it wrong gives a build whose `ADC_RATE_HZ` is exactly half
    /// or double the converter's — which produces perfectly spaced, perfectly
    /// monotonic timestamps at the wrong rate, and nothing anywhere errors.
    #[test]
    fn turbo_doubles_the_rate_its_dr_code_means_in_normal_mode() {
        // Normal-mode DR 0b011 is 175 SPS; the same code in turbo is 350.
        assert_eq!(SampleRate::Sps350Turbo.dr_code(), 0b011);
        assert_eq!(SampleRate::Sps350Turbo.samples_per_second(), 2 * 175);
        assert_eq!(SampleRate::Sps350Turbo.mode(), MODE_TURBO);
        // And nothing else moved to turbo by accident.
        for rate in [SampleRate::Sps90, SampleRate::Sps330, SampleRate::Sps1000] {
            assert_eq!(rate.mode(), MODE_NORMAL, "{rate:?} must stay normal");
        }
    }

    /// The recorded sensitivity is a cross-check on the fitted factor, so it has
    /// to actually reproduce it. If someone edits the cell's capacity without
    /// revisiting the rest, this is what says so.
    #[test]
    fn the_recorded_cell_reproduces_the_fitted_factor() {
        let counts_per_kg =
            (CELL_SENSITIVITY_MV_PER_V / 1000.0) * 128.0 * (1u32 << 23) as f32 / CELL_CAPACITY_KG;
        let implied = 1000.0 / counts_per_kg;
        assert!(
            (implied - DEFAULT_CALIBRATION_FACTOR).abs() < 0.005,
            "a {CELL_SENSITIVITY_MV_PER_V} mV/V, {CELL_CAPACITY_KG} kg cell implies \
             {implied} g/count, but the default is {DEFAULT_CALIBRATION_FACTOR}"
        );
    }

    /// A board with blank calibration flash is *uncalibrated*, and has to say so.
    #[test]
    fn a_blank_flash_leaves_the_driver_uncalibrated_until_a_fit_lands() {
        let mut dev = device(SpiMock::new(&[]), PinMock::new(&[]));
        assert!(dev.calibration.is_uncalibrated());
        assert_eq!(dev.calibration.factor(), DEFAULT_CALIBRATION_FACTOR);

        dev.calibration.update_factor(0.05).unwrap();
        assert!(!dev.calibration.is_uncalibrated());

        // Restoring the default is not a calibration either.
        dev.calibration.reset_to_default().unwrap();
        assert!(dev.calibration.is_uncalibrated());
        assert_eq!(dev.calibration.factor(), DEFAULT_CALIBRATION_FACTOR);

        dev.spi.done();
        dev.ready.pin_mut().done();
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
        dev.ready.pin_mut().done();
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
        dev.ready.pin_mut().done();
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
            SpiTransaction::transaction_start(),
            SpiTransaction::write_vec(vec![CMD_START]),
            SpiTransaction::transaction_end(),
        ]);
        let drdy = PinMock::new(&[]);
        let mut dev = device(spi, drdy);
        pollster::block_on(dev.power_down()).unwrap();
        pollster::block_on(dev.power_up()).unwrap();
        dev.spi.done();
        dev.ready.pin_mut().done();
    }
}
