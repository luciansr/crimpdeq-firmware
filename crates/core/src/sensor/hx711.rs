//! HX711 24-bit load-cell ADC, clocked over two GPIOs.
//!
//! The odd one out among the drivers here, and worth saying why it belongs
//! anyway. The NAU7802 and ADS1220 are register parts on a standard bus; the
//! HX711 has no registers and no bus. It signals readiness by pulling its data
//! line low, then hands back 24 bits one per clock pulse, and the *number* of
//! extra pulses after those 24 selects the gain for the next conversion.
//!
//! That is still a protocol, and a protocol is not wiring. Two GPIOs are two
//! GPIOs on every controller — so this is generic over
//! [`InputPin`]/[`OutputPin`] exactly as its siblings are generic over I2C and
//! SPI, and it is unit-tested on the host against mock pins rather than only on
//! a board with a load cell bolted to it.
//!
//! # Two things about time
//!
//! **The bit timing blocks, deliberately.** A clock pulse is a microsecond;
//! there is nothing to await and no way to yield mid-sequence without the part
//! losing track of which bit it is on. That is also why the 24 reads sit inside
//! a [`critical_section`]: an interrupt landing between two pulses stretches one
//! of them, and a stretched pulse is a corrupted reading. `critical-section` is
//! a portable abstraction rather than a HAL — nRF and ESP32 both provide an
//! implementation, and `std` provides one for these tests — which is what makes
//! it admissible in a crate that must compile on a laptop.
//!
//! **The readiness wait suspends, always.** It is polled through the *async*
//! half of the delay, so the executor keeps running between polls — and the
//! yield comes *before* the check, so a data line that is already low cannot
//! produce a `read_raw` with no suspension point in it. Both halves of that
//! matter and the second is the subtle one; see
//! [`Hx711::wait_for_ready`](Hx711#method.wait_for_ready) for what goes wrong,
//! and [`super::paced`] for the time this codebase learned it the hard way.

use embedded_hal::digital::{InputPin, OutputPin};
use embedded_storage::Storage;

use super::{LoadCell, assemble_i24};
use crate::calibration::{Calibration, CalibrationError};

/// Grams per raw count for an uncalibrated HX711.
///
/// This is the value the upstream firmware shipped, fitted empirically against
/// its own cell at this driver's gain 64. It is kept exactly as it was — the
/// default HX711 build must behave as it always has — and named here rather
/// than in `crate::calibration` because grams per count is a property of *this*
/// front end, not a constant of the system. See
/// [`crate::calibration::DEFAULT_CALIBRATION_FACTOR`] for what assuming
/// otherwise cost the ADS1220.
pub const DEFAULT_CALIBRATION_FACTOR: f32 = 0.08;

/// The most negative reading the part can produce.
pub const HX711_MINIMUM: i32 = -(1 << 23);
/// The most positive reading the part can produce.
pub const HX711_MAXIMUM: i32 = (1 << 23) - 1;

/// Half a clock period, in microseconds.
const CLOCK_HALF_PERIOD_US: u32 = 1;
/// Bits in one conversion.
const DATA_BITS: usize = 24;
/// Settling time around a power-state change, in microseconds.
const POWER_SETTLE_US: u32 = 80;

/// How often the data line is sampled while waiting for a conversion.
///
/// At the part's nominal 80 SPS a conversion window is 12.5 ms, so this costs
/// under 1% of one in detection latency. It replaced an edge-triggered wait,
/// which was a `with_timeout` around an embassy GPIOTE future — neither of which
/// exists at this layer, and neither of which is something an `embedded-hal`
/// input pin can offer.
const READY_POLL_INTERVAL_US: u32 = 100;
/// Polls before a conversion is declared lost. 5000 x 100 us = 500 ms, the same
/// budget the embassy `with_timeout` used.
const READY_POLL_ATTEMPTS: usize = 5_000;

/// Readings averaged into a tare.
const TARING_SAMPLES: usize = 16;
/// Readings averaged into one calibration point.
const CALIBRATION_SAMPLES: usize = 100;

/// Errors returned by the HX711 driver.
#[derive(Debug, PartialEq, Eq)]
pub enum Hx711Error<E> {
    /// A GPIO error, from either pin.
    Pin(E),
    /// A calibration store (flash) error.
    Calibration(CalibrationError),
    /// The part never signalled a conversion within the polling budget.
    NotReady,
}

impl<E> From<CalibrationError> for Hx711Error<E> {
    fn from(error: CalibrationError) -> Self {
        Hx711Error::Calibration(error)
    }
}

/// Amplifier gain, selected by how many clock pulses follow a reading.
///
/// The part has no configuration register: the pulse count *is* the setting, and
/// it applies to the **next** conversion, not the one just read.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GainMode {
    /// Gain 128 on channel A — one extra pulse.
    A128 = 1,
    /// Gain 32 on channel B — two extra pulses.
    B32 = 2,
    /// Gain 64 on channel A — three extra pulses.
    A64 = 3,
}

impl GainMode {
    /// Extra clock pulses this mode is selected by.
    pub const fn pulses(self) -> u8 {
        self as u8
    }

    /// The amplification this mode actually applies.
    ///
    /// Deliberately separate from [`pulses`](Self::pulses), because the
    /// discriminants are **pulse counts, not gains** — `A64` is `3` — and
    /// reading one as the other is a mistake that produces a plausible,
    /// wrongly-scaled weight rather than an error. The full-scale differential
    /// range is `±0.5 · AVDD / amplification`, which is what makes this the
    /// number the calibration arithmetic wants.
    pub const fn amplification(self) -> u16 {
        match self {
            GainMode::A128 => 128,
            GainMode::B32 => 32,
            GainMode::A64 => 64,
        }
    }
}

/// HX711 driver over two GPIOs, a delay and a calibration store.
pub struct Hx711<DATA, CLK, D, S> {
    data: DATA,
    clock: CLK,
    delay: D,
    calibration: Calibration<S>,
    gain_mode: GainMode,
}

impl<DATA, CLK, D, S, E> Hx711<DATA, CLK, D, S>
where
    DATA: InputPin<Error = E>,
    CLK: OutputPin<Error = E>,
    D: embedded_hal::delay::DelayNs + embedded_hal_async::delay::DelayNs,
    S: Storage,
{
    /// Create a driver and idle the clock line.
    ///
    /// The clock must rest low: holding it high for more than 60 us is how the
    /// part is told to power down, so a driver that came up with an undefined
    /// clock level could put the converter to sleep before its first reading.
    pub fn new(
        data: DATA,
        clock: CLK,
        delay: D,
        storage: S,
        sector_size: u32,
    ) -> Result<Self, Hx711Error<E>> {
        let mut device = Self {
            data,
            clock,
            delay,
            calibration: Calibration::new(storage, sector_size, DEFAULT_CALIBRATION_FACTOR),
            gain_mode: GainMode::A64,
        };
        device.clock.set_low().map_err(Hx711Error::Pin)?;
        Ok(device)
    }

    /// Wait the given microseconds without yielding — for bit timing.
    fn block_us(&mut self, microseconds: u32) {
        embedded_hal::delay::DelayNs::delay_us(&mut self.delay, microseconds);
    }

    /// Wait the given microseconds, suspending — for the readiness poll.
    async fn yield_us(&mut self, microseconds: u32) {
        embedded_hal_async::delay::DelayNs::delay_us(&mut self.delay, microseconds).await;
    }

    /// Select the gain applied to the **next** conversion.
    pub fn set_gain_mode(&mut self, gain_mode: GainMode) {
        self.gain_mode = gain_mode;
    }

    /// The gain the next conversion will be taken at.
    pub const fn gain_mode(&self) -> GainMode {
        self.gain_mode
    }

    /// Clock out one bit, MSB first.
    #[inline]
    fn read_data_bit(&mut self) -> Result<bool, Hx711Error<E>> {
        self.clock.set_high().map_err(Hx711Error::Pin)?;
        self.block_us(CLOCK_HALF_PERIOD_US);

        let bit = self.data.is_high().map_err(Hx711Error::Pin)?;

        self.clock.set_low().map_err(Hx711Error::Pin)?;
        self.block_us(CLOCK_HALF_PERIOD_US);

        Ok(bit)
    }

    /// Clock the extra pulses that select the gain for the next conversion.
    fn send_gain_pulses(&mut self) -> Result<(), Hx711Error<E>> {
        let pulses = self.gain_mode.pulses();
        critical_section::with(|_| {
            for _ in 0..pulses {
                self.clock.set_high().map_err(Hx711Error::Pin)?;
                self.block_us(CLOCK_HALF_PERIOD_US);
                self.clock.set_low().map_err(Hx711Error::Pin)?;
                self.block_us(CLOCK_HALF_PERIOD_US);
            }
            Ok(())
        })
    }

    /// Clock out one conversion, assuming the part has already signalled ready.
    ///
    /// The 24 pulses are uninterruptible: the part tracks position by pulse
    /// count and has no framing, so an interrupt taken mid-sequence stretches a
    /// pulse and the reading it produces is silently wrong rather than absent.
    fn read_conversion(&mut self) -> Result<i32, Hx711Error<E>> {
        let bytes = critical_section::with(|_| {
            let mut assembled = [0u8; 3];
            for index in 0..DATA_BITS {
                let bit = self.read_data_bit()?;
                assembled[index / 8] = (assembled[index / 8] << 1) | u8::from(bit);
            }
            Ok::<_, Hx711Error<E>>(assembled)
        })?;

        self.send_gain_pulses()?;

        // `assemble_i24` cannot leave this range — see
        // `a_conversion_can_never_land_outside_the_clamp` — so the clamp is a
        // guard on the assembly rather than live behaviour.
        Ok(assemble_i24(bytes).clamp(HX711_MINIMUM, HX711_MAXIMUM))
    }

    /// Wait until the part pulls its data line low, meaning a conversion is
    /// ready.
    ///
    /// Polled rather than edge-triggered, because an `embedded-hal` input pin
    /// offers no edge future and `embedded-hal-async` has no timeout combinator.
    ///
    /// # Why the yield comes first
    ///
    /// The obvious loop checks the pin and *then* waits. It would be wrong here,
    /// and wrong in a way with no symptom worth the name.
    ///
    /// A healthy part raises its data line right after a reading and drops it
    /// again when the next conversion lands, so a check-first loop does suspend
    /// on the way to every sample — normally. But a line that is **stuck low**
    /// (nothing wired to the pin, a short, a dead converter) would satisfy the
    /// check on the first poll, every time, and `read_raw` would then complete
    /// with no suspension point anywhere in it. On a cooperative executor that
    /// is the measurement loop spinning: no other task runs again, BLE dies of
    /// supervision timeout, and there is no panic and no disconnect event to say
    /// so. That is [`super::paced`]'s bug arriving by a different road — and the
    /// edge-triggered wait this replaced could not reach it, because an edge
    /// that has not happened always suspends.
    ///
    /// Yielding first makes the suspension unconditional. It costs one poll
    /// interval per sample: 100 us against a 12.5 ms conversion window, under
    /// 1%, which is a cheap premium against a failure mode that presents as the
    /// whole device going quiet.
    async fn wait_for_ready(&mut self) -> Result<(), Hx711Error<E>> {
        for _ in 0..READY_POLL_ATTEMPTS {
            self.yield_us(READY_POLL_INTERVAL_US).await;
            if self.data.is_low().map_err(Hx711Error::Pin)? {
                return Ok(());
            }
        }
        Err(Hx711Error::NotReady)
    }

    /// Average `samples` raw, untared readings.
    async fn average_raw(&mut self, samples: usize) -> Result<f32, Hx711Error<E>> {
        let mut total = 0.0f32;
        for _ in 0..samples {
            self.wait_for_ready().await?;
            total += self.read_conversion()? as f32;
        }
        Ok(total / samples as f32)
    }
}

impl<DATA, CLK, D, S, E> LoadCell for Hx711<DATA, CLK, D, S>
where
    DATA: InputPin<Error = E>,
    CLK: OutputPin<Error = E>,
    D: embedded_hal::delay::DelayNs + embedded_hal_async::delay::DelayNs,
    S: Storage,
    E: core::fmt::Debug,
{
    type Error = Hx711Error<E>;

    /// Wait for the next conversion and return it, untared.
    ///
    /// This is what paces the measurement loop: the part pulls its data pin low
    /// when a conversion is ready, so calling this in a loop runs the caller at
    /// the chip's nominal 80 SPS without a timer.
    async fn read_raw(&mut self) -> Result<i32, Self::Error> {
        self.wait_for_ready().await?;
        self.read_conversion()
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

    /// Wake the part: the clock resting low is what keeps it awake.
    async fn power_up(&mut self) -> Result<(), Self::Error> {
        self.clock.set_low().map_err(Hx711Error::Pin)?;
        self.block_us(POWER_SETTLE_US);
        Ok(())
    }

    /// Sleep the part: the clock held high for over 60 us is the power-down
    /// command, and there is no other way to issue one.
    async fn power_down(&mut self) -> Result<(), Self::Error> {
        self.clock.set_high().map_err(Hx711Error::Pin)?;
        self.block_us(POWER_SETTLE_US);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use core::{
        future::Future,
        pin::pin,
        task::{Context, Poll, RawWaker, RawWakerVTable, Waker},
    };

    use embedded_hal_mock::eh1::{
        MockError,
        delay::NoopDelay,
        digital::{Mock as PinMock, State as PinState, Transaction as PinTransaction},
    };

    use super::*;
    use crate::test_util::MemStorage;

    type Device = Hx711<PinMock, PinMock, NoopDelay, MemStorage>;

    /// A delay whose async half really suspends, standing in for a timer.
    ///
    /// [`NoopDelay`] completes on its first poll, which is exactly the property
    /// that would hide a missing suspension point — so the one test that is
    /// *about* suspension cannot use it.
    #[derive(Default)]
    struct SuspendingDelay;

    impl embedded_hal::delay::DelayNs for SuspendingDelay {
        fn delay_ns(&mut self, _nanoseconds: u32) {}
    }

    impl embedded_hal_async::delay::DelayNs for SuspendingDelay {
        async fn delay_ns(&mut self, _nanoseconds: u32) {
            let mut yielded = false;
            core::future::poll_fn(move |context| {
                if yielded {
                    Poll::Ready(())
                } else {
                    yielded = true;
                    // A real timer wakes on expiry; wake immediately so a
                    // single-poll driver still makes progress.
                    context.waker().wake_by_ref();
                    Poll::Pending
                }
            })
            .await;
        }
    }

    fn noop_waker() -> Waker {
        fn noop(_: *const ()) {}
        fn clone(_: *const ()) -> RawWaker {
            RawWaker::new(core::ptr::null(), &VTABLE)
        }
        static VTABLE: RawWakerVTable = RawWakerVTable::new(clone, noop, noop, noop);
        // SAFETY: the vtable's functions are all no-ops over a null pointer that
        // is never dereferenced.
        unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) }
    }

    /// A driver over the given pins, skipping `new`'s idling write so a test
    /// only has to describe the transactions it is actually about.
    fn device(data: PinMock, clock: PinMock) -> Device {
        Hx711 {
            data,
            clock,
            delay: NoopDelay::new(),
            calibration: Calibration::new(
                MemStorage::new(),
                MemStorage::SECTOR,
                DEFAULT_CALIBRATION_FACTOR,
            ),
            gain_mode: GainMode::A64,
        }
    }

    /// Assert both mocks saw exactly the transactions they were given.
    ///
    /// Every mock has to be checked, including the ones a test expects to go
    /// untouched: `done()` is what turns "the pin was never driven" from an
    /// assumption into an assertion, and `embedded-hal-mock` panics on drop
    /// without it.
    fn finish(mut dev: Device) {
        dev.data.done();
        dev.clock.done();
    }

    /// The clock transactions for `pulses` complete pulses.
    fn clock_pulses(pulses: usize) -> Vec<PinTransaction> {
        (0..pulses)
            .flat_map(|_| {
                [
                    PinTransaction::set(PinState::High),
                    PinTransaction::set(PinState::Low),
                ]
            })
            .collect()
    }

    /// The data transactions yielding `value` over 24 bits, MSB first.
    fn data_bits(value: u32) -> Vec<PinTransaction> {
        (0..DATA_BITS)
            .map(|index| {
                let bit = (value >> (DATA_BITS - 1 - index)) & 1;
                PinTransaction::get(if bit == 1 {
                    PinState::High
                } else {
                    PinState::Low
                })
            })
            .collect()
    }

    /// One ready poll that finds the line already low, then a full conversion.
    fn ready_then(value: u32) -> Vec<PinTransaction> {
        let mut transactions = vec![PinTransaction::get(PinState::Low)];
        transactions.extend(data_bits(value));
        transactions
    }

    /// Read one conversion of `value` at the default gain, checking both mocks
    /// were driven exactly as expected.
    fn read_one(value: u32) -> i32 {
        let data = PinMock::new(&ready_then(value));
        let clock = PinMock::new(&clock_pulses(DATA_BITS + GainMode::A64.pulses() as usize));
        let mut dev = device(data, clock);
        let raw = pollster::block_on(dev.read_raw()).unwrap();
        finish(dev);
        raw
    }

    // -- Assembly and sign extension ---------------------------------------

    #[test]
    fn a_conversion_is_assembled_msb_first() {
        assert_eq!(read_one(0x0012_3456), 0x0012_3456);
        assert_eq!(read_one(0x0000_0001), 1);
        assert_eq!(read_one(0x0000_0000), 0);
    }

    #[test]
    fn the_top_bit_sign_extends() {
        // 0x800000 is the most negative code, 0xFFFFFF is -1.
        assert_eq!(read_one(0x0080_0000), HX711_MINIMUM);
        assert_eq!(read_one(0x00FF_FFFF), -1);
        assert_eq!(read_one(0x007F_FFFF), HX711_MAXIMUM);
    }

    /// The hand-rolled sign extension this replaced is exactly the kind of
    /// arithmetic that is right in the middle and wrong at the ends, so walk the
    /// boundary a code at a time.
    #[test]
    fn the_sign_boundary_is_where_it_should_be() {
        assert_eq!(read_one(0x007F_FFFE), 8_388_606);
        assert_eq!(read_one(0x007F_FFFF), 8_388_607);
        assert_eq!(read_one(0x0080_0000), -8_388_608);
        assert_eq!(read_one(0x0080_0001), -8_388_607);
    }

    /// The clamp in `read_conversion` is a guard, not live behaviour: no 24-bit
    /// input can produce a value outside it. Asserting that is what lets the
    /// clamp stay without anyone wondering when it fires.
    ///
    /// Strided rather than exhaustive — 16.7 M iterations would dominate a suite
    /// that otherwise finishes in hundredths of a second — but the ends and the
    /// sign boundary are walked exactly.
    #[test]
    fn a_conversion_can_never_land_outside_the_clamp() {
        let mut codes: Vec<u32> = (0..0x0100_0000).step_by(65_537).collect();
        codes.extend([
            0,
            1,
            0x007F_FFFE,
            0x007F_FFFF,
            0x0080_0000,
            0x0080_0001,
            0x00FF_FFFF,
        ]);
        for code in codes {
            let bytes = [(code >> 16) as u8, (code >> 8) as u8, code as u8];
            let value = assemble_i24(bytes);
            assert_eq!(
                value,
                value.clamp(HX711_MINIMUM, HX711_MAXIMUM),
                "code {code:#08x} assembled to {value}, outside the 24-bit range"
            );
        }
    }

    // -- Gain, which is expressed as a pulse count and nothing else ---------

    #[test]
    fn each_gain_mode_is_its_own_pulse_count() {
        assert_eq!(GainMode::A128.pulses(), 1);
        assert_eq!(GainMode::B32.pulses(), 2);
        assert_eq!(GainMode::A64.pulses(), 3);
    }

    /// The part has no gain register — the pulses *are* the setting — so a wrong
    /// count is a wrong gain on every subsequent reading, with nothing to read
    /// back and check. Drive each mode and count the pulses on the wire.
    #[test]
    fn the_selected_gain_is_clocked_out_as_extra_pulses() {
        for mode in [GainMode::A128, GainMode::B32, GainMode::A64] {
            let data = PinMock::new(&ready_then(0x0000_002A));
            let clock = PinMock::new(&clock_pulses(DATA_BITS + mode.pulses() as usize));
            let mut dev = device(data, clock);
            dev.set_gain_mode(mode);
            assert_eq!(dev.gain_mode(), mode);

            assert_eq!(pollster::block_on(dev.read_raw()).unwrap(), 42);

            // `done()` panics on an unmet or excess expectation, so this is what
            // asserts the pulse count rather than merely exercising it.
            finish(dev);
        }
    }

    #[test]
    fn the_default_gain_is_sixty_four_on_channel_a() {
        let dev = device(PinMock::new(&[]), PinMock::new(&[]));
        assert_eq!(dev.gain_mode(), GainMode::A64);
        finish(dev);
    }

    // -- Readiness -----------------------------------------------------------

    #[test]
    fn a_line_already_low_still_costs_one_poll() {
        let data = PinMock::new(&[PinTransaction::get(PinState::Low)]);
        let mut dev = device(data, PinMock::new(&[]));
        assert_eq!(pollster::block_on(dev.wait_for_ready()), Ok(()));
        finish(dev);
    }

    #[test]
    fn readiness_is_polled_until_the_line_goes_low() {
        let mut transactions = vec![PinTransaction::get(PinState::High); 4];
        transactions.push(PinTransaction::get(PinState::Low));
        let data = PinMock::new(&transactions);
        let mut dev = device(data, PinMock::new(&[]));
        assert_eq!(pollster::block_on(dev.wait_for_ready()), Ok(()));
        finish(dev);
    }

    /// The invariant that keeps the measurement loop cooperative.
    ///
    /// `read_raw` must suspend before it can return a sample. The dangerous case
    /// is the *easy* one — a data line already low, which is what an unwired
    /// pin, a short or a dead converter looks like — because a check-first
    /// readiness loop would satisfy it on the first poll and hand back a sample
    /// having never yielded. The measurement loop would then spin, and on a
    /// cooperative executor every other task, BLE included, is starved with no
    /// panic and no disconnect event to explain it.
    ///
    /// This is `paced::read_raw_always_suspends_before_returning_a_sample`
    /// applied to a real driver, and it is the reason the yield in
    /// `wait_for_ready` comes before the check rather than after it.
    #[test]
    fn read_raw_always_suspends_even_when_the_line_is_already_low() {
        // Both mocks are given *no* expectations, which makes the assertion
        // stronger than "it suspended": a mock panics when driven beyond what it
        // was told to expect, so this also pins that not one pin operation
        // happens before the first suspension point.
        let mut dev = Hx711 {
            data: PinMock::new(&[]),
            clock: PinMock::new(&[]),
            delay: SuspendingDelay,
            calibration: Calibration::new(
                MemStorage::new(),
                MemStorage::SECTOR,
                DEFAULT_CALIBRATION_FACTOR,
            ),
            gain_mode: GainMode::A64,
        };

        let waker = noop_waker();
        let mut context = Context::from_waker(&waker);
        let pending = {
            let mut future = pin!(dev.read_raw());
            future.as_mut().poll(&mut context).is_pending()
        };

        assert!(
            pending,
            "read_raw completed without yielding: the measurement loop would \
             spin and starve every other task on the executor"
        );

        dev.data.done();
        dev.clock.done();
    }

    /// A converter that never answers must be reported, not waited on forever.
    /// The budget is 500 ms, the same one the embassy `with_timeout` enforced.
    #[test]
    fn the_readiness_wait_gives_up_after_the_timeout() {
        let data = PinMock::new(&vec![
            PinTransaction::get(PinState::High);
            READY_POLL_ATTEMPTS
        ]);
        let mut dev = device(data, PinMock::new(&[]));
        assert_eq!(
            pollster::block_on(dev.wait_for_ready()),
            Err(Hx711Error::NotReady)
        );
        finish(dev);
    }

    #[test]
    fn the_polling_budget_is_the_five_hundred_millisecond_window() {
        assert_eq!(
            READY_POLL_ATTEMPTS as u32 * READY_POLL_INTERVAL_US,
            500_000,
            "the polled wait must keep the timeout the edge-triggered one had"
        );
    }

    #[test]
    fn a_pin_error_is_reported_rather_than_read_as_a_bit() {
        let data = PinMock::new(&[PinTransaction::get(PinState::Low)
            .with_error(MockError::Io(std::io::ErrorKind::NotConnected))]);
        let mut dev = device(data, PinMock::new(&[]));
        assert!(matches!(
            pollster::block_on(dev.wait_for_ready()),
            Err(Hx711Error::Pin(_))
        ));
        finish(dev);
    }

    // -- Calibration, over the same store the firmware uses ------------------

    #[test]
    fn to_kg_applies_the_tare_and_the_factor() {
        let mut dev = device(PinMock::new(&[]), PinMock::new(&[]));
        dev.calibration.set_tare(1000);
        dev.calibration.update_factor(0.08).unwrap();
        // (2000 - 1000) * 0.08 g = 80 g = 0.08 kg.
        assert!((dev.to_kg(2000) - 0.08).abs() < 1e-6);
        finish(dev);
    }

    #[test]
    fn read_calibrated_round_trips_a_conversion_through_the_calibration() {
        let data = PinMock::new(&ready_then(0x0000_07D0)); // 2000 counts
        let clock = PinMock::new(&clock_pulses(DATA_BITS + 3));
        let mut dev = device(data, clock);
        dev.calibration.set_tare(1000);
        dev.calibration.update_factor(0.08).unwrap();

        let kilograms = pollster::block_on(dev.read_calibrated()).unwrap();

        assert!((kilograms - 0.08).abs() < 1e-6, "got {kilograms}");
        finish(dev);
    }

    /// Taring averages a burst, so it costs a full conversion per sample — and
    /// the average is what lands in the tare, not the last reading.
    #[test]
    fn taring_averages_a_burst_of_readings() {
        let mut data = Vec::new();
        let mut clock = Vec::new();
        // 1000 and 2000 alternating: an average of 1500 that no single reading
        // equals, so an off-by-one in the averaging cannot pass.
        for index in 0..TARING_SAMPLES {
            let value = if index % 2 == 0 { 1000 } else { 2000 };
            data.extend(ready_then(value));
            clock.extend(clock_pulses(DATA_BITS + 3));
        }
        let mut dev = device(PinMock::new(&data), PinMock::new(&clock));

        pollster::block_on(dev.tare()).unwrap();

        assert_eq!(dev.calibration.tare(), 1500);
        finish(dev);
    }

    #[test]
    fn a_calibration_point_averages_its_own_sample_count() {
        let mut data = Vec::new();
        let mut clock = Vec::new();
        for _ in 0..CALIBRATION_SAMPLES {
            data.extend(ready_then(4096));
            clock.extend(clock_pulses(DATA_BITS + 3));
        }
        let mut dev = device(PinMock::new(&data), PinMock::new(&clock));

        let average = pollster::block_on(dev.perform_calibration()).unwrap();

        assert!((average - 4096.0).abs() < 1e-3, "got {average}");
        finish(dev);
    }

    #[test]
    fn a_fitted_factor_is_persisted_and_read_back() {
        let mut dev = device(PinMock::new(&[]), PinMock::new(&[]));

        assert!(dev.apply_multi_point_calibration(&[(0.0, 0.0), (10_000.0, 1.0)]));

        let fitted = dev.current_calibration_factor();
        assert_eq!(dev.get_calibration_factor(), Ok(fitted));
        finish(dev);
    }

    #[test]
    fn an_unfittable_set_of_points_is_refused() {
        let mut dev = device(PinMock::new(&[]), PinMock::new(&[]));
        let before = dev.current_calibration_factor();

        // Every point at the same raw reading: no slope to fit.
        assert!(!dev.apply_multi_point_calibration(&[(500.0, 0.0), (500.0, 1.0)]));

        assert_eq!(dev.current_calibration_factor(), before);
        finish(dev);
    }

    #[test]
    fn the_default_factor_can_be_restored() {
        let mut dev = device(PinMock::new(&[]), PinMock::new(&[]));
        let default = dev.current_calibration_factor();
        dev.calibration.update_factor(default * 2.0).unwrap();
        assert_ne!(dev.current_calibration_factor(), default);

        dev.default_calibration_factor().unwrap();

        assert_eq!(dev.current_calibration_factor(), default);
        assert_eq!(dev.get_calibration_factor(), Ok(default));
        finish(dev);
    }

    // -- Power ---------------------------------------------------------------

    /// The clock line *is* the power control: held high for over 60 us the part
    /// sleeps, and resting low it runs. There is no command and no register, so
    /// getting the level backwards would sleep the converter on wake.
    #[test]
    fn power_down_holds_the_clock_high_and_power_up_returns_it_low() {
        let clock = PinMock::new(&[
            PinTransaction::set(PinState::High),
            PinTransaction::set(PinState::Low),
        ]);
        let mut dev = device(PinMock::new(&[]), clock);

        pollster::block_on(dev.power_down()).unwrap();
        pollster::block_on(dev.power_up()).unwrap();

        finish(dev);
    }

    /// `new` must idle the clock low for the same reason: an undefined level
    /// could read as a power-down command before the first conversion.
    #[test]
    fn construction_idles_the_clock_low() {
        let clock = PinMock::new(&[PinTransaction::set(PinState::Low)]);
        let dev = Hx711::new(
            PinMock::new(&[]),
            clock,
            NoopDelay::new(),
            MemStorage::new(),
            MemStorage::SECTOR,
        )
        .unwrap();

        finish(dev);
    }

    /// A conversion leaves the clock resting low, so consecutive reads are not
    /// separated by an accidental power-down.
    #[test]
    fn a_conversion_leaves_the_clock_resting_low() {
        let data = PinMock::new(&[ready_then(7), ready_then(9)].concat());
        let clock = PinMock::new(&clock_pulses(2 * (DATA_BITS + 3)));
        let mut dev = device(data, clock);

        assert_eq!(pollster::block_on(dev.read_raw()).unwrap(), 7);
        assert_eq!(pollster::block_on(dev.read_raw()).unwrap(), 9);

        finish(dev);
    }
}
