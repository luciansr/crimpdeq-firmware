//! HX711 driver.
//!
//! A driver for the HX711 24-bit ADC over its bit-banged two-wire interface
//! (a clock output and a data input), generic over the `embedded-hal` GPIO/delay
//! traits and `embedded-hal-async`'s [`Wait`] for the data-ready line. Taring,
//! calibrated reads and calibration capture come from [`LoadCell`].
//!
//! Based on the [loadcell] crate.
//!
//! [loadcell]: https://crates.io/crates/loadcell
use embedded_hal::{
    delay::DelayNs,
    digital::{InputPin, OutputPin},
};
use embedded_hal_async::digital::Wait;
use embedded_storage::Storage;

use crate::{
    calibration::{CalibrationStore, HX711_STORAGE_MAGIC},
    sensor::{LoadCell, SensorError},
};

/// The default calibration factor (raw counts -> grams) for the HX711.
pub const DEFAULT_CALIBRATION_FACTOR: f32 = 0.08;

/// The absolute minimum reading. A smaller value is clamped.
const HX711_MINIMUM: i32 = -(2i32.saturating_pow(24 - 1));
/// The absolute maximum reading. A greater value is clamped.
const HX711_MAXIMUM: i32 = 2i32.saturating_pow(24 - 1) - 1;
/// The delay time, in microseconds, between clock edges.
const HX711_DELAY_TIME_US: u32 = 1;
/// The number of bits in an HX711 reading.
const HX711_DATA_BITS: usize = 24;
/// The sign bit position in the HX711 reading.
const HX711_SIGN_BIT: u32 = 0x0080_0000;
/// Sign-extension mask for a negative 24-bit value.
const HX711_SIGN_EXTEND: u32 = 0xFF00_0000;
/// Settle time, in microseconds, around a power-down/up transition.
const HX711_POWER_DELAY_US: u32 = 80;

/// HX711 amplifier gain settings, selected by clocking extra pulses after a read.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GainMode {
    /// Gain of 128 on channel A.
    A128 = 1,
    /// Gain of 32 on channel B.
    B32 = 2,
    /// Gain of 64 on channel A.
    A64 = 3,
}

/// HX711 24-bit ADC driver.
pub struct Hx711<S, IN, OUT, D> {
    /// Data pin (input, also used for data-ready).
    data: IN,
    /// Clock pin (output).
    clock: OUT,
    /// Blocking delay used for the bit-bang timing.
    delay: D,
    /// Gain mode.
    gain_mode: GainMode,
    /// Tare value, in raw ADC counts.
    tare_value: i32,
    /// Shared calibration store.
    calibration: CalibrationStore<S>,
}

impl<S, IN, OUT, D> Hx711<S, IN, OUT, D>
where
    S: Storage,
    IN: InputPin + Wait,
    OUT: OutputPin,
    D: DelayNs,
{
    /// Create a new HX711 driver from the given pins, delay and calibration store.
    pub fn new(data: IN, mut clock: OUT, delay: D, calibration: CalibrationStore<S>) -> Self {
        let _ = clock.set_low();
        Self {
            data,
            clock,
            delay,
            gain_mode: GainMode::A64,
            tare_value: 0,
            calibration,
        }
    }

    /// Create a driver backed by `storage`, building the calibration store at
    /// `offset` with the HX711's default factor and storage magic.
    pub fn with_flash(data: IN, clock: OUT, delay: D, storage: S, offset: u32) -> Self {
        let calibration = CalibrationStore::new(
            storage,
            offset,
            DEFAULT_CALIBRATION_FACTOR,
            HX711_STORAGE_MAGIC,
        );
        Self::new(data, clock, delay, calibration)
    }

    /// Set the gain mode for the next reading.
    pub fn set_gain_mode(&mut self, gain_mode: GainMode) {
        self.gain_mode = gain_mode;
    }

    /// The current gain mode.
    pub fn gain_mode(&self) -> GainMode {
        self.gain_mode
    }

    /// Read a single bit: pulse the clock and sample the data pin.
    fn read_data_bit(&mut self) -> Result<bool, SensorError> {
        self.clock.set_high().map_err(|_| SensorError::Bus)?;
        self.delay.delay_us(HX711_DELAY_TIME_US);
        let bit = self.data.is_high().map_err(|_| SensorError::Bus)?;
        self.clock.set_low().map_err(|_| SensorError::Bus)?;
        self.delay.delay_us(HX711_DELAY_TIME_US);
        Ok(bit)
    }

    /// Clock out the gain-selection pulses for the next reading.
    fn send_gain_pulses(&mut self) -> Result<(), SensorError> {
        critical_section::with(|_| {
            for _ in 0..(self.gain_mode as u8) {
                self.clock.set_high().map_err(|_| SensorError::Bus)?;
                self.delay.delay_us(HX711_DELAY_TIME_US);
                self.clock.set_low().map_err(|_| SensorError::Bus)?;
                self.delay.delay_us(HX711_DELAY_TIME_US);
            }
            Ok(())
        })
    }

    /// Read 24 bits (within a critical section), sign-extend and clamp.
    fn read_raw(&mut self) -> Result<i32, SensorError> {
        let value = critical_section::with(|_| {
            let mut result: u32 = 0;
            for _ in 0..HX711_DATA_BITS {
                result = (result << 1) | (self.read_data_bit()? as u32);
            }
            Ok::<u32, SensorError>(result)
        })?;

        self.send_gain_pulses()?;

        let extended = if value & HX711_SIGN_BIT != 0 {
            value | HX711_SIGN_EXTEND
        } else {
            value
        };
        Ok((extended as i32).clamp(HX711_MINIMUM, HX711_MAXIMUM))
    }
}

impl<S, IN, OUT, D> LoadCell for Hx711<S, IN, OUT, D>
where
    S: Storage,
    IN: InputPin + Wait,
    OUT: OutputPin,
    D: DelayNs,
{
    type Storage = S;

    fn calibration(&self) -> &CalibrationStore<S> {
        &self.calibration
    }

    fn calibration_mut(&mut self) -> &mut CalibrationStore<S> {
        &mut self.calibration
    }

    fn tare_value(&self) -> i32 {
        self.tare_value
    }

    fn set_tare_value(&mut self, value: i32) {
        self.tare_value = value;
    }

    async fn read_raw_sample(&mut self) -> Result<i32, SensorError> {
        // The HX711 pulls the data line low when a conversion is ready.
        self.data
            .wait_for_low()
            .await
            .map_err(|_| SensorError::Bus)?;
        self.read_raw()
    }

    async fn power_down(&mut self) -> Result<(), SensorError> {
        self.clock.set_high().map_err(|_| SensorError::Bus)?;
        self.delay.delay_us(HX711_POWER_DELAY_US);
        Ok(())
    }

    async fn power_up(&mut self) -> Result<(), SensorError> {
        self.clock.set_low().map_err(|_| SensorError::Bus)?;
        self.delay.delay_us(HX711_POWER_DELAY_US);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use core::convert::Infallible;
    use std::{collections::VecDeque, vec, vec::Vec};

    use embedded_hal::digital::ErrorType;
    use embedded_storage::ReadStorage;

    use super::*;
    use crate::calibration::HX711_STORAGE_MAGIC;

    /// Minimal in-memory storage for the calibration store.
    struct FakeFlash {
        data: Vec<u8>,
    }
    impl ReadStorage for FakeFlash {
        type Error = ();
        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), ()> {
            let start = offset as usize;
            bytes.copy_from_slice(&self.data[start..start + bytes.len()]);
            Ok(())
        }
        fn capacity(&self) -> usize {
            self.data.len()
        }
    }
    impl Storage for FakeFlash {
        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), ()> {
            let start = offset as usize;
            self.data[start..start + bytes.len()].copy_from_slice(bytes);
            Ok(())
        }
    }

    /// Data pin that returns scripted bits and is always "ready".
    struct MockData {
        bits: VecDeque<bool>,
    }
    impl MockData {
        /// Queue `count` reads worth of bits taken MSB-first from each value.
        fn from_values(values: &[u32]) -> Self {
            let mut bits = VecDeque::new();
            for value in values {
                for i in (0..HX711_DATA_BITS).rev() {
                    bits.push_back((value >> i) & 1 == 1);
                }
            }
            Self { bits }
        }
    }
    impl ErrorType for MockData {
        type Error = Infallible;
    }
    impl InputPin for MockData {
        fn is_high(&mut self) -> Result<bool, Infallible> {
            Ok(self.bits.pop_front().unwrap_or(false))
        }
        fn is_low(&mut self) -> Result<bool, Infallible> {
            Ok(!self.is_high()?)
        }
    }
    impl Wait for MockData {
        async fn wait_for_high(&mut self) -> Result<(), Infallible> {
            Ok(())
        }
        async fn wait_for_low(&mut self) -> Result<(), Infallible> {
            Ok(())
        }
        async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
            Ok(())
        }
        async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
            Ok(())
        }
        async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
            Ok(())
        }
    }

    /// Clock pin that counts rising edges.
    struct MockClock {
        rising_edges: usize,
    }
    impl ErrorType for MockClock {
        type Error = Infallible;
    }
    impl OutputPin for MockClock {
        fn set_low(&mut self) -> Result<(), Infallible> {
            Ok(())
        }
        fn set_high(&mut self) -> Result<(), Infallible> {
            self.rising_edges += 1;
            Ok(())
        }
    }

    struct MockDelay;
    impl DelayNs for MockDelay {
        fn delay_ns(&mut self, _ns: u32) {}
    }

    type TestHx711 = Hx711<FakeFlash, MockData, MockClock, MockDelay>;

    fn build(values: &[u32]) -> TestHx711 {
        let flash = FakeFlash {
            data: vec![0xFF; 256],
        };
        let calibration = CalibrationStore::new(flash, 0, 0.08, HX711_STORAGE_MAGIC);
        Hx711::new(
            MockData::from_values(values),
            MockClock { rising_edges: 0 },
            MockDelay,
            calibration,
        )
    }

    /// Poll a future to completion; the mocks never pend.
    fn block_on<F: core::future::Future>(future: F) -> F::Output {
        use core::{
            pin::pin,
            task::{Context, Poll, RawWaker, RawWakerVTable, Waker},
        };
        const VTABLE: RawWakerVTable = RawWakerVTable::new(
            |_| RawWaker::new(core::ptr::null(), &VTABLE),
            |_| {},
            |_| {},
            |_| {},
        );
        let waker = unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) };
        let mut cx = Context::from_waker(&waker);
        let mut future = pin!(future);
        loop {
            if let Poll::Ready(value) = future.as_mut().poll(&mut cx) {
                return value;
            }
        }
    }

    #[test]
    fn reads_positive_value() {
        let mut hx = build(&[0x00_0001]);
        assert_eq!(block_on(hx.read_raw_sample()).unwrap(), 1);
    }

    #[test]
    fn sign_extends_negative_value() {
        // MSB set -> negative. 0x800000 -> -8388608.
        let mut hx = build(&[0x80_0000]);
        assert_eq!(block_on(hx.read_raw_sample()).unwrap(), -8_388_608);
    }

    #[test]
    fn clocks_24_data_bits_plus_gain_pulses() {
        let mut hx = build(&[0x00_0000]);
        // Default gain is A64 == 3 extra pulses.
        block_on(hx.read_raw_sample()).unwrap();
        assert_eq!(hx.clock.rising_edges, HX711_DATA_BITS + 3);
    }

    #[test]
    fn tare_then_calibrated_is_zero_at_offset() {
        // 16 taring samples of the same value, then one read of that value.
        let value = 0x00_1000;
        let samples: Vec<u32> = vec![value; 16 + 1];
        let mut hx = build(&samples);
        block_on(hx.tare()).unwrap();
        assert_eq!(hx.tare_value(), 0x1000);
        // Reading the tare level yields 0 kg.
        assert_eq!(block_on(hx.read_calibrated()).unwrap(), 0.0);
    }

    #[test]
    fn calibrated_uses_factor_after_tare() {
        // Tare at 0, then read 1000 counts with a factor of 5.0 -> 5 kg.
        let samples: Vec<u32> = {
            let mut v = vec![0x00_0000; 16];
            v.push(1000);
            v
        };
        let mut hx = build(&samples);
        block_on(hx.tare()).unwrap();
        hx.calibration_mut().update(5.0).unwrap();
        assert!((block_on(hx.read_calibrated()).unwrap() - 5.0).abs() < 1e-3);
    }

    #[test]
    fn power_down_and_up_do_not_error() {
        let mut hx = build(&[]);
        assert!(block_on(hx.power_down()).is_ok());
        assert!(block_on(hx.power_up()).is_ok());
    }
}
