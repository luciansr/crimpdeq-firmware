//! Waiting for a converter to say it has a conversion.
//!
//! Every register-based ADC here signals readiness on a dedicated pin, and there
//! are two ways to notice: poll the level, or wait on an edge. Polling works
//! anywhere and needs nothing but an [`InputPin`], which is what makes the
//! drivers host-testable against mock pins. An edge wait needs the controller's
//! interrupt hardware and is what you actually want on silicon — at 350 SPS a
//! 50 µs poll is twenty timer wakeups per sample, and at 1000 SPS it is twenty
//! thousand a second.
//!
//! This port is how a driver gets both. The default implementation polls, so a
//! mock pin needs no extra code; a board supplies its own to use GPIOTE.
//!
//! # Why this is not just efficiency
//!
//! Level-polling means a loop that falls behind silently *skips* conversions:
//! DRDY is still low, so the next read returns the newest sample and the missed
//! ones are simply gone. Because timestamps are counter-derived rather than
//! clock-derived, that time-compresses the waveform with nothing to detect it —
//! perfectly spaced, perfectly monotonic, and wrong. That is the same shape as
//! `ISSUES.md` §3, which survived twenty-four green tests. An edge wait cannot
//! fix a loop that is genuinely too slow, but it removes the polling latency
//! that makes it likelier.

use embedded_hal::digital::InputPin;
use embedded_hal_async::delay::DelayNs;

/// How long a driver waits between polls, in microseconds.
pub const POLL_INTERVAL_US: u32 = 50;

/// Something that can wait until a converter has a conversion ready.
///
/// Implementors must **suspend** — the measurement loop has no timer of its own
/// and is paced entirely by this wait, so an implementation that returns without
/// yielding turns the loop into a spin that starves the executor. That is not
/// hypothetical: it is what killed the BLE link once already, with no panic and
/// no disconnect event to show for it.
#[allow(async_fn_in_trait)]
pub trait DataReady {
    /// The error a readiness check can fail with.
    type Error;

    /// Wait until the converter signals ready, or the budget expires.
    ///
    /// Returns `Ok(true)` when ready, `Ok(false)` on timeout. A timeout is not
    /// an error here because the caller knows what it means — an absent or
    /// unpowered converter — and has a better name for it.
    async fn wait_ready(&mut self, attempts: usize) -> Result<bool, Self::Error>;
}

/// A [`DataReady`] that polls an active-low pin through a delay.
///
/// The portable implementation, and the one host tests use: it needs nothing
/// beyond `embedded-hal`, so a driver built on it can be exercised against a
/// mock pin on a laptop.
pub struct PolledReady<PIN, D> {
    pin: PIN,
    delay: D,
}

impl<PIN, D> PolledReady<PIN, D> {
    /// Poll `pin`, sleeping on `delay` between checks.
    pub const fn new(pin: PIN, delay: D) -> Self {
        Self { pin, delay }
    }

    /// The pin, for a driver that also needs it directly.
    pub fn pin_mut(&mut self) -> &mut PIN {
        &mut self.pin
    }
}

impl<PIN: InputPin, D: DelayNs> DataReady for PolledReady<PIN, D> {
    type Error = PIN::Error;

    async fn wait_ready(&mut self, attempts: usize) -> Result<bool, Self::Error> {
        for _ in 0..attempts {
            if self.pin.is_low()? {
                return Ok(true);
            }
            self.delay.delay_us(POLL_INTERVAL_US).await;
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests {
    use embedded_hal_mock::eh1::{
        delay::NoopDelay,
        digital::{Mock as PinMock, State as PinState, Transaction as PinTransaction},
    };

    use super::*;

    #[test]
    fn a_pin_already_low_is_ready_at_once() {
        let pin = PinMock::new(&[PinTransaction::get(PinState::Low)]);
        let mut ready = PolledReady::new(pin, NoopDelay::new());
        assert_eq!(pollster::block_on(ready.wait_ready(10)), Ok(true));
        ready.pin_mut().done();
    }

    #[test]
    fn a_pin_that_goes_low_later_is_still_caught() {
        let pin = PinMock::new(&[
            PinTransaction::get(PinState::High),
            PinTransaction::get(PinState::High),
            PinTransaction::get(PinState::Low),
        ]);
        let mut ready = PolledReady::new(pin, NoopDelay::new());
        assert_eq!(pollster::block_on(ready.wait_ready(10)), Ok(true));
        ready.pin_mut().done();
    }

    /// A converter that never answers must time out rather than spin forever.
    /// A board with no chip attached is the ordinary case here, not an exotic
    /// one — the driver's constructor cannot tell the difference.
    #[test]
    fn a_pin_that_never_goes_low_reports_a_timeout() {
        let pin = PinMock::new(&vec![PinTransaction::get(PinState::High); 3]);
        let mut ready = PolledReady::new(pin, NoopDelay::new());
        assert_eq!(pollster::block_on(ready.wait_ready(3)), Ok(false));
        ready.pin_mut().done();
    }

    #[test]
    fn a_zero_budget_times_out_without_touching_the_pin() {
        let pin = PinMock::new(&[]);
        let mut ready = PolledReady::new(pin, NoopDelay::new());
        assert_eq!(pollster::block_on(ready.wait_ready(0)), Ok(false));
        ready.pin_mut().done();
    }
}
