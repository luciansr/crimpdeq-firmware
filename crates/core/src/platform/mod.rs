//! The ports the application talks to the hardware through.
//!
//! Everything in this module is a trait the *board* implements and the
//! application calls. The direction matters: `crimpdeq-core` cannot name a board
//! crate — cargo will not let it — so the boundary is enforced by the dependency
//! graph rather than by anyone remembering where a line was drawn.
//!
//! Two rules keep these ports honest, and both are load-bearing.
//!
//! **Core gains no dependencies for them.** No `embassy-time`, no `embassy-sync`,
//! no `critical-section`, no `defmt`. A port that pulled in an executor's clock
//! or its mutex would put the executor back in the middle of the logic, which is
//! the thing being undone. The precedent is [`crate::sensor::paced::Pacer`],
//! which is already clock-free with the board supplying the clock.
//!
//! **Ports are added by the step that implements them.** A trait nobody
//! implements is a guess about what the hardware will need, and guesses here are
//! expensive: they get designed around before anything has pushed back on them.
//!
//! Nothing here is object-safe, and that is deliberate rather than a limitation
//! worked around: async trait methods rule out `dyn` without an allocator, so
//! every port is monomorphised at the call site — exactly how
//! [`crate::sensor::LoadCell`] is already used.

mod indicator;
mod light;
mod link;
mod power;
mod sink;

pub use indicator::{Indicator, NoIndicator};
pub use light::{Fanout, Lights, RgbTarget};
pub use link::Link;
pub use power::{BatterySensor, PowerControl};
pub use sink::PacketSink;

/// A monotonic millisecond clock.
///
/// `Copy`, because four tasks want one and none of them should have to borrow
/// it from another. Implementations are expected to be zero-sized — the clock is
/// a hardware peripheral, not a value — so copying costs nothing.
///
/// The origin is unspecified. Only differences are ever taken, and they are
/// taken with `wrapping_sub`, so a 32-bit count rolling over after ~49 days is a
/// non-event rather than a device that decides it has been idle for seven weeks.
pub trait Clock: Copy {
    /// Milliseconds since some fixed, unspecified instant.
    fn now_ms(&self) -> u32;
}

/// Shared access to the device state.
///
/// The application reads and updates one [`DeviceState`] from several tasks. How
/// that sharing is made safe is the board's problem — a critical section on the
/// controller — a critical section on a single-core microcontroller, something
/// else elsewhere — so it is behind this port rather than baked in.
///
/// **The closures are deliberately not async.** An `await` inside a critical
/// section is a deadlock on a cooperative executor, and this signature makes
/// that unrepresentable rather than merely discouraged: there is no way to
/// suspend inside `with` or `with_mut` because a synchronous closure cannot.
/// Read what you need, drop the borrow, then await.
///
/// [`DeviceState`]: crate::progressor::state::DeviceState
pub trait StateCell {
    /// Read the state.
    fn with<R>(&self, f: impl FnOnce(&crate::progressor::state::DeviceState) -> R) -> R;

    /// Read and modify the state.
    fn with_mut<R>(&self, f: impl FnOnce(&mut crate::progressor::state::DeviceState) -> R) -> R;
}

// Both ports below take `&self` and are shared by several tasks at once — the
// firmware hands the same `&'static` sink to three of them. Forwarding through a
// shared reference means a caller can pass `&thing` wherever the port is wanted
// without every implementation having to be `Copy` or be duplicated.

impl<T: StateCell + ?Sized> StateCell for &T {
    fn with<R>(&self, f: impl FnOnce(&crate::progressor::state::DeviceState) -> R) -> R {
        T::with(self, f)
    }

    fn with_mut<R>(&self, f: impl FnOnce(&mut crate::progressor::state::DeviceState) -> R) -> R {
        T::with_mut(self, f)
    }
}

impl<T: PacketSink + ?Sized> PacketSink for &T {
    async fn send_response(&self, response: crate::progressor::Response<'_>) {
        T::send_response(self, response).await
    }

    fn try_send_response(&self, response: crate::progressor::Response<'_>) -> bool {
        T::try_send_response(self, response)
    }

    fn try_send_measurement(&self, samples: &[(f32, u32)]) -> bool {
        T::try_send_measurement(self, samples)
    }

    fn clear(&self) {
        T::clear(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{platform::test_doubles::*, progressor::state::MeasurementTaskStatus};

    #[test]
    fn a_state_cell_hands_out_the_same_state_to_every_reader() {
        let cell = TestState::default();
        cell.with_mut(|state| state.start_measurement(1_000));
        assert_eq!(
            cell.with(|state| state.measurement_status),
            MeasurementTaskStatus::Enabled
        );
        assert_eq!(cell.with(|state| state.measurement_epoch), 1);
    }

    #[test]
    fn a_clock_can_be_copied_to_every_task_that_wants_one() {
        // The property `Copy` exists for: handing the same clock to four tasks
        // without any of them borrowing from another. All the copies must still
        // read one time, or a test that advances the clock would leave whichever
        // copy the code under test holds stuck at zero.
        let cell = core::cell::Cell::new(0);
        let clock = TestClock::new(&cell);
        let (first, second) = (clock, clock);
        clock.set(4_200);
        assert_eq!(first.now_ms(), 4_200);
        assert_eq!(second.now_ms(), 4_200);

        clock.advance(800);
        assert_eq!(second.now_ms(), 5_000);
    }

    #[test]
    fn a_clock_advancing_past_its_range_wraps_rather_than_panicking() {
        // Debug builds panic on overflow, and the host tests are debug builds —
        // so a double that did not wrap would fail exactly the tests written to
        // check the firmware's wrapping behaviour.
        let cell = core::cell::Cell::new(u32::MAX - 10);
        let clock = TestClock::new(&cell);
        clock.advance(20);
        assert_eq!(clock.now_ms(), 9);
    }
}

/// Doubles the host tests use in place of a board.
///
/// They live here rather than in each test module because the application loops
/// arriving in later steps all want the same ones: a clock a test can move, and
/// a state cell.
#[cfg(test)]
pub(crate) mod test_doubles {
    use core::cell::{Cell, RefCell};

    use super::*;
    use crate::progressor::state::DeviceState;

    /// A clock a test moves by hand.
    ///
    /// `Copy` over a `&Cell`, so copies share one time — otherwise advancing the
    /// clock in a test would leave whichever copy the code under test holds
    /// still reading zero. A shared reference is `Copy` where an `Rc` is not,
    /// which is what lets this satisfy the port's `Copy` bound.
    #[derive(Clone, Copy)]
    pub struct TestClock<'a> {
        now_ms: &'a Cell<u32>,
    }

    impl<'a> TestClock<'a> {
        /// A clock reading from `cell`.
        pub fn new(cell: &'a Cell<u32>) -> Self {
            Self { now_ms: cell }
        }

        /// Jump to an absolute time.
        pub fn set(&self, now_ms: u32) {
            self.now_ms.set(now_ms);
        }

        /// Move forward.
        pub fn advance(&self, millis: u32) {
            self.now_ms.set(self.now_ms.get().wrapping_add(millis));
        }
    }

    impl Clock for TestClock<'_> {
        fn now_ms(&self) -> u32 {
            self.now_ms.get()
        }
    }

    /// A single-threaded state cell.
    #[derive(Default)]
    pub struct TestState {
        state: RefCell<DeviceState>,
    }

    impl StateCell for TestState {
        fn with<R>(&self, f: impl FnOnce(&DeviceState) -> R) -> R {
            f(&self.state.borrow())
        }

        fn with_mut<R>(&self, f: impl FnOnce(&mut DeviceState) -> R) -> R {
            f(&mut self.state.borrow_mut())
        }
    }

    // A `PacketSink` double lands with the first application loop that needs
    // one, in the step that moves the battery and sleep policies down here. A
    // double written ahead of its first caller is a guess about the shape the
    // caller will want, and guesses in this module get designed around before
    // anything has pushed back on them.
}
