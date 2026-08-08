//! The application's policy loops, written against the [ports].
//!
//! These used to be executor tasks in the firmware binary, which is why none of
//! them had a test: a task never returns, the binary crate is `no_std`, and
//! every one of them read a peripheral or a clock directly. Here they are
//! ordinary generic structs, and the firmware keeps a one-line task shim per
//! loop.
//!
//! # `run` and `step`
//!
//! Every loop exposes both, and the split is the single decision that makes any
//! of this testable. `run` is the two-line `loop { self.step().await }` the
//! firmware spawns. `step` does exactly one pass, **including its own wait**,
//! and returns what it decided — so a host test drives a bounded number of
//! passes with `pollster` and asserts on the outcomes, instead of starting
//! something that never comes back.
//!
//! The wait is inside `step` rather than in `run` for the same reason: a test
//! supplies a `DelayNs` that records the duration and returns immediately, which
//! makes "how long did it wait, and where in the sequence" an assertable
//! property. Two real defects in this firmware were about *when* something
//! waited, not what it computed.
//!
//! # Policies, not `#[cfg]`
//!
//! The bench concession — a board that must not strand itself in a sleep nobody
//! asked for — is a `Policy` value passed at construction, not conditional
//! compilation. The firmware still decides it from `cfg!(feature = "test-mode")`,
//! in one expression, at one place. The difference is that both settings are now
//! reachable from a test, and a `#[cfg]` is the one thing a test suite can never
//! enter.
//!
//! # What is deliberately *not* here
//!
//! **How the battery is read.** That is controller-specific in a way that goes
//! well past a scaling constant, so it sits behind
//! [`BatterySensor`](crate::platform::BatterySensor) and each controller
//! implements it: a divider and a 12-bit converter on one, a different ratio and
//! converter on the next, a fuel gauge over a bus on a board that has one. What
//! to *do* with the reading — publish it, warn once, give that warning time to
//! leave, then sleep — is the same everywhere, and that half is [`battery`].
//!
//! [ports]: crate::platform

pub mod battery;
pub mod control;
pub mod indicator;
pub mod measurement;
pub mod sleep;

pub use battery::Battery;
pub use indicator::Indicator;
pub use measurement::{Measurement, Pipeline};
pub use sleep::Sleep;

/// Doubles shared by the loop tests above.
#[cfg(test)]
pub(crate) mod test_doubles {
    use core::cell::RefCell;
    use std::rc::Rc;

    use crate::{platform::PacketSink, progressor::Response};

    /// A `DelayNs` that returns immediately and records what it was asked for.
    ///
    /// Shared through an `Rc` so a test can read the record after handing the
    /// delay to a loop that owns it — which every loop does.
    #[derive(Clone, Default)]
    pub struct RecordingDelay {
        waits_ms: Rc<RefCell<Vec<u32>>>,
    }

    impl RecordingDelay {
        /// Every wait so far, in milliseconds, in the order they happened.
        ///
        /// The *order* is the point: "flushed storage, waited, then cut power"
        /// is a different program from one that cuts power first.
        pub fn waits_ms(&self) -> Vec<u32> {
            self.waits_ms.borrow().clone()
        }
    }

    impl embedded_hal_async::delay::DelayNs for RecordingDelay {
        async fn delay_ns(&mut self, nanos: u32) {
            self.waits_ms.borrow_mut().push(nanos / 1_000_000);
        }

        async fn delay_ms(&mut self, millis: u32) {
            self.waits_ms.borrow_mut().push(millis);
        }
    }

    /// What a [`PacketSink`] was asked to send, in order.
    #[derive(Clone, Debug, PartialEq)]
    pub enum Sent {
        /// A control response, on the lossless queue.
        Response(String),
        /// A measurement packet, with the samples it carried.
        Measurement(Vec<(f32, u32)>),
    }

    /// A sink that records everything, and can be told to reject measurements.
    ///
    /// The capacity is what makes backpressure testable: a real queue drops the
    /// oldest packet when it is full and reports that it did, and the firmware
    /// counts those drops. A sink that always accepts would let that accounting
    /// rot untested.
    #[derive(Default)]
    pub struct TestSink {
        sent: RefCell<Vec<Sent>>,
        capacity: Option<usize>,
        queued: RefCell<usize>,
    }

    impl TestSink {
        /// A sink that accepts everything.
        pub fn new() -> Self {
            Self::default()
        }

        /// A sink whose measurement queue holds `capacity` packets.
        #[allow(dead_code)]
        pub fn with_capacity(capacity: usize) -> Self {
            Self {
                capacity: Some(capacity),
                ..Self::default()
            }
        }

        /// Everything sent so far, oldest first.
        pub fn sent(&self) -> Vec<Sent> {
            self.sent.borrow().clone()
        }

        /// Just the measurement packets, in order.
        #[allow(dead_code)]
        pub fn measurements(&self) -> Vec<Vec<(f32, u32)>> {
            self.sent
                .borrow()
                .iter()
                .filter_map(|entry| match entry {
                    Sent::Measurement(samples) => Some(samples.clone()),
                    Sent::Response(_) => None,
                })
                .collect()
        }

        /// Pretend a queued packet was notified, freeing a slot.
        #[allow(dead_code)]
        pub fn drain_one(&self) {
            let mut queued = self.queued.borrow_mut();
            *queued = queued.saturating_sub(1);
        }
    }

    impl PacketSink for TestSink {
        async fn send_response(&self, response: Response<'_>) {
            // The `Debug` rendering is enough to assert on and does not tie the
            // double to the wire encoding, which is tested separately.
            self.sent
                .borrow_mut()
                .push(Sent::Response(format!("{response:?}")));
        }

        fn try_send_response(&self, response: Response<'_>) -> bool {
            self.sent
                .borrow_mut()
                .push(Sent::Response(format!("{response:?}")));
            false
        }

        fn try_send_measurement(&self, samples: &[(f32, u32)]) -> bool {
            self.sent
                .borrow_mut()
                .push(Sent::Measurement(samples.to_vec()));
            let mut queued = self.queued.borrow_mut();
            match self.capacity {
                Some(capacity) if *queued >= capacity => true,
                _ => {
                    *queued += 1;
                    false
                }
            }
        }

        fn clear(&self) {
            *self.queued.borrow_mut() = 0;
        }
    }
}
