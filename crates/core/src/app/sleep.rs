//! Deciding when the device goes to sleep, and taking it there.

use embedded_hal_async::delay::DelayNs;

use crate::{
    platform::{Clock, PowerControl, StateCell},
    progressor::state::{MeasurementTaskStatus, SleepReason, SleepState},
};

/// How long the device stays up with nothing happening, in milliseconds.
pub const IDLE_TIMEOUT_MS: u32 = 4 * 60 * 1000;

/// How often the sleep state is reconsidered, in milliseconds.
pub const POLL_INTERVAL_MS: u32 = 1_000;

/// How long peripherals get to finish shutting down before the power goes.
pub const SETTLE_MS: u32 = 20;

/// Whether an idle device is allowed to put itself to sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Sleep when the idle timeout expires.
    ///
    /// **A bench board sets this false**, and the reason is not comfort. System
    /// OFF arms no GPIO wake source here, so an idle board vanishes from the air
    /// *and* from the debugger until a human presses reset — it cost three
    /// resets in one session before this existed. A client's explicit `Shutdown`
    /// is a different thing entirely and still sleeps in every build: that is a
    /// protocol behaviour, not a bench concession.
    pub sleep_when_idle: bool,
    /// How long with no activity counts as idle.
    pub idle_timeout_ms: u32,
}

// What a client's `Shutdown` does is deliberately *not* here. This policy is
// read by the sleep loop, and that decision is made in the control loop where
// the command arrives — a field nothing in this module reads would be config
// filed under the wrong owner. See `progressor::state::OnShutdown`.

impl Policy {
    /// What a shipped device does.
    pub const PRODUCTION: Policy = Policy {
        sleep_when_idle: true,
        idle_timeout_ms: IDLE_TIMEOUT_MS,
    };

    /// What a board that exists to be tested does.
    pub const BENCH: Policy = Policy {
        sleep_when_idle: false,
        idle_timeout_ms: IDLE_TIMEOUT_MS,
    };
}

/// What one pass of the sleep loop decided.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Awake, and not idle long enough to do anything about it.
    Awake {
        /// Milliseconds since the last activity.
        idle_ms: u32,
    },
    /// The idle timeout expired and sleep was requested.
    RequestedSleep(SleepReason),
    /// The idle timeout expired but this build does not sleep on it, so the
    /// activity clock was reset instead.
    StayedAwake {
        /// Milliseconds since the last activity, before the clock was reset.
        idle_ms: u32,
    },
    /// Sleep was requested; still waiting for peripherals to power down.
    WaitingForPeripherals(SleepReason),
    /// Peripherals are down; storage was flushed and the power was cut.
    PoweredOff(SleepReason),
}

/// Watches for an idle device and takes it into deep sleep.
pub struct Sleep<C, S, P, D> {
    clock: C,
    state: S,
    power: P,
    delay: D,
    policy: Policy,
}

impl<C: Clock, S: StateCell, P: PowerControl, D: DelayNs> Sleep<C, S, P, D> {
    /// Wire the clock and the power switch to the state they act on.
    pub fn new(clock: C, state: S, power: P, delay: D, policy: Policy) -> Self {
        Self {
            clock,
            state,
            power,
            delay,
            policy,
        }
    }

    /// Watch forever.
    pub async fn run(mut self) -> ! {
        loop {
            self.step().await;
        }
    }

    /// Reconsider once, then wait out the poll interval.
    pub async fn step(&mut self) -> Step {
        let now = self.clock.now_ms();
        let (sleep_state, measurement_status, connected, idle_ms) = self.state.with(|state| {
            (
                state.sleep_state,
                state.measurement_status,
                state.is_ble_connected(),
                state.get_inactivity_elapsed_ms(now),
            )
        });

        let outcome = match sleep_state {
            // A run in progress is activity by definition, so the timeout only
            // applies to a device sitting still.
            SleepState::Awake if measurement_status != MeasurementTaskStatus::Disabled => {
                Step::Awake { idle_ms }
            }
            // So is a connected client. An app open between hangs sends nothing
            // for minutes at a time, and System OFF arms no wake source, so
            // timing out here powered the device off under a user who was still
            // using it. The clock restarts from the disconnect instead
            // (`DeviceState::on_ble_disconnected` records activity).
            SleepState::Awake if connected => Step::Awake { idle_ms },
            SleepState::Awake if idle_ms >= self.policy.idle_timeout_ms => {
                if self.policy.sleep_when_idle {
                    self.state
                        .with_mut(|state| state.request_sleep(SleepReason::IdleTimeout));
                    Step::RequestedSleep(SleepReason::IdleTimeout)
                } else {
                    // Reset the clock rather than simply doing nothing, so the
                    // next pass is a fresh window instead of re-deciding the
                    // same expired one every second.
                    self.state.with_mut(|state| state.record_activity(now));
                    Step::StayedAwake { idle_ms }
                }
            }
            SleepState::Awake => Step::Awake { idle_ms },
            // The measurement task owns the sensor, so it is what powers the
            // sensor down and then marks the state ready. Waiting here is
            // waiting for that.
            SleepState::Requested(reason) => Step::WaitingForPeripherals(reason),
            SleepState::Ready(reason) => {
                self.power.flush_storage().await;
                self.delay.delay_ms(SETTLE_MS).await;
                self.power.power_off().await;
                Step::PoweredOff(reason)
            }
        };

        self.delay.delay_ms(POLL_INTERVAL_MS).await;
        outcome
    }
}

#[cfg(test)]
mod tests {
    use core::cell::{Cell, RefCell};

    use super::*;
    use crate::{
        app::test_doubles::RecordingDelay,
        platform::test_doubles::{TestClock, TestState},
    };

    /// A power switch that records what it was asked to do.
    #[derive(Default)]
    struct SpyPower {
        actions: RefCell<Vec<&'static str>>,
    }

    impl PowerControl for &SpyPower {
        async fn flush_storage(&mut self) {
            self.actions.borrow_mut().push("flush");
        }

        async fn power_off(&mut self) {
            self.actions.borrow_mut().push("off");
        }
    }

    struct Harness {
        time: Cell<u32>,
        state: TestState,
        power: SpyPower,
        delay: RecordingDelay,
    }

    impl Harness {
        fn new() -> Self {
            Self {
                time: Cell::new(0),
                state: TestState::default(),
                power: SpyPower::default(),
                delay: RecordingDelay::default(),
            }
        }

        fn loop_(
            &self,
            policy: Policy,
        ) -> Sleep<TestClock<'_>, &TestState, &SpyPower, RecordingDelay> {
            Sleep::new(
                TestClock::new(&self.time),
                &self.state,
                &self.power,
                self.delay.clone(),
                policy,
            )
        }

        fn actions(&self) -> Vec<&'static str> {
            self.power.actions.borrow().clone()
        }
    }

    #[test]
    fn a_busy_device_is_left_alone() {
        let harness = Harness::new();
        let mut sleep = harness.loop_(Policy::PRODUCTION);
        harness.time.set(1_000);
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::Awake { idle_ms: 1_000 }
        );
        assert!(harness.actions().is_empty());
    }

    #[test]
    fn an_idle_device_sleeps_once_the_timeout_expires() {
        let harness = Harness::new();
        let mut sleep = harness.loop_(Policy::PRODUCTION);

        harness.time.set(IDLE_TIMEOUT_MS - 1);
        assert!(matches!(
            pollster::block_on(sleep.step()),
            Step::Awake { .. }
        ));

        harness.time.set(IDLE_TIMEOUT_MS);
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::RequestedSleep(SleepReason::IdleTimeout)
        );
    }

    #[test]
    fn a_measurement_in_progress_holds_off_the_idle_timeout() {
        // A pull lasting longer than the timeout must not have the device
        // switch itself off underneath it.
        let harness = Harness::new();
        harness.state.with_mut(|state| state.start_measurement(0));
        let mut sleep = harness.loop_(Policy::PRODUCTION);

        harness.time.set(IDLE_TIMEOUT_MS * 3);
        assert!(matches!(
            pollster::block_on(sleep.step()),
            Step::Awake { .. }
        ));
        assert_eq!(
            harness.state.with(|state| state.sleep_state),
            SleepState::Awake
        );
    }

    #[test]
    fn a_connected_client_holds_off_the_idle_timeout() {
        // An app left open between hangs sends nothing for minutes; the device
        // must not power off under it.
        let harness = Harness::new();
        harness.state.with_mut(|state| state.on_ble_connected(0));
        let mut sleep = harness.loop_(Policy::PRODUCTION);

        harness.time.set(IDLE_TIMEOUT_MS * 3);
        assert!(matches!(
            pollster::block_on(sleep.step()),
            Step::Awake { .. }
        ));
        assert_eq!(
            harness.state.with(|state| state.sleep_state),
            SleepState::Awake
        );
    }

    #[test]
    fn the_idle_timeout_starts_over_when_the_client_disconnects() {
        let harness = Harness::new();
        harness.state.with_mut(|state| state.on_ble_connected(0));
        let disconnected_at = IDLE_TIMEOUT_MS * 3;
        harness
            .state
            .with_mut(|state| state.on_ble_disconnected(disconnected_at));
        let mut sleep = harness.loop_(Policy::PRODUCTION);

        harness.time.set(disconnected_at + IDLE_TIMEOUT_MS - 1);
        assert!(matches!(
            pollster::block_on(sleep.step()),
            Step::Awake { .. }
        ));

        harness.time.set(disconnected_at + IDLE_TIMEOUT_MS);
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::RequestedSleep(SleepReason::IdleTimeout)
        );
    }

    #[test]
    fn a_bench_board_stays_awake_and_restarts_its_own_clock() {
        // Resetting the clock is the part worth pinning: without it every
        // subsequent pass re-decides the same expired window, and the log fills
        // with one line a second forever.
        let harness = Harness::new();
        let mut sleep = harness.loop_(Policy::BENCH);

        harness.time.set(IDLE_TIMEOUT_MS);
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::StayedAwake {
                idle_ms: IDLE_TIMEOUT_MS
            }
        );

        harness.time.set(IDLE_TIMEOUT_MS + 1_000);
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::Awake { idle_ms: 1_000 },
            "the window should have restarted"
        );
        assert!(harness.actions().is_empty());
    }

    #[test]
    fn a_client_shutdown_sleeps_a_bench_board_too() {
        // ISSUES.md section 1. Whether a client's `Shutdown` *requests* sleep is
        // `Policy::shutdown_command_powers_off`, decided where the command is
        // applied. Once the request exists it is honoured unconditionally,
        // including on a bench board: something asked for this deliberately, and
        // a sleep loop that second-guessed a commanded shutdown would leave the
        // state machine with a request nothing ever clears.
        let harness = Harness::new();
        harness
            .state
            .with_mut(|state| state.request_sleep(SleepReason::ShutdownCommand));
        let mut sleep = harness.loop_(Policy::BENCH);

        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::WaitingForPeripherals(SleepReason::ShutdownCommand)
        );
        harness.state.with_mut(|state| state.mark_sleep_ready());
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::PoweredOff(SleepReason::ShutdownCommand)
        );
        assert_eq!(harness.actions(), vec!["flush", "off"]);
    }

    #[test]
    fn the_power_never_goes_before_the_peripherals_are_down() {
        // The measurement task owns the sensor and marks the state ready; going
        // straight to System OFF would cut power mid-transaction on the bus.
        let harness = Harness::new();
        harness
            .state
            .with_mut(|state| state.request_sleep(SleepReason::IdleTimeout));
        let mut sleep = harness.loop_(Policy::PRODUCTION);

        for _ in 0..5 {
            assert_eq!(
                pollster::block_on(sleep.step()),
                Step::WaitingForPeripherals(SleepReason::IdleTimeout)
            );
        }
        assert!(harness.actions().is_empty(), "powered off too early");
    }

    #[test]
    fn storage_is_flushed_before_the_power_goes_and_is_given_time_to_settle() {
        let harness = Harness::new();
        harness
            .state
            .with_mut(|state| state.request_sleep(SleepReason::IdleTimeout));
        harness.state.with_mut(|state| state.mark_sleep_ready());

        let mut sleep = harness.loop_(Policy::PRODUCTION);
        pollster::block_on(sleep.step());

        assert_eq!(harness.actions(), vec!["flush", "off"]);
        let waits = harness.delay.waits_ms();
        assert_eq!(
            waits,
            vec![SETTLE_MS, POLL_INTERVAL_MS],
            "the settle must fall between the flush and the power cut"
        );
    }

    #[test]
    fn activity_arriving_before_the_power_goes_cancels_an_idle_sleep() {
        let harness = Harness::new();
        let mut sleep = harness.loop_(Policy::PRODUCTION);

        harness.time.set(IDLE_TIMEOUT_MS);
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::RequestedSleep(SleepReason::IdleTimeout)
        );

        harness
            .state
            .with_mut(|state| state.record_activity(IDLE_TIMEOUT_MS));
        assert_eq!(pollster::block_on(sleep.step()), Step::Awake { idle_ms: 0 });
        assert!(harness.actions().is_empty());
    }

    #[test]
    fn requesting_sleep_twice_does_not_restart_the_shutdown() {
        // The loop polls once a second; the second pass must observe the
        // pending request rather than issue a fresh one.
        let harness = Harness::new();
        let mut sleep = harness.loop_(Policy::PRODUCTION);

        harness.time.set(IDLE_TIMEOUT_MS);
        pollster::block_on(sleep.step());
        harness.time.set(IDLE_TIMEOUT_MS + 1_000);
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::WaitingForPeripherals(SleepReason::IdleTimeout)
        );
    }

    #[test]
    fn the_idle_timeout_survives_the_millisecond_counter_wrapping() {
        // A plain subtraction would read ~49 days of idleness the instant the
        // counter wraps and sleep the device mid-session.
        let harness = Harness::new();
        harness.time.set(u32::MAX - 1_000);
        harness
            .state
            .with_mut(|state| state.record_activity(u32::MAX - 1_000));

        let mut sleep = harness.loop_(Policy::PRODUCTION);
        // 1000 ms to reach `u32::MAX`, one more tick to wrap to 0, then 2000.
        harness.time.set(2_000);
        assert_eq!(
            pollster::block_on(sleep.step()),
            Step::Awake { idle_ms: 3_001 }
        );
    }

    #[test]
    fn the_timeout_is_long_enough_to_be_usable_and_short_enough_to_save_power() {
        const { assert!(IDLE_TIMEOUT_MS >= 60_000 && IDLE_TIMEOUT_MS < 600_000) };
        const { assert!(POLL_INTERVAL_MS <= IDLE_TIMEOUT_MS / 10) };
    }
}
