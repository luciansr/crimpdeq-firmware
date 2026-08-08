//! Sampling the battery, and warning before it runs out.
//!
//! The split here is deliberate and is the one the [`BatterySensor`] port
//! exists to draw. **What a reading means is the controller's business**; what
//! to *do* about it is not. Every board answers "how many millivolts" its own
//! way — a divider and a 12-bit converter on one, a different divider ratio and a
//! different converter on the next, a fuel gauge over a bus on a board that has
//! one — but every board then publishes it to the same device state, warns once with the same
//! `0x04` response, and gives that warning the same moment to leave before the
//! power goes. That second half is this loop, and it is shared.

use embedded_hal_async::delay::DelayNs;

use crate::{
    battery::{LowBatteryMonitor, reported_battery_mv},
    platform::{BatterySensor, PacketSink, StateCell},
    progressor::{Response, state::SleepReason},
};

/// How often the battery is sampled, in milliseconds.
///
/// A LiPo does not move fast, and each reading costs the controller an averaged
/// burst of conversions, so this is slow on purpose.
pub const SAMPLE_INTERVAL_MS: u32 = 45_000;

/// How long the empty-battery warning is given to leave before the device sleeps.
///
/// The API says an empty battery produces response `0x04` and then the device
/// powers off. Sending and immediately sleeping would usually lose the
/// notification, and an app that only ever sees the device vanish cannot tell a
/// flat pack from a fault.
pub const WARNING_DRAIN_MS: u32 = 500;

/// What the battery loop should do about a board with no pack fitted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Report a nominal healthy pack when the reading is implausibly low.
    ///
    /// A bench board usually has no battery, so a divider input **floats** —
    /// this one read 1492 mV. Apps display that as a dead battery and at least
    /// one treats it as a reason not to start measuring at all, so the device
    /// looks broken for a reason that has nothing to do with what is being
    /// tested. A real pack on such a board still reports itself.
    ///
    /// Meaningless on a controller with a fuel gauge, which knows whether a cell
    /// is present and never invents a reading — harmless there rather than
    /// wrong, because the substitution only triggers below a voltage no live
    /// cell reaches.
    pub substitute_absent_pack: bool,
    /// Power the device down after warning that the battery is empty.
    ///
    /// Off on a bench board for the same reason: powering down on a floating
    /// reading costs a physical reset or a power cycle.
    pub shutdown_when_empty: bool,
}

impl Policy {
    /// What a shipped device does: trust the reading, and sleep when empty.
    pub const PRODUCTION: Policy = Policy {
        substitute_absent_pack: false,
        shutdown_when_empty: true,
    };

    /// What a board with a mocked load cell does: assume no pack is fitted, and
    /// never strand itself.
    pub const BENCH: Policy = Policy {
        substitute_absent_pack: true,
        shutdown_when_empty: false,
    };
}

/// What one pass of the battery loop found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    /// What the controller actually reported, in millivolts.
    pub measured_mv: u32,
    /// What was published to the device state — the same, unless a pack was
    /// substituted for an implausible reading.
    pub reported_mv: u32,
    /// An empty-battery warning was sent this pass.
    pub warned: bool,
    /// Deep sleep was requested this pass.
    pub requested_shutdown: bool,
}

/// Samples the battery on a slow timer and publishes it.
pub struct Battery<B, S, K, D> {
    sensor: B,
    state: S,
    sink: K,
    delay: D,
    policy: Policy,
    monitor: LowBatteryMonitor,
}

impl<B: BatterySensor, S: StateCell, K: PacketSink, D: DelayNs> Battery<B, S, K, D> {
    /// Wire the controller's battery reading to the state and the queue.
    pub fn new(sensor: B, state: S, sink: K, delay: D, policy: Policy) -> Self {
        Self {
            sensor,
            state,
            sink,
            delay,
            policy,
            monitor: LowBatteryMonitor::new(),
        }
    }

    /// Sample forever.
    pub async fn run(mut self) -> ! {
        loop {
            self.step().await;
        }
    }

    /// One reading, then wait out the sample interval.
    pub async fn step(&mut self) -> Step {
        let measured_mv = self.sensor.read_mv().await;
        let reported_mv = if self.policy.substitute_absent_pack {
            reported_battery_mv(measured_mv)
        } else {
            measured_mv
        };

        self.state
            .with_mut(|state| state.battery_voltage = reported_mv);

        // The monitor sees what is *reported*, not what was measured. Feeding it
        // the raw reading on a bench board would warn — and under a production
        // policy, shut down — over a floating input, which is exactly the
        // failure the substitution exists to prevent.
        let mut step = Step {
            measured_mv,
            reported_mv,
            warned: false,
            requested_shutdown: false,
        };

        if self.monitor.update(reported_mv) {
            step.warned = true;
            // The lossless queue: this is the last thing some clients will ever
            // hear from the device.
            self.sink.send_response(Response::LowPowerWarning).await;

            if self.policy.shutdown_when_empty {
                self.delay.delay_ms(WARNING_DRAIN_MS).await;
                self.state
                    .with_mut(|state| state.request_sleep(SleepReason::ShutdownCommand));
                step.requested_shutdown = true;
            }
        }

        self.delay.delay_ms(SAMPLE_INTERVAL_MS).await;
        step
    }
}

#[cfg(test)]
mod tests {
    use core::cell::RefCell;

    use super::*;
    use crate::{
        app::test_doubles::{RecordingDelay, Sent, TestSink},
        battery::{CONFIRMATIONS_BEFORE_WARNING, LOW_BATTERY_MV, NOMINAL_BATTERY_MV},
        platform::test_doubles::TestState,
        progressor::state::SleepState,
    };

    /// A controller that returns a scripted sequence, repeating the last value.
    ///
    /// Deliberately returns millivolts with no arithmetic of its own: what this
    /// double stands in for is *any* controller, including one whose number came
    /// from a fuel gauge rather than an ADC.
    struct ScriptedBattery {
        readings: Vec<u32>,
        index: RefCell<usize>,
    }

    impl ScriptedBattery {
        fn new(readings: &[u32]) -> Self {
            Self {
                readings: readings.to_vec(),
                index: RefCell::new(0),
            }
        }
    }

    impl BatterySensor for ScriptedBattery {
        async fn read_mv(&mut self) -> u32 {
            let mut index = self.index.borrow_mut();
            let value = self.readings[(*index).min(self.readings.len() - 1)];
            *index += 1;
            value
        }
    }

    struct Harness {
        state: TestState,
        sink: TestSink,
        delay: RecordingDelay,
    }

    impl Harness {
        fn new() -> Self {
            Self {
                state: TestState::default(),
                sink: TestSink::new(),
                delay: RecordingDelay::default(),
            }
        }

        fn drive(&self, readings: &[u32], policy: Policy, steps: usize) -> Vec<Step> {
            let mut loop_ = Battery::new(
                ScriptedBattery::new(readings),
                &self.state,
                &self.sink,
                self.delay.clone(),
                policy,
            );
            pollster::block_on(async {
                let mut out = Vec::new();
                for _ in 0..steps {
                    out.push(loop_.step().await);
                }
                out
            })
        }
    }

    #[test]
    fn a_healthy_reading_is_published_untouched() {
        let harness = Harness::new();
        let steps = harness.drive(&[3_912], Policy::PRODUCTION, 1);
        assert_eq!(steps[0].reported_mv, 3_912);
        assert!(!steps[0].warned);
        assert_eq!(harness.state.with(|state| state.battery_voltage), 3_912);
        assert!(harness.sink.sent().is_empty());
    }

    #[test]
    fn whatever_the_controller_reports_is_what_reaches_the_client() {
        // The loop does no conversion of its own — that is the controller's,
        // and this pins that nothing here second-guesses it.
        let harness = Harness::new();
        for millivolts in [2_100, 3_300, 3_700, 4_200] {
            let steps = harness.drive(&[millivolts], Policy::PRODUCTION, 1);
            assert_eq!(steps[0].measured_mv, millivolts);
            assert_eq!(steps[0].reported_mv, millivolts);
        }
    }

    #[test]
    fn a_bench_board_reports_a_nominal_pack_for_a_floating_input() {
        // The measured value is still reported back, so a log can tell "no pack
        // fitted" from "the divider is reading correctly".
        let harness = Harness::new();
        let steps = harness.drive(&[1_492], Policy::BENCH, 1);
        assert_eq!(steps[0].measured_mv, 1_492);
        assert_eq!(steps[0].reported_mv, NOMINAL_BATTERY_MV);
        assert_eq!(
            harness.state.with(|state| state.battery_voltage),
            NOMINAL_BATTERY_MV
        );
    }

    #[test]
    fn a_real_pack_on_a_bench_board_still_reports_itself() {
        let harness = Harness::new();
        let steps = harness.drive(&[3_780], Policy::BENCH, 1);
        assert_eq!(steps[0].reported_mv, 3_780);
    }

    #[test]
    fn a_production_board_never_substitutes_a_pack_it_cannot_see() {
        // The substitution is a bench concession. On a shipped device a reading
        // this low is real, and hiding it would hide a flat battery.
        let harness = Harness::new();
        let steps = harness.drive(&[1_492], Policy::PRODUCTION, 1);
        assert_eq!(steps[0].reported_mv, 1_492);
    }

    #[test]
    fn a_bench_board_never_shuts_itself_down_over_the_battery() {
        // The defect this prevents: a floating input warns, the device powers
        // off, and recovering it costs a physical reset or a power cycle on a
        // board whose whole purpose is to be left running.
        let harness = Harness::new();
        let steps = harness.drive(&[1_492], Policy::BENCH, 8);
        assert!(steps.iter().all(|step| !step.requested_shutdown));
        assert!(steps.iter().all(|step| !step.warned));
        assert_eq!(
            harness.state.with(|state| state.sleep_state),
            SleepState::Awake
        );
    }

    #[test]
    fn an_empty_pack_is_warned_about_before_the_device_sleeps() {
        // Order matters: an app that only ever sees the device vanish cannot
        // tell a flat pack from a fault.
        let harness = Harness::new();
        let empty = LOW_BATTERY_MV - 100;
        let steps = harness.drive(&[empty], Policy::PRODUCTION, 4);

        let warning = steps
            .iter()
            .position(|step| step.warned)
            .expect("no warning");
        assert!(steps[warning].requested_shutdown);
        assert_eq!(
            harness.sink.sent(),
            vec![Sent::Response("LowPowerWarning".to_string())],
            "exactly one warning, on the lossless queue"
        );
        assert!(matches!(
            harness.state.with(|state| state.sleep_state),
            SleepState::Requested(SleepReason::ShutdownCommand)
        ));
    }

    #[test]
    fn a_single_low_reading_is_not_enough_to_shut_the_device_down() {
        // The monitor wants repeated confirmation; a lone dip — a current spike
        // during a radio burst, say — must not power the device off mid-session.
        let harness = Harness::new();
        let steps = harness.drive(&[LOW_BATTERY_MV - 100], Policy::PRODUCTION, 1);
        assert!(!steps[0].warned, "warned on the first reading");
        const { assert!(CONFIRMATIONS_BEFORE_WARNING > 1) };
    }

    #[test]
    fn a_pack_that_recovers_is_never_warned_about() {
        let harness = Harness::new();
        // One low reading, then healthy ones for as long as it would have taken
        // to confirm.
        let mut readings = vec![LOW_BATTERY_MV - 100];
        readings.extend(core::iter::repeat_n(3_900, 8));
        let steps = harness.drive(&readings, Policy::PRODUCTION, 9);
        assert!(steps.iter().all(|step| !step.warned), "{steps:?}");
    }

    #[test]
    fn the_warning_is_given_time_to_leave_before_sleep_is_requested() {
        let harness = Harness::new();
        harness.drive(&[LOW_BATTERY_MV - 100], Policy::PRODUCTION, 4);
        assert!(
            harness.delay.waits_ms().contains(&WARNING_DRAIN_MS),
            "no drain wait: {:?}",
            harness.delay.waits_ms()
        );
    }

    #[test]
    fn sampling_is_slow_enough_not_to_cost_anything() {
        let harness = Harness::new();
        harness.drive(&[3_900], Policy::PRODUCTION, 3);
        assert_eq!(
            harness.delay.waits_ms(),
            vec![SAMPLE_INTERVAL_MS; 3],
            "every pass should wait out the full interval"
        );
        const { assert!(SAMPLE_INTERVAL_MS >= 30_000) };
    }

    #[test]
    fn only_one_warning_is_ever_sent_however_long_the_pack_stays_empty() {
        // A client that gets a low-power notification every 45 seconds cannot
        // distinguish "still empty" from "emptied again", and the queue it
        // arrives on is the lossless one shared with command responses.
        let harness = Harness::new();
        harness.drive(&[LOW_BATTERY_MV - 100], Policy::PRODUCTION, 12);
        assert_eq!(harness.sink.sent().len(), 1);
    }
}
