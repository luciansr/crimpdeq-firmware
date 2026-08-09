//! Serving one client's commands, until the link ends.
//!
//! This is the last piece of the Progressor protocol that was stuck inside the
//! radio. The decoding was already [`crate::progressor::state::process`] and
//! host-tested; what sat above it — which writes count as activity, what a
//! malformed one does, which queue an answer goes on — was inside a
//! `trouble-host` event callback and reachable only by flashing a board.

use crate::{
    platform::{Clock, Link, PacketSink, StateCell},
    progressor::{
        ControlOpCode,
        MAX_CONTROL_POINT_PAYLOAD,
        state::{OnShutdown, Outcome, Rejection, process},
    },
};

/// What one command did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// A command was handled; the device state carries what happens next.
    Handled(ControlOpCode),
    /// A command was answered immediately.
    Answered(ControlOpCode),
    /// A command's answer could not be queued and was lost.
    ///
    /// Means several commands went unanswered — the control queue is only deep
    /// enough for the longest burst the protocol produces — so it is a fault
    /// report, not backpressure.
    AnswerDropped(ControlOpCode),
    /// A known command arrived with a payload that did not decode.
    Rejected(Rejection),
    /// A byte that is not a command at all.
    ///
    /// Still counts as activity: something is talking to the device, even if it
    /// is talking nonsense, and a client that keeps a link open with a private
    /// opcode should not have the device sleep underneath it.
    Unknown(u8),
    /// A write with nothing in it. Also counts as activity.
    Empty,
}

/// Why serving a connection ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ended {
    /// The client went away.
    Disconnected,
}

/// Handle commands from one client until the link ends.
///
/// Returns when the client disconnects. **Stops the measurement on the way
/// out**: a run belongs to the client that asked for it, and leaving one going
/// would have the next client join a stream it never started — and the device
/// never go idle, so never sleep.
///
/// `on_step` sees every command's outcome. It exists because this crate has no
/// logger and the outcomes are worth logging: "which opcode arrived" is how
/// ISSUES.md section 2 was diagnosed, and a rejected payload that says nothing
/// is indistinguishable from a command that did nothing. A plain `FnMut`, not
/// something async, so it cannot wait inside the connection loop.
pub async fn serve<L, S, C, K>(
    link: L,
    state: S,
    clock: C,
    sink: K,
    on_shutdown: OnShutdown,
    mut on_step: impl FnMut(Step),
) -> Ended
where
    L: Link,
    S: StateCell,
    C: Clock,
    K: PacketSink,
{
    let mut buffer = [0u8; MAX_CONTROL_POINT_PAYLOAD];
    while let Some(length) = link.next_command(&mut buffer).await {
        on_step(handle(
            &buffer[..length],
            &state,
            &clock,
            &sink,
            on_shutdown,
        ));
    }

    let now = clock.now_ms();
    state.with_mut(|state| state.stop_measurement(now));
    Ended::Disconnected
}

/// Decode one Control Point write and queue whatever it should answer with.
///
/// Synchronous, and that is not incidental: every path here has to complete
/// before the next command is read, and the one queue it touches is the
/// non-blocking one.
pub fn handle<S: StateCell, C: Clock, K: PacketSink>(
    command: &[u8],
    state: &S,
    clock: &C,
    sink: &K,
    on_shutdown: OnShutdown,
) -> Step {
    // Read the clock once: this is the instant the write arrived, and every path
    // below stamps activity with the same value.
    let now = clock.now_ms();

    let Some(first) = command.first().copied() else {
        state.with_mut(|state| state.record_activity(now));
        return Step::Empty;
    };
    let Some(op_code) = ControlOpCode::from_byte(first) else {
        state.with_mut(|state| state.record_activity(now));
        return Step::Unknown(first);
    };

    let outcome = state.with_mut(|device_state| {
        // The opcode decides. `SampleBattery` opts out so an app polling the
        // battery on a timer cannot keep an unused device awake forever.
        if op_code.counts_as_activity() {
            device_state.record_activity(now);
        }
        process(op_code, command, now, on_shutdown, device_state)
    });

    match outcome {
        Outcome::Handled => Step::Handled(op_code),
        Outcome::Rejected(reason) => Step::Rejected(reason),
        Outcome::Respond(response) => {
            // The dedicated control queue keeps a command's answer separate from
            // lossy measurement traffic, so a battery reply cannot be evicted by
            // a backlog of force samples.
            if sink.try_send_response(response) {
                Step::AnswerDropped(op_code)
            } else {
                Step::Answered(op_code)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use core::cell::{Cell, RefCell};

    use super::*;
    use crate::{
        app::test_doubles::{Sent, TestSink},
        platform::test_doubles::{TestClock, TestState},
        progressor::state::{MeasurementTaskStatus, SleepReason, SleepState},
    };

    /// A link that replays a script of commands, then disconnects.
    struct FakeLink {
        commands: RefCell<Vec<Vec<u8>>>,
        index: Cell<usize>,
    }

    impl FakeLink {
        fn new(commands: &[&[u8]]) -> Self {
            Self {
                commands: RefCell::new(commands.iter().map(|c| c.to_vec()).collect()),
                index: Cell::new(0),
            }
        }
    }

    impl Link for FakeLink {
        async fn next_command(&self, buffer: &mut [u8]) -> Option<usize> {
            let commands = self.commands.borrow();
            let index = self.index.get();
            let command = commands.get(index)?;
            self.index.set(index + 1);
            let length = command.len().min(buffer.len());
            buffer[..length].copy_from_slice(&command[..length]);
            Some(length)
        }
    }

    struct Harness {
        time: Cell<u32>,
        state: TestState,
        sink: TestSink,
    }

    impl Harness {
        fn new() -> Self {
            Self {
                time: Cell::new(0),
                state: TestState::default(),
                sink: TestSink::new(),
            }
        }

        fn handle(&self, command: &[u8]) -> Step {
            self.handle_with(command, OnShutdown::default())
        }

        fn handle_with(&self, command: &[u8], on_shutdown: OnShutdown) -> Step {
            handle(
                command,
                &self.state,
                &TestClock::new(&self.time),
                &self.sink,
                on_shutdown,
            )
        }

        fn serve(&self, commands: &[&[u8]]) -> Ended {
            self.serve_recording(commands).0
        }

        /// Serve, and keep every outcome the loop reported.
        fn serve_recording(&self, commands: &[&[u8]]) -> (Ended, Vec<Step>) {
            let mut steps = Vec::new();
            let ended = pollster::block_on(serve(
                FakeLink::new(commands),
                &self.state,
                TestClock::new(&self.time),
                &self.sink,
                OnShutdown::default(),
                |step| steps.push(step),
            ));
            (ended, steps)
        }
    }

    fn write(op_code: ControlOpCode, payload: &[u8]) -> Vec<u8> {
        let mut bytes = vec![op_code.as_byte()];
        bytes.extend_from_slice(payload);
        bytes
    }

    // -- the loop ----------------------------------------------------------

    #[test]
    fn serving_ends_when_the_client_goes_away() {
        let harness = Harness::new();
        assert_eq!(harness.serve(&[]), Ended::Disconnected);
    }

    #[test]
    fn a_disconnect_stops_the_run_the_client_started() {
        // Otherwise the next client joins a stream it never asked for, and the
        // device never goes idle, so it never sleeps.
        let harness = Harness::new();
        harness.serve(&[&write(ControlOpCode::StartMeasurement, &[])]);
        assert_eq!(
            harness.state.with(|state| state.measurement_status),
            MeasurementTaskStatus::Disabled
        );
    }

    #[test]
    fn the_loop_reports_every_outcome_so_the_caller_can_log_it() {
        // This crate has no logger, and the outcomes are the diagnostics: which
        // opcode arrived is how ISSUES.md section 2 was diagnosed.
        let harness = Harness::new();
        let (_, steps) = harness.serve_recording(&[
            &write(ControlOpCode::StartMeasurement, &[]),
            &[0x02],
            &[],
            &write(ControlOpCode::AddCalibrationPoint, &[]),
        ]);
        assert_eq!(
            steps,
            vec![
                Step::Handled(ControlOpCode::StartMeasurement),
                Step::Unknown(0x02),
                Step::Empty,
                Step::Rejected(Rejection::CalibrationWeight),
            ]
        );
    }

    #[test]
    fn every_command_in_a_session_is_handled_in_order() {
        let harness = Harness::new();
        harness.serve(&[
            &write(ControlOpCode::GetAppVersion, &[]),
            &write(ControlOpCode::SampleBattery, &[]),
        ]);
        let sent = harness.sink.sent();
        assert_eq!(sent.len(), 2, "{sent:?}");
        assert!(matches!(&sent[0], Sent::Response(text) if text.starts_with("AppVersion")));
        assert!(
            matches!(&sent[1], Sent::Response(text) if text.starts_with("SampleBatteryVoltage"))
        );
    }

    #[test]
    fn an_oversized_write_is_truncated_rather_than_overrunning_the_buffer() {
        // A client can write more than the protocol defines. The buffer is
        // fixed, so the copy has to clamp — and on this device an out-of-bounds
        // panic is a reset.
        let harness = Harness::new();
        let mut huge = vec![ControlOpCode::TareScale.as_byte()];
        huge.extend(core::iter::repeat_n(0xFFu8, 512));
        assert_eq!(harness.serve(&[&huge]), Ended::Disconnected);
    }

    // -- activity ----------------------------------------------------------

    #[test]
    fn a_command_that_counts_as_activity_restarts_the_idle_clock() {
        let harness = Harness::new();
        harness.state.with_mut(|state| state.record_activity(0));
        harness.time.set(90_000);
        harness.handle(&write(ControlOpCode::StartMeasurement, &[]));
        assert_eq!(
            harness.state.with(|state| state.last_activity_time_ms),
            90_000
        );
    }

    #[test]
    fn polling_the_battery_does_not_keep_an_unused_device_awake() {
        // The one opcode that opts out. An app polling on a timer would
        // otherwise hold the device up indefinitely.
        let harness = Harness::new();
        harness.state.with_mut(|state| state.record_activity(0));
        harness.time.set(90_000);
        harness.handle(&write(ControlOpCode::SampleBattery, &[]));
        assert_eq!(harness.state.with(|state| state.last_activity_time_ms), 0);
    }

    #[test]
    fn nonsense_still_counts_as_activity() {
        // Something is talking to the device even if it is talking nonsense, and
        // a client holding a link open with a private opcode should not have the
        // device sleep underneath it.
        for command in [vec![0x01u8], vec![0xFE, 0x00], vec![]] {
            let harness = Harness::new();
            harness.state.with_mut(|state| state.record_activity(0));
            harness.time.set(50_000);
            let step = harness.handle(&command);
            assert!(
                matches!(step, Step::Unknown(_) | Step::Empty),
                "{command:?} gave {step:?}"
            );
            assert_eq!(
                harness.state.with(|state| state.last_activity_time_ms),
                50_000,
                "{command:?} did not count as activity"
            );
        }
    }

    #[test]
    fn an_unknown_opcode_is_named_rather_than_swallowed() {
        let harness = Harness::new();
        assert_eq!(harness.handle(&[0x02]), Step::Unknown(0x02));
        assert!(harness.sink.sent().is_empty());
    }

    // -- answers -----------------------------------------------------------

    #[test]
    fn a_command_with_an_answer_puts_it_on_the_lossless_queue() {
        let harness = Harness::new();
        harness
            .state
            .with_mut(|state| state.battery_voltage = 3_912);
        assert_eq!(
            harness.handle(&write(ControlOpCode::SampleBattery, &[])),
            Step::Answered(ControlOpCode::SampleBattery)
        );
        assert_eq!(
            harness.sink.sent(),
            vec![Sent::Response("SampleBatteryVoltage(3912)".to_string())]
        );
    }

    #[test]
    fn a_command_with_no_answer_queues_nothing() {
        let harness = Harness::new();
        assert_eq!(
            harness.handle(&write(ControlOpCode::StartMeasurement, &[])),
            Step::Handled(ControlOpCode::StartMeasurement)
        );
        assert!(harness.sink.sent().is_empty());
    }

    #[test]
    fn a_lost_answer_is_reported_rather_than_passing_for_success() {
        // A dropped answer looks to the client exactly like a command that did
        // nothing — already two of the open defects here — so the caller has to
        // be able to say so.
        struct FullSink;
        impl PacketSink for FullSink {
            async fn send_response(&self, _response: crate::progressor::Response<'_>) {}
            fn try_send_response(&self, _response: crate::progressor::Response<'_>) -> bool {
                true
            }
            fn try_send_measurement(&self, _samples: &[(f32, u32)]) -> bool {
                true
            }
            fn clear(&self) {}
        }

        let harness = Harness::new();
        let step = handle(
            &write(ControlOpCode::SampleBattery, &[]),
            &harness.state,
            &TestClock::new(&harness.time),
            &FullSink,
            OnShutdown::default(),
        );
        assert_eq!(step, Step::AnswerDropped(ControlOpCode::SampleBattery));
    }

    #[test]
    fn a_malformed_payload_is_rejected_with_its_reason() {
        let harness = Harness::new();
        let step = harness.handle(&write(ControlOpCode::AddCalibrationPoint, &[]));
        assert_eq!(step, Step::Rejected(Rejection::CalibrationWeight));
        assert!(harness.sink.sent().is_empty());
        assert_eq!(
            harness.state.with(|state| state.measurement_status),
            MeasurementTaskStatus::Disabled,
            "a rejected command must not half-apply"
        );
    }

    // -- protocol behaviour reaching the state -----------------------------

    /// ISSUES.md section 1: app.crimpdeq.com sends this as disconnect cleanup.
    /// By default it stops the run and leaves the device awake — a client going
    /// away is not a user asking to power down.
    #[test]
    fn shutdown_stops_the_run_without_powering_off() {
        let harness = Harness::new();
        harness.handle(&write(ControlOpCode::StartMeasurement, &[]));
        harness.handle(&write(ControlOpCode::Shutdown, &[]));
        assert_eq!(
            harness.state.with(|state| state.sleep_state),
            SleepState::Awake
        );
        assert_eq!(
            harness.state.with(|state| state.measurement_status),
            crate::progressor::state::MeasurementTaskStatus::Disabled
        );
    }

    /// And still reaches the sleep state on a build that obeys it literally.
    #[test]
    fn shutdown_reaches_the_sleep_state_when_the_build_obeys_it() {
        let harness = Harness::new();
        harness.handle_with(&write(ControlOpCode::Shutdown, &[]), OnShutdown::PowerOff);
        assert_eq!(
            harness.state.with(|state| state.sleep_state),
            SleepState::Requested(SleepReason::ShutdownCommand)
        );
    }

    #[test]
    fn start_then_stop_leaves_the_run_stopped_and_the_epoch_bumped() {
        // ISSUES.md section 2: this exact pair is what a client actually sends,
        // and the run has to survive being started before it is stopped.
        let harness = Harness::new();
        harness.handle(&write(ControlOpCode::StartMeasurement, &[]));
        assert_eq!(harness.state.with(|state| state.measurement_epoch), 1);
        harness.handle(&write(ControlOpCode::StopMeasurement, &[]));
        assert_eq!(
            harness.state.with(|state| state.measurement_status),
            MeasurementTaskStatus::Disabled
        );
        assert_eq!(harness.state.with(|state| state.measurement_epoch), 1);
    }

    #[test]
    fn a_calibration_write_carries_its_weight_through_to_the_state() {
        let harness = Harness::new();
        harness.handle(&write(
            ControlOpCode::AddCalibrationPoint,
            &12.5f32.to_le_bytes(),
        ));
        assert_eq!(
            harness.state.with(|state| state.measurement_status),
            MeasurementTaskStatus::Calibration(12.5)
        );
    }
}
