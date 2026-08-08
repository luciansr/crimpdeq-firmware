//! Driving the status display from the shared device state.

use embedded_hal_async::delay::DelayNs;

use crate::{
    platform::{Indicator as IndicatorPort, StateCell},
    progressor::state::{MeasurementTaskStatus, SleepState},
    status::{DeviceStatus, StatusSnapshot},
};

/// What one pass of the indicator loop did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// A frame was pushed to the display.
    Showed(DeviceStatus),
    /// The device went to sleep and the display was blanked.
    Blanked,
    /// The device is still asleep and the display is already blank.
    ///
    /// Distinct from [`Step::Blanked`] because blanking is an action with a cost
    /// — a WS2812 frame is a DMA transfer — and doing it once per refresh for
    /// the whole of a deep sleep would be pointless traffic.
    StayedBlank,
}

/// Shows what the device is doing, one frame per refresh.
///
/// Reads the state rather than being pushed to, so nothing else in the firmware
/// has to know an indicator exists.
pub struct Indicator<I, S, D> {
    indicator: I,
    state: S,
    delay: D,
    blanked: bool,
}

impl<I: IndicatorPort, S: StateCell, D: DelayNs> Indicator<I, S, D> {
    /// Wire the display to the state it reflects.
    pub fn new(indicator: I, state: S, delay: D) -> Self {
        Self {
            indicator,
            state,
            delay,
            blanked: false,
        }
    }

    /// Refresh forever.
    pub async fn run(mut self) -> ! {
        loop {
            self.step().await;
        }
    }

    /// One frame, then wait out the refresh period.
    ///
    /// Public, and the split from [`Indicator::run`] is what makes any of this
    /// testable: a host test drives a bounded number of steps instead of an
    /// executor that never returns, and supplies a delay that records the
    /// duration and returns immediately.
    pub async fn step(&mut self) -> Step {
        let snapshot = self.state.with(|state| StatusSnapshot {
            sleeping: state.sleep_state != SleepState::Awake,
            measuring: state.measurement_status == MeasurementTaskStatus::Enabled,
            connected: state.is_ble_connected(),
            battery_mv: state.battery_voltage,
            load_kg: state.latest_load_kg,
        });

        let outcome = match DeviceStatus::from_snapshot(snapshot) {
            Some(status) => {
                self.blanked = false;
                self.indicator.show(status).await;
                Step::Showed(status)
            }
            // Blank before deep sleep and leave it blanked. Power discipline:
            // the LED's own controller still draws its quiescent current while
            // VCC is connected, but nothing is emitted.
            None if self.blanked => Step::StayedBlank,
            None => {
                self.indicator.off().await;
                self.blanked = true;
                Step::Blanked
            }
        };

        let period_ms = 1_000 / self.indicator.refresh_hz().max(1);
        self.delay.delay_ms(period_ms).await;
        outcome
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        app::test_doubles::RecordingDelay,
        platform::{NoIndicator, test_doubles::TestState},
        progressor::state::SleepReason,
        status::Rgb,
    };

    /// An indicator that records every frame it was asked to show.
    #[derive(Default)]
    struct SpyIndicator {
        frames: Vec<Option<DeviceStatus>>,
        refresh_hz: u32,
    }

    impl SpyIndicator {
        fn new(refresh_hz: u32) -> Self {
            Self {
                frames: Vec::new(),
                refresh_hz,
            }
        }
    }

    impl IndicatorPort for SpyIndicator {
        async fn show(&mut self, status: DeviceStatus) {
            self.frames.push(Some(status));
        }

        async fn off(&mut self) {
            self.frames.push(None);
        }

        fn refresh_hz(&self) -> u32 {
            self.refresh_hz
        }
    }

    fn drive(
        state: &TestState,
        refresh_hz: u32,
        steps: usize,
    ) -> (Vec<Step>, Vec<Option<DeviceStatus>>, Vec<u32>) {
        let delay = RecordingDelay::default();
        let mut loop_ = Indicator::new(SpyIndicator::new(refresh_hz), state, delay.clone());
        let outcomes = pollster::block_on(async {
            let mut outcomes = Vec::new();
            for _ in 0..steps {
                outcomes.push(loop_.step().await);
            }
            outcomes
        });
        (outcomes, loop_.indicator.frames, delay.waits_ms())
    }

    #[test]
    fn an_idle_disconnected_device_advertises() {
        let state = TestState::default();
        let (outcomes, frames, _) = drive(&state, 30, 2);
        assert_eq!(outcomes[0], Step::Showed(DeviceStatus::Advertising));
        assert_eq!(frames.len(), 2);
    }

    #[test]
    fn the_display_follows_the_state_as_it_changes() {
        let state = TestState::default();
        let (first, _, _) = drive(&state, 30, 1);
        assert_eq!(first[0], Step::Showed(DeviceStatus::Advertising));

        state.with_mut(|state| state.on_ble_connected(0));
        let (second, _, _) = drive(&state, 30, 1);
        assert_eq!(second[0], Step::Showed(DeviceStatus::Connected));

        state.with_mut(|state| {
            state.start_measurement(0);
            state.latest_load_kg = 31.5;
        });
        let (third, _, _) = drive(&state, 30, 1);
        assert_eq!(
            third[0],
            Step::Showed(DeviceStatus::Measuring { load_kg: 31.5 })
        );
    }

    #[test]
    fn going_to_sleep_blanks_the_display_exactly_once() {
        // The property worth pinning: blanking is a DMA transfer, and repeating
        // it every refresh for the whole of a deep sleep is pointless traffic on
        // a device that went to sleep to save power.
        let state = TestState::default();
        state.with_mut(|state| state.request_sleep(SleepReason::ShutdownCommand));

        let (outcomes, frames, _) = drive(&state, 30, 4);
        assert_eq!(outcomes[0], Step::Blanked);
        assert!(
            outcomes[1..].iter().all(|step| *step == Step::StayedBlank),
            "{outcomes:?}"
        );
        assert_eq!(frames, vec![None], "the display was touched more than once");
    }

    #[test]
    fn waking_up_relights_the_display() {
        // An idle sleep request is cancelled by activity, so the blank has to be
        // undone — and a second sleep must blank again rather than assume it is
        // still off.
        let state = TestState::default();
        state.with_mut(|state| state.request_sleep(SleepReason::IdleTimeout));
        let (first, _, _) = drive(&state, 30, 2);
        assert_eq!(first, vec![Step::Blanked, Step::StayedBlank]);

        state.with_mut(|state| state.record_activity(1_000));
        let (second, _, _) = drive(&state, 30, 1);
        assert_eq!(second[0], Step::Showed(DeviceStatus::Advertising));

        state.with_mut(|state| state.request_sleep(SleepReason::IdleTimeout));
        let (third, _, _) = drive(&state, 30, 1);
        assert_eq!(third[0], Step::Blanked, "a second sleep must blank again");
    }

    #[test]
    fn the_refresh_period_comes_from_the_indicator_not_the_loop() {
        // The rate is a property of the hardware — a breathing animation needs
        // frames often enough not to step — so the display picks it.
        let state = TestState::default();
        let (_, _, waits) = drive(&state, 30, 3);
        assert_eq!(waits, vec![33, 33, 33]);

        let (_, _, waits) = drive(&state, 100, 2);
        assert_eq!(waits, vec![10, 10]);
    }

    #[test]
    fn a_zero_refresh_rate_does_not_divide_by_zero() {
        // No implementation should return zero, but the loop divides by it, and
        // a panic here would take down a task that exists to report problems.
        struct Broken;
        impl IndicatorPort for Broken {
            async fn show(&mut self, _status: DeviceStatus) {}
            async fn off(&mut self) {}
            fn refresh_hz(&self) -> u32 {
                0
            }
        }

        let state = TestState::default();
        let delay = RecordingDelay::default();
        let mut loop_ = Indicator::new(Broken, &state, delay.clone());
        pollster::block_on(loop_.step());
        assert_eq!(delay.waits_ms(), vec![1_000]);
    }

    #[test]
    fn a_board_with_no_indicator_runs_the_same_loop() {
        // The whole point of `NoIndicator`: one code path, no `#[cfg]`, and the
        // absent case still advances through the same states.
        let state = TestState::default();
        let delay = RecordingDelay::default();
        let mut loop_ = Indicator::new(NoIndicator, &state, delay.clone());

        let first = pollster::block_on(loop_.step());
        assert_eq!(first, Step::Showed(DeviceStatus::Advertising));

        state.with_mut(|state| state.request_sleep(SleepReason::ShutdownCommand));
        assert_eq!(pollster::block_on(loop_.step()), Step::Blanked);
        assert_eq!(pollster::block_on(loop_.step()), Step::StayedBlank);
    }

    #[test]
    fn a_low_battery_interrupts_whatever_is_being_displayed() {
        let state = TestState::default();
        state.with_mut(|state| {
            state.on_ble_connected(0);
            state.start_measurement(0);
            state.battery_voltage = 3_100;
        });
        let (outcomes, _, _) = drive(&state, 30, 1);
        assert_eq!(outcomes[0], Step::Showed(DeviceStatus::LowBattery));
    }

    #[test]
    fn the_frames_a_measuring_device_shows_actually_track_the_load() {
        // End to end through the colour model, because the loop reporting the
        // right *status* while the display shows an unchanging colour would
        // still be a useless instrument.
        let state = TestState::default();
        state.with_mut(|state| state.start_measurement(0));

        let mut colours = Vec::new();
        for load in [0.0f32, 25.0, 50.0, 100.0] {
            state.with_mut(|state| state.latest_load_kg = load);
            let (outcomes, _, _) = drive(&state, 30, 1);
            let Step::Showed(status) = outcomes[0] else {
                panic!("expected a frame, got {:?}", outcomes[0]);
            };
            colours.push(status.color(0));
        }
        assert_eq!(colours.first().unwrap().r, 0, "unloaded should have no red");
        assert_eq!(
            colours.last().unwrap().g,
            0,
            "full scale should have no green"
        );
        assert_ne!(colours[1], colours[2], "mid-range loads must differ");
        assert!(colours.iter().all(|colour| *colour != Rgb::OFF));
    }
}
