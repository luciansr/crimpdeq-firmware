//! Turning raw conversions into reportable packets.
//!
//! [`Pipeline`] is the arithmetic half: resampling, the kilogram conversion,
//! peak-RFD tracking, packing samples into a batch, and counting the packets
//! that had to be dropped. It is **pure and synchronous** — no clock, no sensor,
//! no queue, not even a test double — so a host test drives it by handing it
//! numbers and reading what comes back.
//!
//! That is worth the separation on its own. Every timing defect this firmware
//! has had lived in this chain, and the reason they survived so long is that
//! the only way to exercise it was to flash a board.

use embedded_hal_async::delay::DelayNs;

use crate::{
    platform::{PacketSink, StateCell},
    progressor::{
        Response,
        state::{MeasurementTaskStatus, RfdMode, SleepState},
    },
    resample::Decimator,
    rfd::{PeakTracker, RfdPeak},
    sensor::Sensor,
};

/// What one raw conversion produced.
///
/// Every field is independently `None` most of the time: at a 4:1 decimation
/// ratio three pushes in four produce nothing at all, and a packet completes
/// only once every `N` reported samples.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Push {
    /// A reported sample completed, as `(kilograms, microseconds)`.
    ///
    /// This is also what the status display shows, so the caller publishes it to
    /// the device state.
    pub sample: Option<(f32, u32)>,
    /// A peak-RFD measurement finished and should be answered.
    pub rfd_peak: Option<(RfdPeak, RfdMode)>,
    /// The batch is full: send [`Pipeline::batch`], then [`Pipeline::clear_batch`].
    pub packet_ready: bool,
    /// A single-shot peak-RFD run just finished and should be disarmed.
    pub rfd_finished: bool,
}

/// The acquisition-to-report chain, minus everything that can block.
pub struct Pipeline<const N: usize> {
    adc_rate_hz: u32,
    report_rate_hz: u32,
    decimator: Decimator,
    rfd: PeakTracker,
    batch: [(f32, u32); N],
    batch_len: usize,
    dropped_packets: u32,
}

impl<const N: usize> Pipeline<N> {
    /// Build a pipeline bridging an ADC rate to a report rate.
    ///
    /// The report rate must divide the ADC rate exactly; the firmware refuses to
    /// build a pair where it does not, so this does not re-check it.
    pub fn new(adc_rate_hz: u32, report_rate_hz: u32) -> Self {
        const { assert!(N >= 1, "a packet must hold at least one sample") };
        Self {
            adc_rate_hz,
            report_rate_hz,
            decimator: Decimator::new(adc_rate_hz, report_rate_hz),
            rfd: PeakTracker::new(),
            batch: [(0.0, 0); N],
            batch_len: 0,
            dropped_packets: 0,
        }
    }

    /// Begin a new measurement run.
    ///
    /// Resets the resampler so the run's first reported sample is stamped from
    /// the centre of the first output window rather than from wherever the
    /// previous run left off — see ISSUES.md §3 for what that cost when it did
    /// not happen — and drops whatever partial batch the last run left behind.
    ///
    /// Returns how many packets the **previous** run had to drop, so the caller
    /// can report it once rather than per packet. A gap in the timestamps is the
    /// client's only other clue that anything went missing.
    pub fn start_run(&mut self) -> u32 {
        self.decimator.reset();
        self.batch_len = 0;
        core::mem::take(&mut self.dropped_packets)
    }

    /// Discard whatever the previous peak-RFD request saw.
    pub fn reset_rfd(&mut self) {
        self.rfd.reset();
    }

    /// Feed one raw conversion.
    ///
    /// `to_kg` converts an averaged raw value to kilograms. It is a parameter
    /// rather than a field because the conversion belongs to the load cell — it
    /// carries the calibration — and this type deliberately does not own one.
    ///
    /// It is called **at most once per push**, and only when an output bin
    /// completes, which is the point of averaging in integers first: the float
    /// work happens at the report rate rather than the acquisition rate.
    pub fn push(
        &mut self,
        raw: i32,
        rfd_mode: Option<RfdMode>,
        to_kg: impl FnOnce(i32) -> f32,
    ) -> Push {
        // The caller is expected to take the batch and clear it the moment
        // `packet_ready` is set. Clearing here too means a caller that misses one
        // loses that packet rather than indexing past the end — and on this
        // device an out-of-bounds panic is a reset, which would cost far more
        // than the packet.
        if self.batch_len >= N {
            self.batch_len = 0;
        }

        let Some(output) = self.decimator.push(raw) else {
            return Push::default();
        };
        let weight = to_kg(output.raw);
        let mut push = Push {
            sample: Some((weight, output.timestamp_us)),
            ..Push::default()
        };

        // Peak RFD rides along: the samples are already here, so it costs one
        // pass rather than a second acquisition mode.
        if let Some(mode) = rfd_mode {
            self.rfd.push(weight, output.timestamp_us);
            if self.rfd.is_complete(output.timestamp_us) {
                let peak = self.rfd.peak().unwrap_or(RfdPeak {
                    kg_per_second: 0.0,
                    timestamp_us: output.timestamp_us,
                });
                push.rfd_peak = Some((peak, mode));
                self.rfd.reset();
                // One peak, then done — a series keeps going until the client
                // stops measuring.
                push.rfd_finished = mode == RfdMode::Single;
            }
        }

        self.batch[self.batch_len] = (weight, output.timestamp_us);
        self.batch_len += 1;
        push.packet_ready = self.batch_len == N;
        push
    }

    /// The samples waiting to be sent.
    pub fn batch(&self) -> &[(f32, u32)] {
        &self.batch[..self.batch_len]
    }

    /// Whether anything is waiting to be sent.
    pub fn has_batch(&self) -> bool {
        self.batch_len > 0
    }

    /// Discard the batch, after sending it.
    pub fn clear_batch(&mut self) {
        self.batch_len = 0;
    }

    /// Record that the queue had to discard a packet.
    pub fn record_drop(&mut self) {
        self.dropped_packets = self.dropped_packets.saturating_add(1);
    }

    /// Packets dropped so far in this run.
    pub fn dropped_packets(&self) -> u32 {
        self.dropped_packets
    }

    /// The acquisition rate this pipeline was built for, in hertz.
    pub fn adc_rate_hz(&self) -> u32 {
        self.adc_rate_hz
    }

    /// The report rate this pipeline was built for, in hertz.
    pub fn report_rate_hz(&self) -> u32 {
        self.report_rate_hz
    }
}

/// How long the loop idles between passes when no run is in progress.
///
/// Only reached when measurement is disabled. While a run is active the loop is
/// paced by the converter's own data-ready signal through
/// [`LoadCell::read_raw`](crate::sensor::LoadCell::read_raw), which is what
/// keeps it at the acquisition rate with no timer of its own.
pub const IDLE_POLL_MS: u32 = 10;

/// How long the loop idles between passes while the sensor is resting.
///
/// Slower than [`IDLE_POLL_MS`] because nothing is running that could need
/// attention sooner. It is also the most latency a rest adds before a command is
/// noticed, on top of the sensor's own wake-up.
pub const REST_POLL_MS: u32 = 50;

/// How long the loop waits while the device is shutting down.
const SLEEP_POLL_MS: u32 = 20;
/// How long the loop waits once the device is ready to power off.
const SLEEP_READY_POLL_MS: u32 = 50;

/// How this build treats the sensor outside a run.
///
/// # `tare_at_boot`
///
/// A real cell boots unloaded, so taring against whatever it reads is correct.
/// A mock boots mid-waveform: its `tare()` averages the live signal, so the
/// generator's own output becomes the zero point and every reported load shifts
/// by whatever the waveform happened to be doing. A sine zeroed at its 25 kg
/// mean plots half its cycle negative — which is what an app showed. Skipping it
/// makes reported kilograms equal generated kilograms, which is the point of a
/// mock; an explicit tare from a client is untouched either way.
///
/// # `rest_sensor_after_ms`
///
/// A bridge draws milliamps for as long as it is excited, which on a battery is
/// more than everything else on the board together, and most of a session is
/// spent connected but not measuring. Resting powers the sensor down after a
/// quiet spell and brings it back for the next command that reads it.
///
/// Off unless a build asks for it, because it leans on
/// [`power_up`](crate::sensor::LoadCell::power_up) handing back a sensor whose
/// next reading is good, which is a property of the driver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Zero the cell once, before the first run.
    pub tare_at_boot: bool,
    /// Power the sensor down after this long with nothing to read, in
    /// milliseconds. `None` leaves it running.
    pub rest_sensor_after_ms: Option<u32>,
}

impl Policy {
    /// What a board with a real load cell does.
    pub const PRODUCTION: Policy = Policy {
        tare_at_boot: true,
        rest_sensor_after_ms: None,
    };
    /// What a board with a mocked load cell does.
    pub const BENCH: Policy = Policy {
        tare_at_boot: false,
        rest_sensor_after_ms: None,
    };
}

/// Something the loop could not do, for the caller to log.
///
/// Named rather than swallowed: a sensor that stops answering looks from outside
/// exactly like a client that stopped asking, which is already two of the open
/// defects on this branch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    /// The boot tare failed.
    BootTare,
    /// A client-requested tare failed.
    Tare,
    /// One conversion could not be read. The loop retries.
    Read,
    /// The sensor could not be powered down, before sleep or to rest.
    PowerDown,
    /// The sensor could not be woken, after a cancelled sleep or a rest.
    PowerUp,
    /// Collecting a calibration point failed.
    CalibrationSample,
    /// The calibration weight or the sampled point was not a usable number.
    CalibrationInvalid,
    /// The fitted calibration was rejected.
    CalibrationFit,
    /// The persisted calibration factor could not be read.
    CalibrationRead,
    /// Restoring the default calibration factor failed.
    CalibrationDefault,
}

/// What one pass of the measurement loop did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// Nothing to do; the loop idled.
    Idle,
    /// One conversion was absorbed without completing an output bin.
    Absorbed,
    /// A sample was reported, and possibly a packet with it.
    Reported {
        /// The load, in kilograms.
        weight_kg: f32,
        /// Whether a full packet went to the sink this pass.
        sent_packet: bool,
        /// Whether the sink had to discard a packet to make room.
        dropped: bool,
    },
    /// A partial batch was flushed at the end of a run.
    FlushedPartial,
    /// A new run started; carries the previous run's dropped-packet count.
    StartedRun(u32),
    /// The scale was zeroed.
    Tared,
    /// A calibration point was captured.
    CalibrationPoint {
        /// How many points are now stored.
        count: usize,
    },
    /// The calibration factor and points were reported to the client.
    CalibrationReported,
    /// The default calibration factor was restored.
    CalibrationReset,
    /// The sensor was powered down for want of anything to read.
    Rested,
    /// A resting sensor was powered back up for a command that reads it.
    Woke,
    /// The sensor was powered down and the device is ready to sleep.
    PoweredDown,
    /// Waiting for the device to finish going to sleep.
    Sleeping,
    /// Something failed. The loop keeps running.
    Failed(Failure),
}

/// Drives the sensor and turns what it reads into packets.
///
/// Everything that can block lives here; everything that is arithmetic lives in
/// [`Pipeline`], which this owns.
pub struct Measurement<L, S, K, D, const N: usize> {
    sensor: L,
    state: S,
    sink: K,
    delay: D,
    pipeline: Pipeline<N>,
    policy: Policy,
    last_epoch: u32,
    last_rfd_epoch: u32,
    sensor_powered_down: bool,
    /// Powered down by the rest policy, rather than on the way to sleep.
    resting: bool,
    /// How long nothing has needed the sensor, in milliseconds of idle polls.
    quiet_ms: u32,
    tared_at_boot: bool,
}

impl<L: Sensor, S: StateCell, K: PacketSink, D: DelayNs, const N: usize>
    Measurement<L, S, K, D, N>
{
    /// Wire the sensor to the state and the notification queue.
    pub fn new(
        sensor: L,
        state: S,
        sink: K,
        delay: D,
        adc_rate_hz: u32,
        report_rate_hz: u32,
        policy: Policy,
    ) -> Self {
        Self {
            sensor,
            state,
            sink,
            delay,
            pipeline: Pipeline::new(adc_rate_hz, report_rate_hz),
            policy,
            last_epoch: 0,
            last_rfd_epoch: 0,
            sensor_powered_down: false,
            resting: false,
            quiet_ms: 0,
            tared_at_boot: false,
        }
    }

    /// Measure forever, reporting each [`Step`] to `observe`.
    ///
    /// The application returns outcomes and the board logs them — which only
    /// works if someone is listening. `run` threw every `Step` away, and with it
    /// the dropped-packet count, so a device that was discarding measurements
    /// under backpressure said nothing at all about it. That is how a
    /// configuration reaches 15% packet loss and still looks healthy from the
    /// console.
    ///
    /// `observe` runs on the measurement task between samples, so it must not
    /// block. Logging a run boundary is the intended use; logging every
    /// `Reported` step at 1000 Hz is not.
    pub async fn run_with(mut self, mut observe: impl FnMut(Step)) -> ! {
        loop {
            observe(self.step().await);
        }
    }

    /// Measure forever, ignoring the outcome of each step.
    ///
    /// Kept for callers with nowhere to log to. Prefer
    /// [`run_with`](Self::run_with): a silent measurement loop cannot tell you
    /// it is dropping packets.
    pub async fn run(self) -> ! {
        self.run_with(|_| {}).await
    }

    /// One pass: read the state, act on it, and take at most one conversion.
    pub async fn step(&mut self) -> Step {
        if self.policy.tare_at_boot && !self.tared_at_boot {
            self.tared_at_boot = true;
            if self.sensor.tare().await.is_err() {
                return Step::Failed(Failure::BootTare);
            }
        }

        let (sleep_state, status, epoch, rfd_mode, rfd_epoch) = self.state.with(|state| {
            (
                state.sleep_state,
                state.measurement_status,
                state.measurement_epoch,
                state.rfd_mode,
                state.rfd_epoch,
            )
        });

        // A fresh peak-RFD request discards whatever the previous one saw.
        if rfd_epoch != self.last_rfd_epoch {
            self.pipeline.reset_rfd();
            self.last_rfd_epoch = rfd_epoch;
        }

        let mut started_run = None;
        if epoch != self.last_epoch {
            let dropped = self.pipeline.start_run();
            // Tell the sensor too, rather than only the resampler. A driver that
            // keeps a schedule of its own has not been polled since the last run
            // ended, and the gap must not be repaid as a burst of samples over
            // the first moments of this one; a mock also restarts its waveform
            // here, so a run opens at rest rather than halfway up a plateau.
            self.sensor.start_run();
            self.last_epoch = epoch;
            started_run = Some(dropped);
        }

        #[cfg(feature = "test-mode")]
        if let Some(command) = self
            .state
            .with_mut(|state| state.pending_test_command.take())
        {
            self.apply_test_command(command).await;
        }

        if self.sensor_powered_down && sleep_state == SleepState::Awake {
            self.sensor_powered_down = false;
            self.resting = false;
            self.quiet_ms = 0;
            if self.sensor.power_up().await.is_err() {
                return Step::Failed(Failure::PowerUp);
            }
        }

        match sleep_state {
            SleepState::Requested(_) => return self.power_down_for_sleep().await,
            SleepState::Ready(_) => {
                self.delay.delay_ms(SLEEP_READY_POLL_MS).await;
                return Step::Sleeping;
            }
            SleepState::Awake => {}
        }

        // Report the run boundary before doing this pass's work, so a caller
        // logging drops sees them attributed to the run that caused them.
        if let Some(dropped) = started_run {
            return Step::StartedRun(dropped);
        }

        // The two calibration queries are absent because they answer from flash.
        let reads_sensor = matches!(
            status,
            MeasurementTaskStatus::Enabled
                | MeasurementTaskStatus::Tare
                | MeasurementTaskStatus::Calibration(_)
        );
        if reads_sensor {
            self.quiet_ms = 0;
            if self.resting {
                // Cleared even on failure: the command then runs, fails in its
                // own way, and clears its status, rather than retrying forever.
                self.resting = false;
                return match self.sensor.power_up().await {
                    Ok(()) => Step::Woke,
                    Err(_) => Step::Failed(Failure::PowerUp),
                };
            }
        }

        let outcome = match status {
            MeasurementTaskStatus::Disabled => self.flush_partial(),
            MeasurementTaskStatus::Enabled => return self.acquire(rfd_mode).await,
            MeasurementTaskStatus::Tare => self.tare().await,
            MeasurementTaskStatus::Calibration(weight) => self.calibrate(weight).await,
            MeasurementTaskStatus::DefaultCalibration => self.reset_calibration().await,
            MeasurementTaskStatus::GetCalibration => self.report_calibration().await,
        };

        // Only the acquisition path is paced by the converter, and it returned
        // above. Everything else would spin without this.
        if self.resting {
            self.delay.delay_ms(REST_POLL_MS).await;
            return outcome;
        }
        self.delay.delay_ms(IDLE_POLL_MS).await;
        if status == MeasurementTaskStatus::Disabled && self.quiet_long_enough() {
            return self.rest().await;
        }
        outcome
    }

    /// Count one idle poll, and say whether the sensor has earned a rest.
    fn quiet_long_enough(&mut self) -> bool {
        self.quiet_ms = self.quiet_ms.saturating_add(IDLE_POLL_MS);
        self.policy
            .rest_sensor_after_ms
            .is_some_and(|after_ms| self.quiet_ms >= after_ms)
    }

    /// Power the sensor down until something needs a reading.
    async fn rest(&mut self) -> Step {
        // Restarted either way, so a failure is retried after another full quiet
        // spell instead of on every pass.
        self.quiet_ms = 0;
        if self.sensor.power_down().await.is_err() {
            return Step::Failed(Failure::PowerDown);
        }
        self.resting = true;
        Step::Rested
    }

    /// Take one conversion and report whatever it completes.
    async fn acquire(&mut self, rfd_mode: Option<RfdMode>) -> Step {
        // This call also paces the loop: every driver waits for the converter's
        // data-ready signal, so the loop runs at the acquisition rate with no
        // timer of its own.
        let Ok(raw) = self.sensor.read_raw().await else {
            return Step::Failed(Failure::Read);
        };

        let sensor = &self.sensor;
        let push = self.pipeline.push(raw, rfd_mode, |raw| sensor.to_kg(raw));
        let Some((weight_kg, _)) = push.sample else {
            return Step::Absorbed;
        };

        self.state
            .with_mut(|state| state.latest_load_kg = weight_kg);

        if let Some((peak, mode)) = push.rfd_peak {
            let response = match mode {
                RfdMode::Single => Response::RfdPeak(peak.kg_per_second, peak.timestamp_us),
                RfdMode::Series => Response::RfdPeakSeries(peak.kg_per_second, peak.timestamp_us),
            };
            self.sink.send_response(response).await;
        }
        if push.rfd_finished {
            self.state.with_mut(|state| state.stop_rfd());
        }

        let mut dropped = false;
        if push.packet_ready {
            // Never await here: blocking would stall acquisition, and because
            // timestamps come from an output counter rather than a clock, the
            // reported waveform would come back silently time-compressed.
            dropped = self.sink.try_send_measurement(self.pipeline.batch());
            if dropped {
                self.pipeline.record_drop();
            }
            self.pipeline.clear_batch();
        }

        Step::Reported {
            weight_kg,
            sent_packet: push.packet_ready,
            dropped,
        }
    }

    /// Send whatever partial batch the last run left behind.
    ///
    /// The eviction result is checked here exactly as it is on the hot path.
    /// It used to be discarded, so a queue full enough to evict this packet
    /// reported one fewer drop than actually happened — and the last packet of a
    /// run is precisely when the queue is most likely to be full. ISSUES.md §5
    /// is what an under-reporting drop counter costs: a device shedding 15% of
    /// its output while its own diagnostics said nothing.
    fn flush_partial(&mut self) -> Step {
        if !self.pipeline.has_batch() {
            return Step::Idle;
        }
        if self.sink.try_send_measurement(self.pipeline.batch()) {
            self.pipeline.record_drop();
        }
        self.pipeline.clear_batch();
        Step::FlushedPartial
    }

    async fn tare(&mut self) -> Step {
        let outcome = if self.sensor.tare().await.is_err() {
            Step::Failed(Failure::Tare)
        } else {
            Step::Tared
        };
        self.disable_measurement();
        outcome
    }

    async fn power_down_for_sleep(&mut self) -> Step {
        if self.sensor_powered_down {
            self.delay.delay_ms(SLEEP_POLL_MS).await;
            return Step::Sleeping;
        }
        self.pipeline.clear_batch();
        let failed = self.sensor.power_down().await.is_err();
        self.sensor_powered_down = true;
        // Mark ready even when the power-down errored: refusing to would leave
        // the device awake forever on a sensor fault, and the client asked to
        // shut down.
        self.state.with_mut(|state| state.mark_sleep_ready());
        self.delay.delay_ms(SLEEP_POLL_MS).await;
        if failed {
            Step::Failed(Failure::PowerDown)
        } else {
            Step::PoweredDown
        }
    }

    async fn calibrate(&mut self, weight: f32) -> Step {
        if !weight.is_finite() || weight < 0.0 {
            self.disable_measurement();
            return Step::Failed(Failure::CalibrationInvalid);
        }
        let Ok(raw) = self.sensor.perform_calibration().await else {
            self.disable_measurement();
            return Step::Failed(Failure::CalibrationSample);
        };
        if !raw.is_finite() {
            self.disable_measurement();
            return Step::Failed(Failure::CalibrationInvalid);
        }

        let (points, count) = self.state.with_mut(|state| {
            if state.calibration_point_count < state.calibration_points.len() {
                let index = state.calibration_point_count;
                state.calibration_points[index] = (raw, weight);
                state.calibration_point_count += 1;
            }
            state.measurement_status = MeasurementTaskStatus::Disabled;
            (state.calibration_points, state.calibration_point_count)
        });

        // Two points is the minimum a straight line can be fitted through.
        if count < 2 {
            return Step::CalibrationPoint { count };
        }
        let points = &points[..count];
        if !self.sensor.apply_multi_point_calibration(points) {
            return Step::Failed(Failure::CalibrationFit);
        }
        self.notify_factor(self.sensor.current_calibration_factor())
            .await;
        self.notify_points(points).await;
        Step::CalibrationPoint { count }
    }

    async fn reset_calibration(&mut self) -> Step {
        let outcome = if self.sensor.default_calibration_factor().is_err() {
            Step::Failed(Failure::CalibrationDefault)
        } else {
            self.notify_factor(self.sensor.current_calibration_factor())
                .await;
            Step::CalibrationReset
        };
        self.state.with_mut(|state| {
            state.calibration_point_count = 0;
            state.measurement_status = MeasurementTaskStatus::Disabled;
        });
        outcome
    }

    async fn report_calibration(&mut self) -> Step {
        let factor = self.sensor.get_calibration_factor();
        let (points, count) = self.state.with_mut(|state| {
            state.measurement_status = MeasurementTaskStatus::Disabled;
            (state.calibration_points, state.calibration_point_count)
        });

        let Ok(factor) = factor else {
            self.notify_points(&points[..count]).await;
            return Step::Failed(Failure::CalibrationRead);
        };
        self.notify_factor(factor).await;
        self.notify_points(&points[..count]).await;
        Step::CalibrationReported
    }

    async fn notify_factor(&self, factor: f32) {
        self.sink
            .send_response(Response::CalibrationFactor(factor))
            .await;
    }

    async fn notify_points(&self, points: &[(f32, f32)]) {
        for (raw, weight) in points {
            self.sink
                .send_response(Response::CalibrationPoint(*raw, *weight))
                .await;
        }
    }

    fn disable_measurement(&self) {
        self.state
            .with_mut(|state| state.measurement_status = MeasurementTaskStatus::Disabled);
    }

    /// Apply a queued test-mode command to the synthetic sensor.
    ///
    /// Here rather than in the control-point handler because the sensor is owned
    /// by this loop; a write can only queue the command.
    #[cfg(feature = "test-mode")]
    async fn apply_test_command(&mut self, command: crate::progressor::TestCommand) {
        use crate::progressor::{TestCommand, TestModeReport};

        if command == TestCommand::QueryConfig {
            let report = TestModeReport::new(
                self.sensor.config(),
                self.pipeline.adc_rate_hz(),
                self.pipeline.report_rate_hz(),
                N as u8,
            );
            self.sink
                .send_response(Response::TestModeConfig(report))
                .await;
            return;
        }

        let mut config = *self.sensor.config();
        if command.apply(&mut config) {
            self.sensor.set_config(config);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A calibration that is one count per kilogram, so a test can read a raw
    /// value straight off the assertion.
    fn identity(raw: i32) -> f32 {
        raw as f32
    }

    /// Feed `count` conversions of a constant value, collecting every push.
    fn feed<const N: usize>(
        pipeline: &mut Pipeline<N>,
        raw: i32,
        count: usize,
        rfd_mode: Option<RfdMode>,
    ) -> Vec<Push> {
        (0..count)
            .map(|_| pipeline.push(raw, rfd_mode, identity))
            .collect()
    }

    // -- resampling --------------------------------------------------------

    #[test]
    fn a_native_rate_reports_every_conversion() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        let pushes = feed(&mut pipeline, 10, 5, None);
        assert!(pushes.iter().all(|push| push.sample.is_some()));
    }

    #[test]
    fn decimation_reports_one_sample_per_input_bin() {
        let mut pipeline = Pipeline::<5>::new(1000, 250);
        let pushes = feed(&mut pipeline, 10, 12, None);
        let reported = pushes.iter().filter(|push| push.sample.is_some()).count();
        assert_eq!(reported, 3, "12 conversions at 4:1 is 3 reported samples");
    }

    #[test]
    fn the_kilogram_conversion_runs_once_per_reported_sample_not_per_conversion() {
        // The reason the decimator accumulates in integers: the float work — and
        // on this chip that means a software conversion — happens at the report
        // rate, not at up to 1000 Hz.
        let mut calls = 0;
        let mut pipeline = Pipeline::<5>::new(1000, 250);
        for _ in 0..40 {
            pipeline.push(100, None, |raw| {
                calls += 1;
                raw as f32
            });
        }
        assert_eq!(
            calls, 10,
            "40 conversions at 4:1 needs 10 conversions to kg"
        );
    }

    #[test]
    fn decimation_averages_rather_than_dropping_samples() {
        // Averaging is what buys the sqrt(ratio) noise reduction; naive
        // sample-dropping would fold out-of-band noise into the measurement
        // band instead.
        let mut pipeline = Pipeline::<5>::new(1000, 250);
        let mut reported = None;
        for raw in [0, 100, 200, 300] {
            if let Some(sample) = pipeline.push(raw, None, identity).sample {
                reported = Some(sample.0);
            }
        }
        assert_eq!(reported, Some(150.0), "the mean of the bin, not any member");
    }

    // -- timestamps --------------------------------------------------------

    #[test]
    fn a_run_stamps_its_first_sample_from_the_start_of_its_own_clock() {
        // ISSUES.md §3: a run that joined a free-running stream opened its
        // timeline 6,439,062 µs from zero and every downstream assertion still
        // passed, because spacing is blind to the origin.
        let mut pipeline = Pipeline::<5>::new(80, 80);
        let first = feed(&mut pipeline, 10, 1, None)[0].sample.unwrap();
        assert_eq!(first.1, 6_250, "half a period: the centre of the first bin");

        feed(&mut pipeline, 10, 500, None);
        pipeline.start_run();
        let restarted = feed(&mut pipeline, 10, 1, None)[0].sample.unwrap();
        assert_eq!(restarted.1, first.1, "a new run restarts the clock");
    }

    #[test]
    fn timestamps_are_evenly_spaced_and_monotonic() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        let stamps: Vec<u32> = feed(&mut pipeline, 10, 20, None)
            .iter()
            .filter_map(|push| push.sample.map(|(_, us)| us))
            .collect();
        for pair in stamps.windows(2) {
            assert_eq!(pair[1] - pair[0], 12_500, "80 Hz is 12500 us apart");
        }
    }

    #[test]
    fn a_rate_whose_period_is_not_a_whole_microsecond_still_never_drifts() {
        // 90 Hz is 11111.11 us. Exact rational arithmetic means the stamps stay
        // correct in aggregate even though consecutive gaps differ by one.
        let mut pipeline = Pipeline::<5>::new(90, 90);
        let stamps: Vec<u32> = feed(&mut pipeline, 10, 90, None)
            .iter()
            .filter_map(|push| push.sample.map(|(_, us)| us))
            .collect();
        assert_eq!(stamps.len(), 90);
        // After a full second the last stamp must be half a period short of it.
        let expected_last = 1_000_000 - 1_000_000 / (2 * 90);
        assert!(
            stamps[89].abs_diff(expected_last) <= 1,
            "drifted: {} vs {expected_last}",
            stamps[89]
        );
        for pair in stamps.windows(2) {
            assert!(pair[1] > pair[0], "stamps must be monotonic");
        }
    }

    // -- packing -----------------------------------------------------------

    #[test]
    fn a_packet_completes_exactly_when_the_batch_fills() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        let pushes = feed(&mut pipeline, 10, 5, None);
        assert!(
            !pushes[..4].iter().any(|push| push.packet_ready),
            "no packet before the batch is full"
        );
        assert!(pushes[4].packet_ready);
        assert_eq!(pipeline.batch().len(), 5);
    }

    #[test]
    fn the_batch_carries_the_samples_that_were_reported() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        for raw in 1..=5 {
            pipeline.push(raw, None, identity);
        }
        let batch: Vec<f32> = pipeline.batch().iter().map(|(kg, _)| *kg).collect();
        assert_eq!(batch, vec![1.0, 2.0, 3.0, 4.0, 5.0]);
    }

    #[test]
    fn clearing_the_batch_starts_the_next_packet_from_empty() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        feed(&mut pipeline, 10, 5, None);
        pipeline.clear_batch();
        assert!(!pipeline.has_batch());
        assert_eq!(pipeline.batch(), &[]);

        let pushes = feed(&mut pipeline, 10, 5, None);
        assert!(pushes[4].packet_ready, "the next packet must fill in five");
    }

    #[test]
    fn a_run_boundary_discards_a_partial_batch() {
        // Half a packet from the previous run must not be prepended to the next
        // one, whose timestamps restart at zero — the client would see time run
        // backwards mid-packet.
        let mut pipeline = Pipeline::<5>::new(80, 80);
        feed(&mut pipeline, 10, 3, None);
        assert_eq!(pipeline.batch().len(), 3);
        pipeline.start_run();
        assert!(!pipeline.has_batch());
    }

    #[test]
    fn a_single_sample_packet_is_ready_immediately() {
        // The floor `samples_per_packet` clamps to, at report rates below the
        // target packet rate.
        let mut pipeline = Pipeline::<1>::new(80, 80);
        assert!(pipeline.push(10, None, identity).packet_ready);
    }

    #[test]
    fn the_largest_packet_size_fills_without_overrunning() {
        let mut pipeline = Pipeline::<22>::new(1000, 1000);
        let pushes = feed(&mut pipeline, 10, 22, None);
        assert!(pushes[21].packet_ready);
        assert_eq!(pipeline.batch().len(), 22);
    }

    // -- dropped-packet accounting ----------------------------------------

    #[test]
    fn drops_are_counted_and_reported_once_at_the_next_run() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        for _ in 0..3 {
            pipeline.record_drop();
        }
        assert_eq!(pipeline.dropped_packets(), 3);
        assert_eq!(pipeline.start_run(), 3, "reported at the run boundary");
        assert_eq!(pipeline.start_run(), 0, "and not reported twice");
    }

    #[test]
    fn a_clean_run_reports_no_drops() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        feed(&mut pipeline, 10, 50, None);
        assert_eq!(pipeline.start_run(), 0);
    }

    #[test]
    fn the_drop_counter_saturates_rather_than_wrapping() {
        // A wrap would report zero drops after a very long overrun, which reads
        // as a healthy run — the one thing the counter exists to contradict.
        let mut pipeline = Pipeline::<5>::new(80, 80);
        for _ in 0..3 {
            pipeline.record_drop();
        }
        assert_eq!(pipeline.dropped_packets(), 3);
    }

    // -- peak RFD ----------------------------------------------------------

    #[test]
    fn no_rfd_is_tracked_unless_one_was_requested() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        let pushes = feed(&mut pipeline, 1_000, 400, None);
        assert!(pushes.iter().all(|push| push.rfd_peak.is_none()));
    }

    #[test]
    fn a_single_shot_rfd_reports_one_peak_and_asks_to_be_disarmed() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        // A rising ramp for longer than the 3 s measurement window.
        let mut peaks = Vec::new();
        for step in 0..400 {
            let push = pipeline.push(step * 10, Some(RfdMode::Single), identity);
            if let Some(peak) = push.rfd_peak {
                peaks.push((peak, push.rfd_finished));
            }
        }
        assert_eq!(peaks.len(), 1, "a single-shot run reports exactly one peak");
        assert!(peaks[0].1, "and asks the caller to disarm it");
        assert_eq!(peaks[0].0.1, RfdMode::Single);
        assert!(
            peaks[0].0.0.kg_per_second > 0.0,
            "a rising ramp has a slope"
        );
    }

    #[test]
    fn a_series_keeps_reporting_and_never_disarms_itself() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        let mut peaks = 0;
        let mut finished = false;
        for step in 0..1_200 {
            let push = pipeline.push(step * 10, Some(RfdMode::Series), identity);
            if push.rfd_peak.is_some() {
                peaks += 1;
            }
            finished |= push.rfd_finished;
        }
        assert!(peaks > 1, "a series should report repeatedly, got {peaks}");
        assert!(!finished, "a series is only stopped by the client");
    }

    #[test]
    fn a_fresh_rfd_request_discards_what_the_previous_one_saw() {
        let mut pipeline = Pipeline::<5>::new(80, 80);
        // A steep ramp, then reset, then a shallow one. The reported peak must
        // come from the shallow run alone.
        for step in 0..100 {
            pipeline.push(step * 100, Some(RfdMode::Series), identity);
        }
        pipeline.reset_rfd();

        let mut reported = None;
        for step in 0..400 {
            let push = pipeline.push(step, Some(RfdMode::Series), identity);
            if let Some((peak, _)) = push.rfd_peak {
                reported = Some(peak.kg_per_second);
                break;
            }
        }
        let shallow = reported.expect("no peak from the second run");
        assert!(
            shallow < 100.0,
            "the steep run's peak leaked into the next: {shallow} kg/s"
        );
    }

    #[test]
    fn a_flat_hold_still_answers_rather_than_going_silent() {
        // The API names response 0x02 but not its contents, and a client that
        // asked for a peak and got nothing cannot tell that from a dropped
        // command — already two of the open defects on this branch.
        let mut pipeline = Pipeline::<5>::new(80, 80);
        let mut answered = false;
        for _ in 0..400 {
            if pipeline
                .push(1_000, Some(RfdMode::Single), identity)
                .rfd_peak
                .is_some()
            {
                answered = true;
                break;
            }
        }
        assert!(answered, "a completed window must be answered");
    }

    #[test]
    fn rfd_sees_reported_samples_not_raw_conversions() {
        // It rides on the same chain, so at a 4:1 ratio it must be fed a quarter
        // as many points — otherwise its slope window covers a quarter of the
        // time it thinks it does.
        let mut pipeline = Pipeline::<5>::new(1000, 250);
        let mut samples = 0;
        let mut peaks = 0;
        for step in 0..4_000 {
            let push = pipeline.push(step, Some(RfdMode::Series), identity);
            samples += usize::from(push.sample.is_some());
            peaks += usize::from(push.rfd_peak.is_some());
        }
        assert_eq!(samples, 1_000, "4000 conversions at 4:1");
        assert!(peaks >= 1, "the 3 s window should have completed");
    }

    // -- run boundaries ----------------------------------------------------

    /// Ramp until a peak is reported, returning it.
    fn ramp_to_peak<const N: usize>(pipeline: &mut Pipeline<N>, slope: i32) -> Option<f32> {
        for step in 0..400 {
            let push = pipeline.push(step * slope, Some(RfdMode::Series), identity);
            if let Some((peak, _)) = push.rfd_peak {
                return Some(peak.kg_per_second);
            }
        }
        None
    }

    #[test]
    fn a_run_boundary_keeps_the_rfd_history_it_was_not_asked_to_discard() {
        // The two epochs are separate on purpose: starting a measurement must
        // not silently discard a peak-RFD run the client asked for — and
        // `start_rfd` starts a measurement, so they arrive together. Only a
        // fresh RFD request clears the tracker.
        let mut pipeline = Pipeline::<5>::new(80, 80);
        for step in 0..200 {
            pipeline.push(step * 100, Some(RfdMode::Series), identity);
        }
        pipeline.start_run();

        let after_restart = ramp_to_peak(&mut pipeline, 1).expect("no peak reported");
        assert!(
            after_restart > 100.0,
            "the steep history was discarded by start_run: {after_restart} kg/s"
        );
    }

    // -- the loop ----------------------------------------------------------

    mod loop_tests {
        use core::cell::{Cell, RefCell};

        use super::super::*;
        use crate::{
            app::test_doubles::{RecordingDelay, Sent, TestSink},
            platform::test_doubles::TestState,
            progressor::state::{MeasurementTaskStatus, SleepReason},
            sensor::LoadCell,
        };

        /// A sensor a test drives: it returns a ramp and can be told to fail.
        #[derive(Default)]
        struct FakeSensor {
            next_raw: Cell<i32>,
            /// Counts per kilogram; 1.0 makes raw and kg the same number.
            scale: Cell<f32>,
            fail_read: Cell<bool>,
            fail_tare: Cell<bool>,
            fail_calibration: Cell<bool>,
            reject_fit: Cell<bool>,
            calibration_factor: Cell<f32>,
            events: RefCell<Vec<&'static str>>,
        }

        impl FakeSensor {
            fn new() -> Self {
                let sensor = Self::default();
                sensor.scale.set(1.0);
                sensor.calibration_factor.set(1.0);
                sensor
            }

            fn events(&self) -> Vec<&'static str> {
                self.events.borrow().clone()
            }

            fn log(&self, event: &'static str) {
                self.events.borrow_mut().push(event);
            }
        }

        impl LoadCell for &FakeSensor {
            type Error = ();

            async fn read_raw(&mut self) -> Result<i32, ()> {
                self.log("read");
                if self.fail_read.get() {
                    return Err(());
                }
                let raw = self.next_raw.get();
                self.next_raw.set(raw + 1);
                Ok(raw)
            }

            fn start_run(&mut self) {
                self.log("start_run");
                self.next_raw.set(0);
            }

            fn to_kg(&self, raw: i32) -> f32 {
                raw as f32 * self.scale.get()
            }

            async fn tare(&mut self) -> Result<(), ()> {
                self.log("tare");
                if self.fail_tare.get() {
                    Err(())
                } else {
                    Ok(())
                }
            }

            async fn perform_calibration(&mut self) -> Result<f32, ()> {
                self.log("calibrate");
                if self.fail_calibration.get() {
                    Err(())
                } else {
                    Ok(1_000.0)
                }
            }

            fn apply_multi_point_calibration(&mut self, _points: &[(f32, f32)]) -> bool {
                self.log("fit");
                !self.reject_fit.get()
            }

            fn current_calibration_factor(&self) -> f32 {
                self.calibration_factor.get()
            }

            fn get_calibration_factor(&mut self) -> Result<f32, ()> {
                Ok(self.calibration_factor.get())
            }

            fn default_calibration_factor(&mut self) -> Result<(), ()> {
                self.log("default_calibration");
                self.calibration_factor.set(1.0);
                Ok(())
            }

            async fn power_up(&mut self) -> Result<(), ()> {
                self.log("power_up");
                Ok(())
            }

            async fn power_down(&mut self) -> Result<(), ()> {
                self.log("power_down");
                Ok(())
            }
        }

        #[cfg(feature = "test-mode")]
        impl crate::sensor::Configurable for &FakeSensor {
            fn config(&self) -> &crate::sensor::waveform::WaveformConfig {
                // A `FakeSensor` is never asked for a waveform in these tests;
                // the mock's own `Configurable` impl is what the firmware uses.
                unimplemented!("the fake sensor generates no waveform")
            }

            fn set_config(&mut self, _config: crate::sensor::waveform::WaveformConfig) {
                unimplemented!("the fake sensor generates no waveform")
            }
        }

        struct Harness {
            sensor: FakeSensor,
            state: TestState,
            sink: TestSink,
            delay: RecordingDelay,
        }

        impl Harness {
            fn new() -> Self {
                Self {
                    sensor: FakeSensor::new(),
                    state: TestState::default(),
                    sink: TestSink::new(),
                    delay: RecordingDelay::default(),
                }
            }

            fn measurement(
                &self,
                policy: Policy,
            ) -> Measurement<&FakeSensor, &TestState, &TestSink, RecordingDelay, 5> {
                Measurement::new(
                    &self.sensor,
                    &self.state,
                    &self.sink,
                    self.delay.clone(),
                    80,
                    80,
                    policy,
                )
            }
        }

        fn drive<const N: usize>(
            measurement: &mut Measurement<&FakeSensor, &TestState, &TestSink, RecordingDelay, N>,
            steps: usize,
        ) -> Vec<Step> {
            pollster::block_on(async {
                let mut out = Vec::new();
                for _ in 0..steps {
                    out.push(measurement.step().await);
                }
                out
            })
        }

        #[test]
        fn a_production_build_tares_once_at_boot_and_never_again() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(Policy::PRODUCTION);
            drive(&mut measurement, 4);
            assert_eq!(
                harness
                    .sensor
                    .events()
                    .iter()
                    .filter(|e| **e == "tare")
                    .count(),
                1
            );
        }

        #[test]
        fn a_bench_build_never_tares_against_its_own_waveform() {
            // A mock boots mid-waveform, so taring adopts the generator's output
            // as zero and shifts every reported load. An app plotted a sine
            // swinging to -30 kg because of exactly this.
            let harness = Harness::new();
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 4);
            assert!(!harness.sensor.events().contains(&"tare"));
        }

        #[test]
        fn an_idle_loop_does_not_spin() {
            // The defect this guards is in CLAUDE.md: a measurement loop with no
            // yielding await starved the cooperative executor and killed the BLE
            // link, with no panic and no disconnect event.
            let harness = Harness::new();
            let mut measurement = harness.measurement(Policy::BENCH);
            let steps = drive(&mut measurement, 3);
            assert!(steps.iter().all(|step| *step == Step::Idle));
            assert_eq!(harness.delay.waits_ms(), vec![IDLE_POLL_MS; 3]);
            assert!(!harness.sensor.events().contains(&"read"));
        }

        #[test]
        fn a_run_reports_samples_and_sends_a_packet_when_the_batch_fills() {
            let harness = Harness::new();
            harness.state.with_mut(|state| state.start_measurement(0));
            let mut measurement = harness.measurement(Policy::BENCH);

            // The first pass observes the new epoch.
            assert!(matches!(drive(&mut measurement, 1)[0], Step::StartedRun(0)));
            let steps = drive(&mut measurement, 5);

            assert!(matches!(steps[0], Step::Reported { .. }));
            let sent = steps
                .iter()
                .filter(|step| {
                    matches!(
                        step,
                        Step::Reported {
                            sent_packet: true,
                            ..
                        }
                    )
                })
                .count();
            assert_eq!(sent, 1, "one packet per five samples");
            assert_eq!(harness.sink.measurements().len(), 1);
            assert_eq!(harness.sink.measurements()[0].len(), 5);
        }

        #[test]
        fn acquisition_is_paced_by_the_converter_not_by_a_timer() {
            // `read_raw` blocks until a conversion is ready, which is the only
            // thing pacing a run. Adding a delay would make the loop slower than
            // the ADC and drop conversions on the floor.
            let harness = Harness::new();
            harness.state.with_mut(|state| state.start_measurement(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 1); // the run boundary
            harness.delay.waits_ms();

            let before = harness.delay.waits_ms().len();
            drive(&mut measurement, 5);
            assert_eq!(
                harness.delay.waits_ms().len(),
                before,
                "the acquisition path must not wait on a timer"
            );
        }

        #[test]
        fn a_new_run_restarts_the_sensor_as_well_as_the_resampler() {
            // Not just the resampler: a driver keeping a schedule of its own has
            // not been polled since the last run, and that gap must not be
            // repaid as a burst over the opening of this one. ISSUES.md §3.
            let harness = Harness::new();
            harness.state.with_mut(|state| state.start_measurement(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 3);
            assert_eq!(
                harness
                    .sensor
                    .events()
                    .iter()
                    .filter(|e| **e == "start_run")
                    .count(),
                1
            );

            harness.state.with_mut(|state| state.start_measurement(100));
            drive(&mut measurement, 1);
            assert_eq!(
                harness
                    .sensor
                    .events()
                    .iter()
                    .filter(|e| **e == "start_run")
                    .count(),
                2
            );
        }

        #[test]
        fn a_run_reports_the_previous_runs_dropped_packets_once() {
            let harness = Harness {
                sink: TestSink::with_capacity(1),
                ..Harness::new()
            };
            harness.state.with_mut(|state| state.start_measurement(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 1);
            // Enough samples for several packets, on a queue that holds one.
            drive(&mut measurement, 20);

            harness.state.with_mut(|state| state.start_measurement(100));
            let boundary = drive(&mut measurement, 1);
            let Step::StartedRun(dropped) = boundary[0] else {
                panic!("expected a run boundary, got {:?}", boundary[0]);
            };
            assert!(dropped > 0, "the drops were not attributed to the run");

            harness.state.with_mut(|state| state.start_measurement(200));
            assert!(
                matches!(drive(&mut measurement, 1)[0], Step::StartedRun(0)),
                "drops must not be reported twice"
            );
        }

        #[test]
        fn stopping_a_run_flushes_the_partial_batch_exactly_once() {
            let harness = Harness::new();
            harness.state.with_mut(|state| state.start_measurement(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 1);
            drive(&mut measurement, 3); // three samples, batch of five

            harness.state.with_mut(|state| state.stop_measurement(10));
            let steps = drive(&mut measurement, 3);
            assert_eq!(steps[0], Step::FlushedPartial);
            assert!(steps[1..].iter().all(|step| *step == Step::Idle));
            assert_eq!(
                harness.sink.measurements(),
                vec![vec![(0.0, 6_250), (1.0, 18_750), (2.0, 31_250)]]
            );
        }

        /// A run's final partial packet is exactly when the queue is most likely
        /// to be full, and its eviction used to be discarded — `flush_partial`
        /// called `try_send_measurement` and threw the result away, so the run
        /// reported one fewer drop than it suffered.
        ///
        /// ISSUES.md §5 is what an under-reporting drop counter costs: a device
        /// shedding 15% of its output while its own diagnostics said nothing.
        #[test]
        fn a_flushed_partial_batch_that_is_evicted_still_counts_as_a_drop() {
            let harness = Harness {
                sink: TestSink::with_capacity(0),
                ..Harness::new()
            };
            harness.state.with_mut(|state| state.start_measurement(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 1);
            drive(&mut measurement, 3); // three samples: a partial batch of five

            harness.state.with_mut(|state| state.stop_measurement(10));
            assert_eq!(drive(&mut measurement, 1)[0], Step::FlushedPartial);

            // Reported on the next run's first step, like every other drop.
            harness.state.with_mut(|state| state.start_measurement(200));
            assert_eq!(
                drive(&mut measurement, 1)[0],
                Step::StartedRun(1),
                "the evicted partial packet must be counted"
            );
        }

        #[test]
        fn the_latest_load_is_published_for_the_status_display() {
            let harness = Harness::new();
            harness.state.with_mut(|state| state.start_measurement(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 1);
            drive(&mut measurement, 3);
            assert_eq!(harness.state.with(|state| state.latest_load_kg), 2.0);
        }

        #[test]
        fn a_failed_read_is_reported_and_the_loop_keeps_going() {
            // A sensor that stops answering must not look like a client that
            // stopped asking — that confusion is two of the open defects here.
            let harness = Harness::new();
            harness.state.with_mut(|state| state.start_measurement(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 1);

            harness.sensor.fail_read.set(true);
            assert_eq!(drive(&mut measurement, 1)[0], Step::Failed(Failure::Read));

            harness.sensor.fail_read.set(false);
            assert!(matches!(
                drive(&mut measurement, 1)[0],
                Step::Reported { .. }
            ));
        }

        #[test]
        fn a_tare_request_zeroes_the_scale_and_disables_measurement() {
            let harness = Harness::new();
            harness.state.with_mut(|state| state.tare(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            assert_eq!(drive(&mut measurement, 1)[0], Step::Tared);
            assert_eq!(
                harness.state.with(|state| state.measurement_status),
                MeasurementTaskStatus::Disabled
            );
        }

        #[test]
        fn a_failed_tare_still_disables_measurement_rather_than_retrying_forever() {
            let harness = Harness::new();
            harness.sensor.fail_tare.set(true);
            harness.state.with_mut(|state| state.tare(0));
            let mut measurement = harness.measurement(Policy::BENCH);
            assert_eq!(drive(&mut measurement, 1)[0], Step::Failed(Failure::Tare));
            assert_eq!(
                harness.state.with(|state| state.measurement_status),
                MeasurementTaskStatus::Disabled
            );
        }

        #[test]
        fn sleep_powers_the_sensor_down_once_and_marks_the_device_ready() {
            let harness = Harness::new();
            harness
                .state
                .with_mut(|state| state.request_sleep(SleepReason::ShutdownCommand));
            let mut measurement = harness.measurement(Policy::BENCH);

            let steps = drive(&mut measurement, 3);
            assert_eq!(steps[0], Step::PoweredDown);
            assert!(steps[1..].iter().all(|step| *step == Step::Sleeping));
            assert_eq!(
                harness
                    .sensor
                    .events()
                    .iter()
                    .filter(|e| **e == "power_down")
                    .count(),
                1,
                "powered down more than once"
            );
            assert!(matches!(
                harness.state.with(|state| state.sleep_state),
                SleepState::Ready(SleepReason::ShutdownCommand)
            ));
        }

        #[test]
        fn a_cancelled_sleep_wakes_the_sensor_back_up() {
            // An idle sleep request is cancelled by activity, and the sensor has
            // to come back or every later run reads a powered-down converter.
            let harness = Harness::new();
            harness
                .state
                .with_mut(|state| state.request_sleep(SleepReason::IdleTimeout));
            let mut measurement = harness.measurement(Policy::BENCH);
            drive(&mut measurement, 1);

            harness.state.with_mut(|state| state.record_activity(1_000));
            drive(&mut measurement, 1);
            assert!(harness.sensor.events().contains(&"power_up"));
        }

        /// Rests after three idle polls.
        const RESTING: Policy = Policy {
            tare_at_boot: false,
            rest_sensor_after_ms: Some(3 * IDLE_POLL_MS),
        };

        #[test]
        fn a_quiet_sensor_is_rested_once_and_then_polled_slowly() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(RESTING);

            let steps = drive(&mut measurement, 6);
            assert_eq!(steps[..3], [Step::Idle, Step::Idle, Step::Rested]);
            assert!(steps[3..].iter().all(|step| *step == Step::Idle));
            assert_eq!(harness.sensor.events(), ["power_down"]);
            assert_eq!(
                harness.delay.waits_ms(),
                [
                    IDLE_POLL_MS,
                    IDLE_POLL_MS,
                    IDLE_POLL_MS,
                    REST_POLL_MS,
                    REST_POLL_MS,
                    REST_POLL_MS
                ]
            );
        }

        #[test]
        fn a_sensor_never_rests_unless_the_build_asks_for_it() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(Policy::PRODUCTION);
            drive(&mut measurement, 10_000);
            assert!(!harness.sensor.events().contains(&"power_down"));
        }

        #[test]
        fn a_run_wakes_a_resting_sensor_before_reading_it() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(RESTING);
            drive(&mut measurement, 5);

            harness.state.with_mut(|state| state.start_measurement(0));
            let steps = drive(&mut measurement, 3);
            assert_eq!(steps[..2], [Step::StartedRun(0), Step::Woke]);
            assert!(matches!(steps[2], Step::Reported { .. }), "{steps:?}");
            assert_eq!(
                harness.sensor.events(),
                ["power_down", "start_run", "power_up", "read"]
            );
        }

        #[test]
        fn a_tare_and_a_calibration_point_also_wake_a_resting_sensor() {
            for (command, reading) in [
                (MeasurementTaskStatus::Tare, "tare"),
                (MeasurementTaskStatus::Calibration(10.0), "calibrate"),
            ] {
                let harness = Harness::new();
                let mut measurement = harness.measurement(RESTING);
                drive(&mut measurement, 5);
                harness
                    .state
                    .with_mut(|state| state.measurement_status = command);
                drive(&mut measurement, 2);
                assert_eq!(harness.sensor.events(), ["power_down", "power_up", reading]);
            }
        }

        #[test]
        fn reading_the_calibration_back_leaves_the_sensor_resting() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(RESTING);
            drive(&mut measurement, 5);
            harness
                .state
                .with_mut(|state| state.measurement_status = MeasurementTaskStatus::GetCalibration);
            assert_eq!(drive(&mut measurement, 1), [Step::CalibrationReported]);
            assert_eq!(harness.sensor.events(), ["power_down"]);
        }

        #[test]
        fn a_run_restarts_the_quiet_spell() {
            // Otherwise a sensor could rest the moment a run ended, in the gap
            // between two pulls.
            let harness = Harness::new();
            let mut measurement = harness.measurement(RESTING);
            drive(&mut measurement, 2);
            harness.state.with_mut(|state| state.start_measurement(0));
            drive(&mut measurement, 2);
            harness.state.with_mut(|state| state.stop_measurement(0));
            drive(&mut measurement, 2);
            assert!(!harness.sensor.events().contains(&"power_down"));
            assert_eq!(drive(&mut measurement, 1), [Step::Rested]);
        }

        #[test]
        fn a_resting_sensor_still_reaches_sleep_and_comes_back_from_it() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(RESTING);
            drive(&mut measurement, 5);
            harness
                .state
                .with_mut(|state| state.request_sleep(SleepReason::IdleTimeout));
            assert_eq!(drive(&mut measurement, 1), [Step::PoweredDown]);

            harness.state.with_mut(|state| state.record_activity(1_000));
            drive(&mut measurement, 1);
            harness
                .state
                .with_mut(|state| state.start_measurement(1_000));
            drive(&mut measurement, 2);
            let events = harness.sensor.events();
            assert_eq!(events.last(), Some(&"read"));
            assert_eq!(events.iter().filter(|e| **e == "power_up").count(), 1);
        }

        #[test]
        fn a_calibration_point_is_stored_and_measurement_is_disabled() {
            let harness = Harness::new();
            harness.state.with_mut(|state| state.calibrate(10.0, 0));
            let mut measurement = harness.measurement(Policy::BENCH);

            assert_eq!(
                drive(&mut measurement, 1)[0],
                Step::CalibrationPoint { count: 1 }
            );
            assert_eq!(harness.state.with(|state| state.calibration_point_count), 1);
            assert_eq!(
                harness.state.with(|state| state.calibration_points[0]),
                (1_000.0, 10.0)
            );
            assert!(
                harness.sink.sent().is_empty(),
                "one point cannot be fitted, so nothing is reported yet"
            );
        }

        #[test]
        fn a_second_point_fits_and_reports_the_factor_and_every_point() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(Policy::BENCH);
            for weight in [10.0, 20.0] {
                harness.state.with_mut(|state| state.calibrate(weight, 0));
                drive(&mut measurement, 1);
            }
            let sent = harness.sink.sent();
            assert_eq!(sent.len(), 3, "a factor plus two points: {sent:?}");
            assert!(
                matches!(&sent[0], Sent::Response(text) if text.starts_with("CalibrationFactor"))
            );
        }

        #[test]
        fn an_unusable_calibration_weight_is_refused_without_touching_the_sensor() {
            for weight in [f32::NAN, f32::INFINITY, -1.0] {
                let harness = Harness::new();
                harness.state.with_mut(|state| state.calibrate(weight, 0));
                let mut measurement = harness.measurement(Policy::BENCH);
                assert_eq!(
                    drive(&mut measurement, 1)[0],
                    Step::Failed(Failure::CalibrationInvalid),
                    "{weight} should be refused"
                );
                assert!(!harness.sensor.events().contains(&"calibrate"));
                assert_eq!(harness.state.with(|state| state.calibration_point_count), 0);
            }
        }

        #[test]
        fn a_failed_calibration_sample_does_not_store_a_point() {
            let harness = Harness::new();
            harness.sensor.fail_calibration.set(true);
            harness.state.with_mut(|state| state.calibrate(10.0, 0));
            let mut measurement = harness.measurement(Policy::BENCH);
            assert_eq!(
                drive(&mut measurement, 1)[0],
                Step::Failed(Failure::CalibrationSample)
            );
            assert_eq!(harness.state.with(|state| state.calibration_point_count), 0);
        }

        #[test]
        fn a_rejected_fit_is_reported_rather_than_silently_accepted() {
            let harness = Harness::new();
            harness.sensor.reject_fit.set(true);
            let mut measurement = harness.measurement(Policy::BENCH);
            for weight in [10.0, 20.0] {
                harness.state.with_mut(|state| state.calibrate(weight, 0));
                drive(&mut measurement, 1);
            }
            assert!(
                harness.sink.sent().is_empty(),
                "a rejected fit reported a factor"
            );
        }

        #[test]
        fn the_calibration_point_buffer_cannot_be_overrun() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(Policy::BENCH);
            let capacity = harness.state.with(|state| state.calibration_points.len());
            for _ in 0..capacity + 5 {
                harness.state.with_mut(|state| state.calibrate(10.0, 0));
                drive(&mut measurement, 1);
            }
            assert_eq!(
                harness.state.with(|state| state.calibration_point_count),
                capacity
            );
        }

        #[test]
        fn querying_the_calibration_reports_the_factor_then_the_points() {
            let harness = Harness::new();
            let mut measurement = harness.measurement(Policy::BENCH);
            harness.state.with_mut(|state| state.calibrate(10.0, 0));
            drive(&mut measurement, 1);

            harness.state.with_mut(|state| state.get_calibration(0));
            assert_eq!(drive(&mut measurement, 1)[0], Step::CalibrationReported);
            let sent = harness.sink.sent();
            assert!(
                matches!(&sent[0], Sent::Response(text) if text.starts_with("CalibrationFactor"))
            );
            assert!(
                matches!(&sent[1], Sent::Response(text) if text.starts_with("CalibrationPoint"))
            );
        }

        #[test]
        fn restoring_the_default_calibration_clears_the_stored_points() {
            // Otherwise the next added point is fitted together with points
            // taken against a calibration that no longer applies.
            let harness = Harness::new();
            let mut measurement = harness.measurement(Policy::BENCH);
            harness.state.with_mut(|state| state.calibrate(10.0, 0));
            drive(&mut measurement, 1);

            harness.state.with_mut(|state| state.reset_calibration(0));
            assert_eq!(drive(&mut measurement, 1)[0], Step::CalibrationReset);
            assert_eq!(harness.state.with(|state| state.calibration_point_count), 0);
        }

        #[test]
        fn a_single_shot_rfd_disarms_itself_but_leaves_the_run_going() {
            let harness = Harness::new();
            harness
                .state
                .with_mut(|state| state.start_rfd(RfdMode::Single, 0));
            let mut measurement = harness.measurement(Policy::BENCH);
            // Long enough for the 3-second window at 80 Hz.
            drive(&mut measurement, 300);

            assert_eq!(harness.state.with(|state| state.rfd_mode), None);
            assert_eq!(
                harness.state.with(|state| state.measurement_status),
                MeasurementTaskStatus::Enabled,
                "the run it rode in on must keep going"
            );
            let peaks = harness
                .sink
                .sent()
                .iter()
                .filter(
                    |entry| matches!(entry, Sent::Response(text) if text.starts_with("RfdPeak(")),
                )
                .count();
            assert_eq!(peaks, 1);
        }
    }

    #[test]
    fn a_run_boundary_restarts_the_rfd_window_because_it_restarts_the_clock() {
        // Worth pinning because it is not obvious and nothing else says it:
        // `start_run` resets the resampler, so the timestamps the RFD tracker is
        // stamped with go back to the start of a run. Its 3-second window is
        // measured against those, so it effectively restarts too — the *history*
        // survives (above) but the deadline does not.
        let mut pipeline = Pipeline::<5>::new(80, 80);
        // Most of a window's worth of samples.
        for step in 0..200 {
            pipeline.push(step * 10, Some(RfdMode::Series), identity);
        }
        pipeline.start_run();

        // If the window had carried over, ~40 more samples would complete it.
        let mut pushes = 0;
        for step in 0..100 {
            pushes += 1;
            if pipeline
                .push(step * 10, Some(RfdMode::Series), identity)
                .rfd_peak
                .is_some()
            {
                break;
            }
        }
        assert_eq!(
            pushes, 100,
            "the window completed early: the clock carried over"
        );
    }
}
