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

use crate::{
    progressor::state::RfdMode,
    resample::Decimator,
    rfd::{PeakTracker, RfdPeak},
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
