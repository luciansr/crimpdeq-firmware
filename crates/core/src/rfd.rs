//! Rate of force development.
//!
//! RFD is `dF/dt` — how fast a climber builds force, not how much they end up
//! producing. Two people pulling the same 45 kg differ enormously in how quickly
//! they get there, and for contact strength the slope matters more than the peak.
//! The Tindeq API exposes it as commands `0x67` (one peak) and `0x68` (a series),
//! answered by responses `0x02` and `0x03`.
//!
//! # A caveat worth reading before trusting the numbers
//!
//! The published API names those commands and response codes but does not
//! document the **payload** they carry, and there is no real Progressor here to
//! compare against. This module produces `f32` kilograms per second plus a `u32`
//! microsecond timestamp — the same `(value, when)` shape every other measurement
//! in the protocol uses — but that layout is an inference, not a specification.
//! An app written against a real device may parse it differently.
//!
//! Answering is still better than the alternative. Before this, `0x67` was
//! decoded, acknowledged at the ATT layer and then silently dropped, so an app
//! waiting for `0x02` waited forever with nothing to show the user. A response in
//! a plausible layout can be misread; no response at all can only hang.

/// Samples spanned when estimating the slope.
///
/// A first difference between adjacent samples is almost all noise: at 1000 Hz
/// two samples are 1 ms apart, so a single count of ADC jitter becomes a huge
/// apparent slope. Differencing across a window long enough to cover a real rise
/// (a committed pull takes ~400 ms) but short enough to resolve its steepest part
/// is the standard compromise. Twenty milliseconds of samples is that window.
pub const SLOPE_WINDOW_MS: u32 = 20;

/// Longest run tracked before the peak is reported, in microseconds.
///
/// A peak-RFD attempt is one explosive pull. Beyond a few seconds the subject is
/// holding, not developing force, so continuing only risks catching a twitch on
/// release and calling it the peak.
pub const MEASUREMENT_WINDOW_US: u32 = 3_000_000;

/// The result of one peak-RFD measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RfdPeak {
    /// Peak rate of force development, in kilograms per second.
    pub kg_per_second: f32,
    /// When the peak occurred, in microseconds since the measurement started.
    pub timestamp_us: u32,
}

/// Tracks the steepest sustained rise across a measurement.
///
/// Fed the same `(kilograms, microseconds)` samples the measurement loop already
/// produces, so RFD costs one extra pass over data that exists anyway rather than
/// a second acquisition path.
#[derive(Debug, Clone)]
pub struct PeakTracker {
    history: [(f32, u32); HISTORY],
    filled: usize,
    next: usize,
    started_us: Option<u32>,
    peak: Option<RfdPeak>,
}

/// Samples retained for the slope window.
///
/// Sized for the fastest report rate offered (1000 Hz), where 20 ms is 20
/// samples; slower rates simply use fewer of the slots.
const HISTORY: usize = 32;

impl Default for PeakTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl PeakTracker {
    /// A tracker with no samples.
    pub const fn new() -> Self {
        Self {
            history: [(0.0, 0); HISTORY],
            filled: 0,
            next: 0,
            started_us: None,
            peak: None,
        }
    }

    /// Discard everything and start a fresh measurement.
    pub fn reset(&mut self) {
        self.filled = 0;
        self.next = 0;
        self.started_us = None;
        self.peak = None;
    }

    /// Feed one reported sample.
    ///
    /// Non-finite loads are ignored rather than propagated: an uninvertible
    /// calibration produces them, and one would otherwise poison the peak for the
    /// rest of the run.
    pub fn push(&mut self, kilograms: f32, timestamp_us: u32) {
        if !kilograms.is_finite() {
            return;
        }
        if self.started_us.is_none() {
            self.started_us = Some(timestamp_us);
        }

        // Difference against the *oldest* sample still inside the window, not
        // against whichever one happens to give the steepest answer. Taking the
        // best of all pairs sounds equivalent and is not: the shortest baseline
        // always wins, because at 1 ms apart a single count of ADC noise is
        // thousands of kilograms per second. A consistent ~20 ms baseline is what
        // makes the number a measurement rather than an amplifier for jitter.
        let window_us = SLOPE_WINDOW_MS * 1000;
        let minimum_us = window_us / 2;
        let mut baseline: Option<(f32, u32)> = None;
        let mut best_distance = u32::MAX;
        for index in 0..self.filled {
            let (past_kg, past_us) = self.history[index];
            let elapsed = timestamp_us.saturating_sub(past_us);
            // Too recent to difference against. This also skips the warm-up: the
            // first few samples of a run are milliseconds apart, and a 1 ms
            // baseline turns a fraction of a kilogram into thousands of kg/s,
            // which then latches as the peak for the whole measurement.
            if elapsed < minimum_us {
                continue;
            }
            // Closest to the nominal window from either side, so a report rate
            // slower than the window (40 Hz is 25 ms per sample) still measures,
            // using the shortest baseline it actually has.
            let distance = elapsed.abs_diff(window_us);
            if distance < best_distance {
                best_distance = distance;
                baseline = Some((past_kg, past_us));
            }
        }

        if let Some((past_kg, past_us)) = baseline {
            let elapsed_s = timestamp_us.saturating_sub(past_us) as f32 / 1e6;
            let slope = (kilograms - past_kg) / elapsed_s;
            if slope > 0.0 && self.peak.is_none_or(|peak| slope > peak.kg_per_second) {
                self.peak = Some(RfdPeak {
                    kg_per_second: slope,
                    timestamp_us,
                });
            }
        }

        self.history[self.next] = (kilograms, timestamp_us);
        self.next = (self.next + 1) % HISTORY;
        self.filled = (self.filled + 1).min(HISTORY);
    }

    /// The steepest rise seen so far, if any.
    pub const fn peak(&self) -> Option<RfdPeak> {
        self.peak
    }

    /// Whether the measurement window has elapsed.
    pub fn is_complete(&self, timestamp_us: u32) -> bool {
        self.started_us
            .is_some_and(|start| timestamp_us.saturating_sub(start) >= MEASUREMENT_WINDOW_US)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Feed a linear ramp at a known slope and expect that slope back.
    fn ramp(tracker: &mut PeakTracker, kg_per_second: f32, seconds: f32, rate_hz: u32) {
        let count = (seconds * rate_hz as f32) as u32;
        for step in 0..count {
            let t = step as f32 / rate_hz as f32;
            tracker.push(kg_per_second * t, (t * 1e6) as u32);
        }
    }

    #[test]
    fn a_known_ramp_reports_its_own_slope() {
        let mut tracker = PeakTracker::new();
        ramp(&mut tracker, 150.0, 0.5, 250);

        let peak = tracker.peak().expect("a rising ramp has a peak slope");
        assert!(
            (peak.kg_per_second - 150.0).abs() < 5.0,
            "expected ~150 kg/s, got {:.1}",
            peak.kg_per_second
        );
    }

    /// The steepest section is what a peak-RFD test is asking for, not the
    /// average across the pull.
    #[test]
    fn the_steepest_section_wins() {
        let mut tracker = PeakTracker::new();
        ramp(&mut tracker, 40.0, 0.3, 250);
        // A second, sharper pull layered on top.
        let base = 40.0 * 0.3;
        for step in 0..100 {
            let t = 0.3 + step as f32 / 250.0;
            tracker.push(base + 300.0 * (t - 0.3), (t * 1e6) as u32);
        }

        let peak = tracker.peak().unwrap();
        assert!(
            peak.kg_per_second > 200.0,
            "the sharp section should dominate; got {:.1}",
            peak.kg_per_second
        );
    }

    /// Letting go is a steep *negative* slope. Reporting its magnitude would make
    /// a fast release look like an explosive pull.
    #[test]
    fn releasing_does_not_count_as_force_development() {
        let mut tracker = PeakTracker::new();
        for step in 0..100 {
            let t = step as f32 / 250.0;
            tracker.push(45.0 - 400.0 * t, (t * 1e6) as u32);
        }
        assert_eq!(tracker.peak(), None, "a pure release has no positive slope");
    }

    /// A constant hold develops no force, however long it is held.
    #[test]
    fn a_steady_hold_has_no_peak() {
        let mut tracker = PeakTracker::new();
        for step in 0..500 {
            tracker.push(30.0, step * 4000);
        }
        assert_eq!(tracker.peak(), None);
    }

    /// Sample-to-sample noise on a flat signal must not read as a huge slope,
    /// which is exactly what a first difference between adjacent samples gives.
    #[test]
    fn noise_on_a_flat_signal_does_not_dominate() {
        let mut tracker = PeakTracker::new();
        let mut seed = 12345u32;
        for step in 0..1000u32 {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let jitter = (seed >> 16) as f32 / 65535.0 - 0.5; // +/- 0.5 kg
            tracker.push(30.0 + jitter, step * 1000);
        }

        let peak = tracker.peak().map(|peak| peak.kg_per_second).unwrap_or(0.0);
        assert!(
            peak < 100.0,
            "1 kg of noise produced {peak:.0} kg/s; the slope window is not working"
        );
    }

    /// The slowest report rate offered puts samples 25 ms apart — wider than the
    /// nominal 20 ms window. RFD still has to be measurable there, using the
    /// shortest baseline actually available.
    #[test]
    fn a_report_rate_slower_than_the_window_still_measures() {
        let mut tracker = PeakTracker::new();
        ramp(&mut tracker, 150.0, 1.0, 40);

        let peak = tracker.peak().expect("40 Hz must still produce a peak");
        assert!(
            (peak.kg_per_second - 150.0).abs() < 10.0,
            "expected ~150 kg/s at 40 Hz, got {:.1}",
            peak.kg_per_second
        );
    }

    /// The opening samples of a run are milliseconds apart. Differencing across
    /// them turns a fraction of a kilogram into thousands of kg/s, and because the
    /// peak latches, one such sample would define the whole measurement.
    #[test]
    fn the_first_samples_of_a_run_do_not_latch_a_false_peak() {
        let mut tracker = PeakTracker::new();
        // A step at the very start, then a genuine but gentler ramp.
        tracker.push(0.0, 0);
        tracker.push(20.0, 1000);
        ramp(&mut tracker, 150.0, 0.5, 250);

        let peak = tracker.peak().expect("the ramp registers");
        assert!(
            peak.kg_per_second < 2000.0,
            "a 1 ms step latched {:.0} kg/s as the peak",
            peak.kg_per_second
        );
    }

    #[test]
    fn reset_clears_the_measurement() {
        let mut tracker = PeakTracker::new();
        ramp(&mut tracker, 150.0, 0.5, 250);
        assert!(tracker.peak().is_some());

        tracker.reset();
        assert_eq!(tracker.peak(), None);
        assert!(!tracker.is_complete(MEASUREMENT_WINDOW_US * 2));
    }

    #[test]
    fn the_window_completes_after_three_seconds() {
        let mut tracker = PeakTracker::new();
        tracker.push(0.0, 0);
        assert!(!tracker.is_complete(1_000_000));
        assert!(tracker.is_complete(MEASUREMENT_WINDOW_US));
    }

    /// An uninvertible calibration produces non-finite loads. One must not poison
    /// the peak for the rest of the run.
    #[test]
    fn non_finite_loads_are_ignored() {
        let mut tracker = PeakTracker::new();
        tracker.push(f32::NAN, 0);
        tracker.push(f32::INFINITY, 1000);
        ramp(&mut tracker, 150.0, 0.5, 250);

        let peak = tracker.peak().expect("the real ramp still registers");
        assert!(peak.kg_per_second.is_finite());
        assert!((peak.kg_per_second - 150.0).abs() < 5.0);
    }
}
