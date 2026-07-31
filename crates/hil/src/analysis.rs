//! Turning a capture into the numbers the assertions are written against.
//!
//! Everything here is computed from the **device's own** microsecond timestamps
//! rather than from host arrival times, so it measures the firmware's counter
//! arithmetic and not the BLE link or the host scheduler. Arrival times are kept
//! only for the packet rate, which is genuinely a property of the link.

use crate::proto::Sample;

/// Everything observed during one measurement run.
#[derive(Debug, Default, Clone)]
pub struct Capture {
    /// Samples in arrival order.
    pub samples: Vec<Sample>,
    /// Number of samples in each notification received.
    pub packet_sizes: Vec<usize>,
    /// Notifications that failed to decode, with the reason.
    pub malformed: Vec<String>,
    /// Non-measurement notifications that arrived during the run.
    pub other: Vec<(u8, Vec<u8>)>,
    /// Wall-clock length of the recording window, in seconds.
    pub wall_seconds: f64,
}

/// Statistics over a [`Capture`].
#[derive(Debug, Clone)]
pub struct Analysis {
    pub sample_count: usize,
    pub packet_count: usize,
    /// Report rate implied by the device's timestamps, in hertz.
    pub observed_rate_hz: f64,
    pub packets_per_second: f64,
    pub mean_spacing_us: f64,
    pub min_spacing_us: i64,
    pub max_spacing_us: i64,
    /// Standard deviation of the *regular* steps only.
    ///
    /// A genuine gap is counted as a gap, not folded into jitter: lumping them
    /// together hides both, turning one dropped packet into an alarming jitter
    /// figure and a real jitter problem into a plausible-looking one.
    pub jitter_us: f64,
    pub non_monotonic: usize,
    pub duplicates: usize,
    /// Steps larger than 1.5x the nominal period — dropped packets.
    pub gaps: usize,
    pub malformed: usize,
    /// The first timestamp of the run, in microseconds.
    ///
    /// Every other timing figure here measures *spacing*, which is blind to the
    /// origin: a run whose stamps begin at 250 s is perfectly spaced, perfectly
    /// monotonic and perfectly jitter-free. The API says microseconds since the
    /// measurement started, so the origin is part of the contract and needs its
    /// own number.
    pub first_timestamp_us: u32,
    pub load_min_kg: f32,
    pub load_max_kg: f32,
    pub load_mean_kg: f64,
}

/// Compute statistics, given the report rate the build was configured for.
pub fn analyse(capture: &Capture, report_rate_hz: u32) -> Analysis {
    let samples = &capture.samples;
    let nominal_us = 1_000_000.0 / report_rate_hz as f64;

    let mut analysis = Analysis {
        sample_count: samples.len(),
        packet_count: capture.packet_sizes.len(),
        observed_rate_hz: 0.0,
        packets_per_second: capture.packet_sizes.len() as f64 / capture.wall_seconds.max(1e-9),
        mean_spacing_us: 0.0,
        min_spacing_us: 0,
        max_spacing_us: 0,
        jitter_us: 0.0,
        non_monotonic: 0,
        duplicates: 0,
        gaps: 0,
        malformed: capture.malformed.len(),
        first_timestamp_us: samples.first().map(|s| s.timestamp_us).unwrap_or(0),
        load_min_kg: f32::NAN,
        load_max_kg: f32::NAN,
        load_mean_kg: 0.0,
    };

    if samples.len() < 2 {
        return analysis;
    }

    analysis.load_min_kg = samples.iter().map(|s| s.weight_kg).fold(f32::MAX, f32::min);
    analysis.load_max_kg = samples.iter().map(|s| s.weight_kg).fold(f32::MIN, f32::max);
    analysis.load_mean_kg =
        samples.iter().map(|s| s.weight_kg as f64).sum::<f64>() / samples.len() as f64;

    let mut steps = Vec::with_capacity(samples.len() - 1);
    for pair in samples.windows(2) {
        let step = pair[1].timestamp_us as i64 - pair[0].timestamp_us as i64;
        if step < 0 {
            analysis.non_monotonic += 1;
        } else if step == 0 {
            analysis.duplicates += 1;
        }
        steps.push(step);
    }

    let regular: Vec<i64> = steps
        .iter()
        .copied()
        .filter(|&step| step > 0 && (step as f64) <= 1.5 * nominal_us)
        .collect();
    analysis.gaps = steps
        .iter()
        .filter(|&&step| (step as f64) > 1.5 * nominal_us)
        .count();

    if !regular.is_empty() {
        let mean = regular.iter().sum::<i64>() as f64 / regular.len() as f64;
        analysis.mean_spacing_us = mean;
        analysis.min_spacing_us = *regular.iter().min().unwrap();
        analysis.max_spacing_us = *regular.iter().max().unwrap();
        let variance = regular
            .iter()
            .map(|&step| (step as f64 - mean).powi(2))
            .sum::<f64>()
            / regular.len() as f64;
        analysis.jitter_us = variance.sqrt();
        analysis.observed_rate_hz = 1_000_000.0 / mean;
    }

    analysis
}

/// Amplitude of a tone at `frequency_hz`, by direct correlation.
///
/// A one-bin DFT rather than a full spectrum: the frequency the mock was told to
/// generate is already known, so this answers "did it survive the resampler?"
/// without needing a power-of-two length or an FFT dependency.
pub fn correlate_tone(samples: &[Sample], frequency_hz: f64) -> f64 {
    if samples.is_empty() || frequency_hz <= 0.0 {
        return 0.0;
    }
    let (mut real, mut imaginary) = (0.0, 0.0);
    for sample in samples {
        let angle = 2.0 * std::f64::consts::PI * frequency_hz * (sample.timestamp_us as f64 / 1e6);
        real += sample.weight_kg as f64 * angle.cos();
        imaginary += sample.weight_kg as f64 * angle.sin();
    }
    2.0 * real.hypot(imaginary) / samples.len() as f64
}

/// Strongest non-DC frequency in the capture, by coarse spectral search.
pub fn dominant_frequency(samples: &[Sample], report_rate_hz: u32) -> f64 {
    if samples.len() < 8 {
        return 0.0;
    }
    let span_s =
        (samples[samples.len() - 1].timestamp_us as f64 - samples[0].timestamp_us as f64) / 1e6;
    if span_s <= 0.0 {
        return 0.0;
    }
    // Resolution is 1/span. Skip DC and the first bin, which carry any residual
    // offset rather than a tone.
    let resolution = 1.0 / span_s;
    let nyquist = report_rate_hz as f64 / 2.0;
    let steps = ((nyquist / resolution) as usize).clamp(3, 4000);

    let mut best = (0.0, 0.0);
    for step in 2..steps {
        let frequency = step as f64 * resolution;
        let magnitude = correlate_tone(samples, frequency);
        if magnitude > best.1 {
            best = (frequency, magnitude);
        }
    }
    best.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic(count: usize, period_us: u32, value: impl Fn(usize) -> f32) -> Capture {
        Capture {
            samples: (0..count)
                .map(|index| Sample {
                    weight_kg: value(index),
                    timestamp_us: (period_us / 2) + index as u32 * period_us,
                })
                .collect(),
            packet_sizes: vec![5; count / 5],
            malformed: Vec::new(),
            other: Vec::new(),
            wall_seconds: count as f64 * period_us as f64 / 1e6,
        }
    }

    #[test]
    fn a_perfect_stream_has_no_jitter_and_no_gaps() {
        let capture = synthetic(800, 12_500, |_| 1.0);
        let analysis = analyse(&capture, 80);

        assert!((analysis.observed_rate_hz - 80.0).abs() < 1e-9);
        assert_eq!(analysis.jitter_us, 0.0);
        assert_eq!(analysis.gaps, 0);
        assert_eq!(analysis.non_monotonic, 0);
        assert_eq!(analysis.duplicates, 0);
    }

    /// A dropped packet must be reported as a gap and must not inflate jitter —
    /// the distinction the harness exists to make.
    #[test]
    fn a_dropped_packet_is_a_gap_not_jitter() {
        let mut capture = synthetic(200, 12_500, |_| 1.0);
        capture.samples.drain(100..105);

        let analysis = analyse(&capture, 80);
        assert_eq!(analysis.gaps, 1);
        assert_eq!(
            analysis.jitter_us, 0.0,
            "the surviving steps are still exact"
        );
    }

    #[test]
    fn backwards_and_duplicate_stamps_are_counted_separately() {
        let mut capture = synthetic(50, 12_500, |_| 1.0);
        capture.samples[10].timestamp_us = capture.samples[9].timestamp_us;
        capture.samples[20].timestamp_us = 0;

        let analysis = analyse(&capture, 80);
        assert_eq!(analysis.duplicates, 1);
        assert_eq!(analysis.non_monotonic, 1);
    }

    #[test]
    fn a_tone_is_recovered_at_its_own_frequency() {
        let capture = synthetic(1600, 12_500, |index| {
            let t = index as f32 / 80.0;
            20.0 * (2.0 * std::f32::consts::PI * 3.0 * t).sin()
        });

        let amplitude = correlate_tone(&capture.samples, 3.0);
        assert!(
            (amplitude - 20.0).abs() < 1.0,
            "recovered {amplitude:.2} kg from a 20 kg tone"
        );

        let dominant = dominant_frequency(&capture.samples, 80);
        assert!(
            (dominant - 3.0).abs() < 0.2,
            "found the tone at {dominant:.3} Hz"
        );
    }

    #[test]
    fn an_empty_capture_does_not_panic() {
        let analysis = analyse(&Capture::default(), 80);
        assert_eq!(analysis.sample_count, 0);
        assert_eq!(analysis.observed_rate_hz, 0.0);
    }
}
