//! Decimation from the ADC acquisition rate down to the BLE report rate.
//!
//! The ADC rate and the rate we report to the Tindeq API are independent. This
//! module is the bridge: it consumes raw ADC counts at the acquisition rate and
//! emits one averaged sample per output period, with an exact, jitter-free
//! timestamp derived from an output-sample counter rather than a clock read.
//!
//! # Why average instead of dropping samples
//!
//! Naive decimation (keep 1 of every N) folds every out-of-band noise component
//! straight into the measurement band. Averaging all N samples in the bin is a
//! box (first-order CIC) filter: for white ADC noise it is the maximum-likelihood
//! estimator of the mean, so it reduces noise by exactly `sqrt(N)` — no filter
//! does better on white noise, and it costs one add per input sample plus one
//! divide per output sample.
//!
//! The honest limitation is narrowband interference. The box response is a
//! `sinc`, whose first sidelobe is only −13 dB, so a tone that lands there folds
//! back into band barely attenuated (at 1000 → 40 Hz, 50 Hz mains folds into the
//! band at about −6 dB). If that ever shows up on real hardware the cheap upgrade
//! is a second accumulator stage (sinc², −26 dB sidelobe) — still integer-only,
//! at the cost of more passband droop. That is deliberately not built yet.
//!
//! # Why integers
//!
//! The ESP32-C3 is RV32IMC — it has no hardware FPU, so every `f32` operation is
//! a software-emulated libcall. Accumulating raw counts in an `i64` and dividing
//! once per output sample means the expensive raw→kg conversion happens at the
//! *report* rate, not the *acquisition* rate: at a 25:1 ratio that is 25× less
//! float work.

/// One averaged output sample produced by a [`Decimator`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    /// Mean of the raw ADC counts in this output bin, rounded to nearest.
    pub raw: i32,
    /// Zero-based index of this output sample since the last [`Decimator::reset`].
    pub index: u64,
    /// Microseconds since the start of measurement, at the **centre** of the
    /// averaging window (see [`Decimator::push`]).
    pub timestamp_us: u32,
}

/// Integer-ratio decimator: averages `input_rate / output_rate` raw samples into
/// one reported sample.
///
/// The constructor takes both rates rather than a ratio so call sites stay
/// rate-generic: adding fractional resampling later means adding a phase
/// accumulator here, not changing every caller.
#[derive(Clone, Debug)]
pub struct Decimator {
    input_rate_hz: u32,
    output_rate_hz: u32,
    ratio: u32,
    accumulator: i64,
    filled: u32,
    out_index: u64,
}

impl Decimator {
    /// Build a decimator for an exact integer rate ratio.
    ///
    /// # Panics
    ///
    /// Panics if either rate is zero or if `output_rate_hz` does not divide
    /// `input_rate_hz` exactly. In a `const` context this is a compile error,
    /// which is how the firmware rejects invalid rate pairs.
    pub const fn new(input_rate_hz: u32, output_rate_hz: u32) -> Self {
        assert!(input_rate_hz > 0, "input rate must be non-zero");
        assert!(output_rate_hz > 0, "report rate must be non-zero");
        assert!(
            input_rate_hz.is_multiple_of(output_rate_hz),
            "the report rate must divide the ADC rate exactly (integer ratio only)"
        );
        Self {
            input_rate_hz,
            output_rate_hz,
            ratio: input_rate_hz / output_rate_hz,
            accumulator: 0,
            filled: 0,
            out_index: 0,
        }
    }

    /// Number of input samples averaged into each output sample.
    pub const fn ratio(&self) -> u32 {
        self.ratio
    }

    /// The ADC acquisition rate this decimator was built for.
    pub const fn input_rate_hz(&self) -> u32 {
        self.input_rate_hz
    }

    /// The report rate this decimator emits at.
    pub const fn output_rate_hz(&self) -> u32 {
        self.output_rate_hz
    }

    /// Whether one output period is a whole number of microseconds.
    ///
    /// [`push`](Self::push) stays drift-free either way (it derives each stamp
    /// from the sample index with exact rational arithmetic rather than
    /// accumulating a rounded step), but a `false` here means consecutive
    /// timestamps are not uniformly spaced to the microsecond — worth logging.
    pub const fn output_period_is_whole_us(&self) -> bool {
        1_000_000u32.is_multiple_of(self.output_rate_hz)
    }

    /// Discard any partial bin and restart the output-sample counter at zero.
    ///
    /// Called when a measurement starts so timestamps are relative to it.
    pub fn reset(&mut self) {
        self.accumulator = 0;
        self.filled = 0;
        self.out_index = 0;
    }

    /// Feed one raw ADC sample, returning an averaged sample once a bin fills.
    ///
    /// The timestamp marks the **centre** of the averaging window. An output
    /// sample is the mean of the inputs spanning `[n, n+1)` output periods, so
    /// the instant it actually describes is `(n + 0.5)` periods — reporting the
    /// window start would claim the value arrived half a period before it did.
    ///
    /// The stamp is computed as `(2n + 1) * 1_000_000 / (2 * output_rate)` in
    /// `u64`, so it is exact and free of accumulated drift even when one output
    /// period is not a whole number of microseconds (e.g. the ADS1220's 90 SPS).
    /// It wraps at `u32::MAX` microseconds — about 71.6 minutes — which is
    /// inherent to the Tindeq API's `u32` timestamp field.
    pub fn push(&mut self, raw: i32) -> Option<Output> {
        self.accumulator += raw as i64;
        self.filled += 1;
        if self.filled < self.ratio {
            return None;
        }

        let ratio = self.ratio as i64;
        // Round half away from zero: plain truncation would bias every sample
        // toward zero by up to half a count.
        let half = ratio / 2;
        let mean = if self.accumulator >= 0 {
            (self.accumulator + half) / ratio
        } else {
            (self.accumulator - half) / ratio
        };

        let index = self.out_index;
        let timestamp_us = ((2 * index + 1) * 1_000_000 / (2 * self.output_rate_hz as u64)) as u32;

        self.accumulator = 0;
        self.filled = 0;
        self.out_index += 1;

        Some(Output {
            raw: mean as i32,
            index,
            timestamp_us,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ratio_one_passes_samples_through() {
        let mut dec = Decimator::new(80, 80);
        assert_eq!(dec.ratio(), 1);
        let out = dec.push(1234).unwrap();
        assert_eq!(out.raw, 1234);
        assert_eq!(out.index, 0);
        // Centre of the first 12500 us window.
        assert_eq!(out.timestamp_us, 6250);
    }

    #[test]
    fn emits_one_sample_per_full_bin() {
        let mut dec = Decimator::new(320, 80);
        assert_eq!(dec.ratio(), 4);
        assert_eq!(dec.push(10), None);
        assert_eq!(dec.push(20), None);
        assert_eq!(dec.push(30), None);
        let out = dec.push(40).unwrap();
        assert_eq!(out.raw, 25); // (10+20+30+40)/4
        assert_eq!(out.index, 0);
    }

    #[test]
    fn averages_rather_than_dropping_samples() {
        // A sample stream that a decimate-by-picking would misreport entirely:
        // alternating +1000/-1000 has mean zero, but keeping every 2nd sample
        // would report a constant -1000.
        let mut dec = Decimator::new(160, 80);
        let mut outputs = 0;
        for i in 0..10 {
            if let Some(out) = dec.push(if i % 2 == 0 { 1000 } else { -1000 }) {
                assert_eq!(out.raw, 0);
                outputs += 1;
            }
        }
        assert_eq!(outputs, 5);
    }

    #[test]
    fn rounds_half_away_from_zero_symmetrically() {
        // Sum 5 over 2 samples -> 2.5 -> 3.
        let mut dec = Decimator::new(160, 80);
        assert_eq!(dec.push(2), None);
        assert_eq!(dec.push(3).unwrap().raw, 3);
        // Sum -5 over 2 samples -> -2.5 -> -3, not -2.
        assert_eq!(dec.push(-2), None);
        assert_eq!(dec.push(-3).unwrap().raw, -3);
    }

    #[test]
    fn timestamps_are_monotonic_and_exactly_spaced() {
        for &(input, output, step) in &[
            (80u32, 80u32, 12_500u32),
            (320, 80, 12_500),
            (320, 160, 6_250),
            (320, 320, 3_125),
            (1000, 250, 4_000),
            (1000, 500, 2_000),
            (1000, 1000, 1_000),
            (1000, 40, 25_000),
            (250, 250, 4_000),
        ] {
            let mut dec = Decimator::new(input, output);
            assert!(dec.output_period_is_whole_us());
            let mut previous: Option<u32> = None;
            let mut emitted = 0u64;
            for i in 0..(input * 2) {
                if let Some(out) = dec.push(i as i32) {
                    assert_eq!(out.index, emitted);
                    if let Some(previous) = previous {
                        assert_eq!(
                            out.timestamp_us - previous,
                            step,
                            "{input} -> {output} Hz spacing"
                        );
                    } else {
                        assert_eq!(out.timestamp_us, step / 2, "{input} -> {output} Hz centre");
                    }
                    previous = Some(out.timestamp_us);
                    emitted += 1;
                }
            }
            assert_eq!(emitted as u32, input * 2 / (input / output));
        }
    }

    #[test]
    fn inexact_period_stays_drift_free() {
        // 90 Hz: one period is 11111.11 us, so no integer step is correct. A
        // naive `index * 11111` would lag by ~1 s after 100 s; exact rational
        // arithmetic keeps every stamp within a microsecond of the true time.
        let mut dec = Decimator::new(90, 90);
        assert!(!dec.output_period_is_whole_us());
        for index in 0..9_000u64 {
            let out = dec.push(0).unwrap();
            let exact_us = (index as f64 + 0.5) * 1_000_000.0 / 90.0;
            let error = out.timestamp_us as f64 - exact_us;
            assert!(error.abs() < 1.0, "index {index}: drifted by {error} us");
        }
    }

    #[test]
    fn reset_discards_the_partial_bin_and_restarts_the_clock() {
        let mut dec = Decimator::new(320, 80);
        dec.push(100);
        dec.push(100);
        dec.reset();
        // The two buffered samples are gone: a full bin of 4 starts over.
        assert_eq!(dec.push(8), None);
        assert_eq!(dec.push(8), None);
        assert_eq!(dec.push(8), None);
        let out = dec.push(8).unwrap();
        assert_eq!(out.raw, 8);
        assert_eq!(out.index, 0);
        assert_eq!(out.timestamp_us, 6250);
    }

    #[test]
    fn accumulator_survives_full_scale_input_at_a_large_ratio() {
        // 25:1 on full-scale 24-bit samples — the largest ratio we ship
        // (ADS1220 at 1000 SPS reporting at 40 Hz).
        let mut dec = Decimator::new(1000, 40);
        let full_scale = 8_388_607i32;
        let mut out = None;
        for _ in 0..25 {
            out = dec.push(full_scale);
        }
        assert_eq!(out.unwrap().raw, full_scale);

        let mut out = None;
        for _ in 0..25 {
            out = dec.push(-8_388_608);
        }
        assert_eq!(out.unwrap().raw, -8_388_608);
    }

    #[test]
    fn a_sine_survives_decimation_at_its_reported_frequency() {
        // 5 Hz sine sampled at 320 Hz, decimated to 80 Hz. The tone is well
        // inside the output band, so it must come through with its amplitude
        // essentially intact (box droop at 5/80 is under 0.1 dB).
        let input_rate = 320.0f64;
        let frequency = 5.0f64;
        let amplitude = 100_000.0f64;
        let mut dec = Decimator::new(320, 80);

        let mut outputs = alloc_vec();
        for n in 0..320 {
            let t = n as f64 / input_rate;
            let value = (amplitude * (core::f64::consts::TAU * frequency * t).sin()) as i32;
            if let Some(out) = dec.push(value) {
                outputs.push((out.timestamp_us as f64 * 1e-6, out.raw as f64));
            }
        }
        assert_eq!(outputs.len(), 80);

        // Correlate against the expected tone; a surviving sine gives ~A/2.
        let mut real = 0.0f64;
        let mut imaginary = 0.0f64;
        for (t, value) in &outputs {
            real += value * (core::f64::consts::TAU * frequency * t).cos();
            imaginary += value * (core::f64::consts::TAU * frequency * t).sin();
        }
        let magnitude = 2.0 * (real * real + imaginary * imaginary).sqrt() / outputs.len() as f64;
        let error = (magnitude - amplitude).abs() / amplitude;
        assert!(error < 0.02, "amplitude off by {:.1}%", error * 100.0);
    }

    /// The whole reason this module averages instead of picking every Nth
    /// sample. Both are run on the same out-of-band tone and compared, so the
    /// test states the design claim directly rather than asserting a magic
    /// threshold.
    #[test]
    fn averaging_rejects_out_of_band_tones_that_naive_decimation_aliases() {
        let input_rate = 1000.0f64;
        let amplitude = 100_000.0f64;

        // Peak output amplitude for a cosine at `frequency`, under each scheme.
        let peaks = |frequency: f64| {
            let mut dec = Decimator::new(1000, 250);
            let mut averaged = 0.0f64;
            let mut dropped = 0.0f64;
            for n in 0..1000 {
                let t = n as f64 / input_rate;
                let value = (amplitude * (core::f64::consts::TAU * frequency * t).cos()) as i32;
                if let Some(out) = dec.push(value) {
                    averaged = averaged.max((out.raw as f64).abs());
                }
                // The naive alternative: keep one sample in every four.
                if n % 4 == 0 {
                    dropped = dropped.max((value as f64).abs());
                }
            }
            (averaged / amplitude, dropped / amplitude)
        };

        // A tone exactly at the output rate is a null of the box response, and
        // the pathological case for sample-dropping: it aliases to DC at full
        // amplitude, which would read as a large phantom load.
        let (averaged, dropped) = peaks(250.0);
        assert!(
            dropped > 0.99,
            "sample-dropping should alias this to full scale, got {dropped:.3}"
        );
        assert!(
            averaged < 0.01,
            "averaging should null a tone at the output rate, got {averaged:.3}"
        );

        // Between the nulls the box filter is far weaker — its first sidelobe
        // is only about -13 dB — but it still beats dropping samples by a wide
        // margin. 450 Hz lands near that sidelobe: theory says ~14.9%.
        let (averaged, dropped) = peaks(450.0);
        assert!(dropped > 0.99, "sample-dropping aliases at full amplitude");
        assert!(
            (0.10..0.20).contains(&averaged),
            "expected the sidelobe near 15%, got {averaged:.3}"
        );
        assert!(
            averaged < dropped / 4.0,
            "averaging should beat dropping by a wide margin"
        );
    }

    #[test]
    #[should_panic(expected = "integer ratio only")]
    fn non_integer_ratio_is_rejected() {
        // The pair the firmware turns into a compile error: 1000 / 80 = 12.5.
        let _ = Decimator::new(1000, 80);
    }

    #[test]
    #[should_panic(expected = "non-zero")]
    fn zero_report_rate_is_rejected() {
        let _ = Decimator::new(1000, 0);
    }

    /// `crimpdeq-core` is `no_std` outside tests; tests are `std`, so a plain
    /// `Vec` is available for the signal-analysis tests above.
    fn alloc_vec() -> Vec<(f64, f64)> {
        Vec::new()
    }
}
