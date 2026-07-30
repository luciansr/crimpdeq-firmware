//! Synthetic load profiles for the firmware's test mode.
//!
//! Pure functions of sample index and rate, so a given configuration always
//! produces the same series — the host tests and the on-device mock generate
//! bit-identical signals, and the BLE test client can predict what it should
//! receive.

use libm::{cosf, sinf};

/// Kilograms produced when a waveform is disabled or exhausted.
const IDLE_KG: f32 = 0.0;

/// A replayable `(milliseconds, kilograms)` curve.
///
/// Points must be sorted by time. The profile linearly interpolates between
/// them and loops back to the start once past the final point.
pub type Table = &'static [(u32, f32)];

/// A captured-shape hangboard repeater, used as the default [`Waveform::Table`]
/// curve: a fast pull onto the edge, a held plateau, a slight sag as the
/// forearm fatigues, then a release.
pub const DEFAULT_TABLE: Table = &[
    (0, 0.0),
    (150, 8.0),
    (300, 26.0),
    (450, 34.0),
    (600, 35.5),
    (1500, 35.0),
    (2500, 33.5),
    (3500, 31.0),
    (4500, 28.0),
    (5000, 12.0),
    (5200, 0.0),
    (7000, 0.0),
];

/// The shape of the synthetic load.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Waveform {
    /// A steady load at `offset_kg`.
    Constant = 0,
    /// `offset_kg + amplitude_kg * sin(2*pi*frequency_hz*t)`.
    Sine = 1,
    /// A sawtooth rising from `offset_kg` to `offset_kg + amplitude_kg` once
    /// per `1/frequency_hz`, then dropping back.
    Ramp = 2,
    /// A square wave alternating between `offset_kg` and
    /// `offset_kg + amplitude_kg` at `frequency_hz`.
    Step = 3,
    /// A sine sweeping linearly from `frequency_hz` to `chirp_end_hz` over
    /// `period_s`, then repeating. Used to check frequency response end to end.
    Chirp = 4,
    /// Hangboard-style effort: rise, plateau with tremor, release, rest.
    Hangboard = 5,
    /// Replay of the embedded `(t, kg)` [`Table`].
    Table = 6,
}

impl Waveform {
    /// Decode a waveform selector received over the control point.
    pub const fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Waveform::Constant),
            1 => Some(Waveform::Sine),
            2 => Some(Waveform::Ramp),
            3 => Some(Waveform::Step),
            4 => Some(Waveform::Chirp),
            5 => Some(Waveform::Hangboard),
            6 => Some(Waveform::Table),
            _ => None,
        }
    }
}

/// Parameters shaping the generated load.
#[derive(Clone, Copy, Debug)]
pub struct WaveformConfig {
    /// Which shape to generate.
    pub waveform: Waveform,
    /// Peak deviation from `offset_kg`, in kilograms.
    pub amplitude_kg: f32,
    /// Baseline load in kilograms.
    pub offset_kg: f32,
    /// Fundamental frequency in hertz (start frequency for [`Waveform::Chirp`]).
    pub frequency_hz: f32,
    /// End frequency of a [`Waveform::Chirp`] sweep, in hertz.
    pub chirp_end_hz: f32,
    /// Length of one [`Waveform::Chirp`] sweep or [`Waveform::Hangboard`] cycle,
    /// in seconds.
    pub period_s: f32,
    /// Peak amplitude of the additive pseudo-random noise, in kilograms.
    pub noise_kg: f32,
    /// The curve replayed by [`Waveform::Table`].
    pub table: Table,
}

impl Default for WaveformConfig {
    fn default() -> Self {
        Self {
            waveform: Waveform::Sine,
            amplitude_kg: 20.0,
            offset_kg: 25.0,
            frequency_hz: 1.0,
            chirp_end_hz: 20.0,
            period_s: 10.0,
            noise_kg: 0.05,
            table: DEFAULT_TABLE,
        }
    }
}

impl WaveformConfig {
    /// A steady load — the quietest profile, handy as a baseline.
    pub fn constant(kilograms: f32) -> Self {
        Self {
            waveform: Waveform::Constant,
            offset_kg: kilograms,
            noise_kg: 0.0,
            ..Self::default()
        }
    }

    /// A pure tone, with no offset or noise, for frequency-response checks.
    pub fn sine(frequency_hz: f32, amplitude_kg: f32) -> Self {
        Self {
            waveform: Waveform::Sine,
            frequency_hz,
            amplitude_kg,
            offset_kg: 0.0,
            noise_kg: 0.0,
            ..Self::default()
        }
    }

    /// A frequency sweep from `start_hz` to `end_hz` over `period_s`.
    pub fn chirp(start_hz: f32, end_hz: f32, period_s: f32, amplitude_kg: f32) -> Self {
        Self {
            waveform: Waveform::Chirp,
            frequency_hz: start_hz,
            chirp_end_hz: end_hz,
            period_s,
            amplitude_kg,
            offset_kg: 0.0,
            noise_kg: 0.0,
            ..Self::default()
        }
    }

    /// Evaluate the load, in kilograms, at time `t` seconds.
    ///
    /// Noise is *not* applied here — it needs a generator with state, so
    /// [`WaveformGenerator`] adds it. This keeps the deterministic shape
    /// separately testable.
    pub fn value_at(&self, t: f32) -> f32 {
        match self.waveform {
            Waveform::Constant => self.offset_kg,
            Waveform::Sine => {
                self.offset_kg
                    + self.amplitude_kg * sinf(core::f32::consts::TAU * self.frequency_hz * t)
            }
            Waveform::Ramp => {
                let phase = fract(self.frequency_hz * t);
                self.offset_kg + self.amplitude_kg * phase
            }
            Waveform::Step => {
                let phase = fract(self.frequency_hz * t);
                if phase < 0.5 {
                    self.offset_kg
                } else {
                    self.offset_kg + self.amplitude_kg
                }
            }
            Waveform::Chirp => self.offset_kg + self.amplitude_kg * chirp_value(self, t),
            Waveform::Hangboard => hangboard_value(self, t),
            Waveform::Table => table_value(self.table, t),
        }
    }
}

/// Fractional part of a non-negative value, in `[0, 1)`.
fn fract(value: f32) -> f32 {
    if !value.is_finite() {
        return 0.0;
    }
    let wrapped = value - (value as i64) as f32;
    if wrapped < 0.0 {
        wrapped + 1.0
    } else {
        wrapped
    }
}

/// A linear chirp: the instantaneous frequency sweeps from `frequency_hz` to
/// `chirp_end_hz` across `period_s`, so the phase is the integral of that ramp.
fn chirp_value(config: &WaveformConfig, t: f32) -> f32 {
    if config.period_s <= 0.0 {
        return 0.0;
    }
    let local = t - (t / config.period_s) as i64 as f32 * config.period_s;
    let sweep_rate = (config.chirp_end_hz - config.frequency_hz) / config.period_s;
    let phase =
        core::f32::consts::TAU * (config.frequency_hz * local + 0.5 * sweep_rate * local * local);
    sinf(phase)
}

/// Hangboard repeater: a raised-cosine rise onto the edge, a plateau carrying a
/// slow tremor, a raised-cosine release, then rest before the next rep.
fn hangboard_value(config: &WaveformConfig, t: f32) -> f32 {
    /// Fraction of the cycle spent pulling on.
    const RISE: f32 = 0.12;
    /// Fraction of the cycle spent holding.
    const PLATEAU: f32 = 0.58;
    /// Fraction of the cycle spent releasing.
    const RELEASE: f32 = 0.10;
    /// Physiological tremor sits around 8-10 Hz.
    const TREMOR_HZ: f32 = 9.0;
    /// Tremor depth, as a fraction of the plateau load.
    const TREMOR_DEPTH: f32 = 0.04;
    /// How much the hold sags by the end of the plateau.
    const FATIGUE_SAG: f32 = 0.12;

    if config.period_s <= 0.0 {
        return IDLE_KG;
    }
    let peak = config.offset_kg + config.amplitude_kg;
    let phase = fract(t / config.period_s);

    if phase < RISE {
        // Raised cosine from 0 to peak — no discontinuity in the derivative,
        // so rate-of-force-development stays physically plausible.
        let x = phase / RISE;
        peak * 0.5 * (1.0 - cosf(core::f32::consts::PI * x))
    } else if phase < RISE + PLATEAU {
        let held = (phase - RISE) / PLATEAU;
        let sag = 1.0 - FATIGUE_SAG * held;
        let tremor = 1.0 + TREMOR_DEPTH * sinf(core::f32::consts::TAU * TREMOR_HZ * t);
        peak * sag * tremor
    } else if phase < RISE + PLATEAU + RELEASE {
        let x = (phase - RISE - PLATEAU) / RELEASE;
        let held = peak * (1.0 - FATIGUE_SAG);
        held * 0.5 * (1.0 + cosf(core::f32::consts::PI * x))
    } else {
        IDLE_KG
    }
}

/// Linear interpolation through a `(ms, kg)` table, looping at the end.
fn table_value(table: Table, t: f32) -> f32 {
    let Some((last_ms, _)) = table.last().copied() else {
        return IDLE_KG;
    };
    if table.len() < 2 || last_ms == 0 {
        return table.first().map_or(IDLE_KG, |(_, kg)| *kg);
    }

    let span_ms = last_ms as f32;
    let mut position_ms = t * 1000.0;
    if !position_ms.is_finite() {
        return IDLE_KG;
    }
    position_ms -= (position_ms / span_ms) as i64 as f32 * span_ms;
    if position_ms < 0.0 {
        position_ms += span_ms;
    }

    for window in table.windows(2) {
        let (start_ms, start_kg) = window[0];
        let (end_ms, end_kg) = window[1];
        if position_ms <= end_ms as f32 {
            let width = (end_ms - start_ms) as f32;
            if width <= 0.0 {
                return end_kg;
            }
            let fraction = (position_ms - start_ms as f32) / width;
            return start_kg + (end_kg - start_kg) * fraction;
        }
    }
    table[table.len() - 1].1
}

/// A small xorshift PRNG.
///
/// Deterministic and dependency-free, so a test run is reproducible and
/// `crimpdeq-core` does not grow a `rand` dependency for a test fixture.
#[derive(Clone, Debug)]
struct Xorshift32(u32);

impl Xorshift32 {
    const fn new(seed: u32) -> Self {
        // Zero is a fixed point of xorshift, so never seed with it.
        Self(if seed == 0 { 0x2545_F491 } else { seed })
    }

    fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }

    /// A sample uniformly distributed in `[-1.0, 1.0)`.
    fn next_bipolar(&mut self) -> f32 {
        // Take the top 24 bits so the result is exactly representable in f32.
        let unit = (self.next_u32() >> 8) as f32 / (1u32 << 24) as f32;
        unit * 2.0 - 1.0
    }
}

/// Produces the configured waveform sample by sample at a fixed rate.
///
/// The generator owns the sample index, so time advances exactly with the ADC
/// rate rather than with wall-clock reads — the same reason the resampler
/// derives its timestamps from a counter.
#[derive(Clone, Debug)]
pub struct WaveformGenerator {
    config: WaveformConfig,
    sample_rate_hz: u32,
    sample_index: u64,
    noise: Xorshift32,
}

impl WaveformGenerator {
    /// Start a generator producing `config` at `sample_rate_hz`.
    pub fn new(config: WaveformConfig, sample_rate_hz: u32) -> Self {
        Self {
            config,
            sample_rate_hz: sample_rate_hz.max(1),
            sample_index: 0,
            noise: Xorshift32::new(0x1701_4E7E),
        }
    }

    /// The configuration currently being generated.
    pub fn config(&self) -> &WaveformConfig {
        &self.config
    }

    /// Replace the configuration, restarting the phase so the new shape begins
    /// cleanly rather than jumping mid-cycle.
    pub fn set_config(&mut self, config: WaveformConfig) {
        self.config = config;
        self.restart();
    }

    /// Restart the waveform phase without changing the configuration.
    pub fn restart(&mut self) {
        self.sample_index = 0;
    }

    /// The rate this generator advances its clock at.
    pub const fn sample_rate_hz(&self) -> u32 {
        self.sample_rate_hz
    }

    /// Produce the next sample, in kilograms, and advance one sample period.
    pub fn next_kg(&mut self) -> f32 {
        let t = self.sample_index as f32 / self.sample_rate_hz as f32;
        self.sample_index += 1;

        let mut value = self.config.value_at(t);
        if self.config.noise_kg > 0.0 {
            value += self.config.noise_kg * self.noise.next_bipolar();
        }
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constant_holds_its_level() {
        let config = WaveformConfig::constant(42.0);
        for &t in &[0.0, 0.5, 12.75, 1000.0] {
            assert_eq!(config.value_at(t), 42.0);
        }
    }

    #[test]
    fn sine_hits_its_quarter_points() {
        let config = WaveformConfig::sine(1.0, 10.0);
        assert!(config.value_at(0.0).abs() < 1e-4);
        assert!((config.value_at(0.25) - 10.0).abs() < 1e-3);
        assert!(config.value_at(0.5).abs() < 1e-3);
        assert!((config.value_at(0.75) + 10.0).abs() < 1e-3);
    }

    #[test]
    fn sine_stays_within_its_envelope() {
        let config = WaveformConfig {
            offset_kg: 25.0,
            amplitude_kg: 20.0,
            frequency_hz: 3.0,
            noise_kg: 0.0,
            ..WaveformConfig::default()
        };
        for i in 0..1000 {
            let value = config.value_at(i as f32 / 500.0);
            assert!((5.0..=45.0).contains(&value), "{value} out of envelope");
        }
    }

    #[test]
    fn ramp_sweeps_the_full_range_and_resets() {
        let config = WaveformConfig {
            waveform: Waveform::Ramp,
            offset_kg: 0.0,
            amplitude_kg: 10.0,
            frequency_hz: 1.0,
            noise_kg: 0.0,
            ..WaveformConfig::default()
        };
        assert!(config.value_at(0.0).abs() < 1e-4);
        assert!((config.value_at(0.5) - 5.0).abs() < 1e-3);
        assert!((config.value_at(0.99) - 9.9).abs() < 1e-2);
        // Wraps back to the bottom on the next cycle.
        assert!(config.value_at(1.0).abs() < 1e-3);
    }

    #[test]
    fn step_alternates_between_two_levels() {
        let config = WaveformConfig {
            waveform: Waveform::Step,
            offset_kg: 2.0,
            amplitude_kg: 8.0,
            frequency_hz: 1.0,
            noise_kg: 0.0,
            ..WaveformConfig::default()
        };
        assert_eq!(config.value_at(0.1), 2.0);
        assert_eq!(config.value_at(0.6), 10.0);
        assert_eq!(config.value_at(1.1), 2.0);
    }

    #[test]
    fn chirp_frequency_rises_across_the_sweep() {
        let config = WaveformConfig::chirp(2.0, 40.0, 4.0, 1.0);
        // Count zero crossings in the first and last quarter of the sweep; a
        // rising sweep must produce many more crossings late than early.
        let crossings = |from: f32, to: f32| {
            let mut previous = config.value_at(from);
            let mut count = 0;
            let steps = 8000;
            for i in 1..=steps {
                let t = from + (to - from) * i as f32 / steps as f32;
                let value = config.value_at(t);
                if (previous < 0.0) != (value < 0.0) {
                    count += 1;
                }
                previous = value;
            }
            count
        };
        let early = crossings(0.0, 1.0);
        let late = crossings(3.0, 4.0);
        assert!(
            late > early * 3,
            "sweep did not rise: {early} early crossings vs {late} late"
        );
    }

    #[test]
    fn hangboard_rises_plateaus_and_releases() {
        let config = WaveformConfig {
            waveform: Waveform::Hangboard,
            offset_kg: 0.0,
            amplitude_kg: 40.0,
            period_s: 10.0,
            noise_kg: 0.0,
            ..WaveformConfig::default()
        };
        // Rest phase at the end of the cycle.
        assert_eq!(config.value_at(9.5), 0.0);
        // Starts from nothing and climbs.
        assert!(config.value_at(0.0) < 1.0);
        assert!(config.value_at(0.6) > 20.0);
        // Plateau sits near the peak, sagging slightly as it goes.
        let early_hold = config.value_at(1.5);
        let late_hold = config.value_at(6.5);
        assert!((30.0..=45.0).contains(&early_hold), "{early_hold}");
        assert!(
            late_hold < early_hold,
            "hold should sag: {early_hold} -> {late_hold}"
        );
        // Released by the end of the release window.
        assert!(config.value_at(8.1) < 1.0);
    }

    #[test]
    fn hangboard_plateau_carries_a_tremor() {
        let config = WaveformConfig {
            waveform: Waveform::Hangboard,
            offset_kg: 0.0,
            amplitude_kg: 40.0,
            period_s: 10.0,
            noise_kg: 0.0,
            ..WaveformConfig::default()
        };
        let mut minimum = f32::MAX;
        let mut maximum = f32::MIN;
        // Sample a short slice of the plateau, well away from the sag trend.
        for i in 0..200 {
            let value = config.value_at(2.0 + i as f32 / 1000.0);
            minimum = minimum.min(value);
            maximum = maximum.max(value);
        }
        // 4% tremor depth on a ~40 kg hold is a couple of kg peak to peak.
        assert!(maximum - minimum > 1.0, "no tremor: {minimum}..{maximum}");
    }

    #[test]
    fn table_interpolates_between_points_and_loops() {
        const TABLE: Table = &[(0, 0.0), (1000, 10.0), (2000, 0.0)];
        let config = WaveformConfig {
            waveform: Waveform::Table,
            table: TABLE,
            ..WaveformConfig::default()
        };
        assert!(config.value_at(0.0).abs() < 1e-4);
        assert!((config.value_at(0.5) - 5.0).abs() < 1e-3);
        assert!((config.value_at(1.0) - 10.0).abs() < 1e-3);
        assert!((config.value_at(1.5) - 5.0).abs() < 1e-3);
        // Loops back around after the final point.
        assert!((config.value_at(2.5) - 5.0).abs() < 1e-3);
    }

    #[test]
    fn default_table_is_sorted_and_starts_and_ends_unloaded() {
        assert!(DEFAULT_TABLE.len() >= 2);
        assert_eq!(DEFAULT_TABLE[0].1, 0.0);
        assert_eq!(DEFAULT_TABLE[DEFAULT_TABLE.len() - 1].1, 0.0);
        for window in DEFAULT_TABLE.windows(2) {
            assert!(window[0].0 < window[1].0, "table must be sorted by time");
        }
    }

    #[test]
    fn generator_advances_at_the_configured_rate() {
        // A 1 Hz sine at 80 SPS: 80 samples is exactly one cycle, so the
        // sample at index 20 must be the positive peak.
        let mut generator = WaveformGenerator::new(WaveformConfig::sine(1.0, 10.0), 80);
        let samples: Vec<f32> = (0..80).map(|_| generator.next_kg()).collect();
        assert!((samples[20] - 10.0).abs() < 1e-2, "{}", samples[20]);
        assert!((samples[60] + 10.0).abs() < 1e-2, "{}", samples[60]);
    }

    #[test]
    fn generator_is_deterministic_even_with_noise() {
        let config = WaveformConfig {
            noise_kg: 1.0,
            ..WaveformConfig::default()
        };
        let mut first = WaveformGenerator::new(config, 320);
        let mut second = WaveformGenerator::new(config, 320);
        for _ in 0..500 {
            assert_eq!(first.next_kg().to_bits(), second.next_kg().to_bits());
        }
    }

    #[test]
    fn noise_is_bounded_and_actually_varies() {
        let config = WaveformConfig {
            waveform: Waveform::Constant,
            offset_kg: 10.0,
            noise_kg: 0.5,
            ..WaveformConfig::default()
        };
        let mut generator = WaveformGenerator::new(config, 80);
        let mut minimum = f32::MAX;
        let mut maximum = f32::MIN;
        for _ in 0..5000 {
            let value = generator.next_kg();
            assert!((9.5..=10.5).contains(&value), "{value} outside noise bound");
            minimum = minimum.min(value);
            maximum = maximum.max(value);
        }
        assert!(maximum - minimum > 0.5, "noise barely moved");
    }

    #[test]
    fn restart_replays_the_same_shape() {
        let mut generator = WaveformGenerator::new(WaveformConfig::sine(2.0, 5.0), 80);
        let first: Vec<u32> = (0..40).map(|_| generator.next_kg().to_bits()).collect();
        generator.restart();
        let second: Vec<u32> = (0..40).map(|_| generator.next_kg().to_bits()).collect();
        assert_eq!(first, second);
    }

    #[test]
    fn waveform_selector_round_trips() {
        for waveform in [
            Waveform::Constant,
            Waveform::Sine,
            Waveform::Ramp,
            Waveform::Step,
            Waveform::Chirp,
            Waveform::Hangboard,
            Waveform::Table,
        ] {
            assert_eq!(Waveform::from_u8(waveform as u8), Some(waveform));
        }
        assert_eq!(Waveform::from_u8(7), None);
        assert_eq!(Waveform::from_u8(255), None);
    }
}
