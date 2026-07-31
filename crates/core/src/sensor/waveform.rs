//! Synthetic load profiles for the firmware's test mode.
//!
//! Pure functions of sample index and rate, so a given configuration always
//! produces the same series — the host tests and the on-device mock generate
//! bit-identical signals, and the BLE test client can predict what it should
//! receive.

use libm::{cosf, expf, sinf};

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
    /// Critical-force protocol: repeated 7 s pulls separated by 3 s of rest,
    /// with peak force decaying across reps toward an asymptote.
    CriticalForce = 7,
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
            7 => Some(Waveform::CriticalForce),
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
    /// A 45 kg hangboard repeater on a 10 s cycle (`peak = offset + amplitude`).
    ///
    /// Matches the firmware's `STARTUP_WAVEFORM`, so "what does a fresh device
    /// generate" has one answer. A repeater rests at zero and pulls positive,
    /// which is the shape climbing apps are built to plot; the previous sine
    /// default spent half its cycle below zero.
    fn default() -> Self {
        Self {
            waveform: Waveform::Hangboard,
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
            Waveform::CriticalForce => critical_force_value(self, t),
        }
    }

    /// A critical-force test: 7 s pulls separated by 3 s of rest.
    ///
    /// `peak_kg` is the force of the first rep; later reps decay toward
    /// [`CRITICAL_FORCE_FRACTION`] of it. `noise_kg` adds measurement noise on
    /// top of the built-in tremor.
    pub fn critical_force(peak_kg: f32, noise_kg: f32) -> Self {
        Self {
            waveform: Waveform::CriticalForce,
            offset_kg: 0.0,
            amplitude_kg: peak_kg,
            period_s: CRITICAL_FORCE_CYCLE_S,
            noise_kg,
            ..Self::default()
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
    ///
    /// 0.4 s of a 10 s cycle. A raised cosine from zero to `peak` over `T` peaks
    /// at `peak x pi / (2T)`, so a 45 kg rep develops force at ~177 kg/s — the
    /// range a real committed pull produces, and the same edge the critical-force
    /// waveform uses. It was 0.12 (1.2 s, ~59 kg/s), which is slower than anyone
    /// actually pulls and made the shape useless for exercising RFD.
    const RISE: f32 = 0.04;
    /// Fraction of the cycle spent holding.
    ///
    /// Absorbs the time freed from the rise, so the release and rest phases keep
    /// the positions in the cycle they always had.
    const PLATEAU: f32 = 0.66;
    /// Fraction of the cycle spent releasing.
    const RELEASE: f32 = 0.10;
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

/// Length of one critical-force work/rest cycle: 7 s pulling, 3 s resting.
pub const CRITICAL_FORCE_CYCLE_S: f32 = 10.0;
/// Fraction of the cycle spent pulling (7 s of 10 s).
const CRITICAL_FORCE_PULL_FRACTION: f32 = 0.7;
/// Reps in one protocol before it restarts. 24 reps is 4 minutes, the usual
/// length of the test.
pub const CRITICAL_FORCE_REPS: u32 = 24;
/// The plateau the protocol converges on, as a fraction of the first rep's peak.
/// Real subjects settle somewhere around 45-70% of maximum; 60% is mid-range.
pub const CRITICAL_FORCE_FRACTION: f32 = 0.6;
/// Rep count over which force decays by 1/e toward the plateau.
const CRITICAL_FORCE_DECAY_REPS: f32 = 6.0;
/// Fraction of the pull spent ramping on (and again ramping off). At a 7 s pull
/// this is ~0.4 s, giving a peak rate of force development near 170 kg/s for a
/// 45 kg pull — in the range a real maximal effort produces.
const CRITICAL_FORCE_EDGE: f32 = 0.06;
/// Physiological tremor frequency during a hold.
const TREMOR_HZ: f32 = 9.0;

/// Critical-force protocol: repeated pulls with force decaying across reps.
///
/// Each rep is a fast raised-cosine rise onto the edge, a hold carrying tremor,
/// a fast release, then rest. Peak force falls exponentially from the first
/// rep's `offset_kg + amplitude_kg` toward [`CRITICAL_FORCE_FRACTION`] of it,
/// which is the decay the test exists to measure. After
/// [`CRITICAL_FORCE_REPS`] the protocol restarts from full strength.
fn critical_force_value(config: &WaveformConfig, t: f32) -> f32 {
    if config.period_s <= 0.0 || !t.is_finite() {
        return IDLE_KG;
    }

    let cycles = t / config.period_s;
    if !cycles.is_finite() || cycles < 0.0 {
        return IDLE_KG;
    }
    let rep = (cycles as u32) % CRITICAL_FORCE_REPS;
    let phase = fract(cycles);

    if phase >= CRITICAL_FORCE_PULL_FRACTION {
        return IDLE_KG;
    }

    // Peak for this rep: exponential decay from the first rep's force toward
    // the critical-force asymptote.
    let first_peak = config.offset_kg + config.amplitude_kg;
    let plateau = first_peak * CRITICAL_FORCE_FRACTION;
    let peak = plateau + (first_peak - plateau) * expf(-(rep as f32) / CRITICAL_FORCE_DECAY_REPS);

    // Position within the pull, in 0..1.
    let pull = phase / CRITICAL_FORCE_PULL_FRACTION;
    let envelope = if pull < CRITICAL_FORCE_EDGE {
        // Rising onto the edge.
        0.5 * (1.0 - cosf(core::f32::consts::PI * (pull / CRITICAL_FORCE_EDGE)))
    } else if pull > 1.0 - CRITICAL_FORCE_EDGE {
        // Letting go.
        let x = (pull - (1.0 - CRITICAL_FORCE_EDGE)) / CRITICAL_FORCE_EDGE;
        0.5 * (1.0 + cosf(core::f32::consts::PI * x))
    } else {
        // Holding: a slight within-rep sag plus tremor.
        let held = (pull - CRITICAL_FORCE_EDGE) / (1.0 - 2.0 * CRITICAL_FORCE_EDGE);
        let sag = 1.0 - 0.05 * held;
        let tremor = 1.0 + 0.03 * sinf(core::f32::consts::TAU * TREMOR_HZ * t);
        sag * tremor
    };

    peak * envelope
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

    /// What a freshly flashed board generates before anyone configures anything.
    ///
    /// The regression is a default that plots negative. With the firmware's boot
    /// tare skipped in test mode, reported kilograms are these kilograms, so an
    /// app opened against a fresh board must see a plausible pull: resting at
    /// zero, never below it, and reaching a realistic peak.
    #[test]
    fn the_default_waveform_is_a_positive_going_hangboard_rep() {
        let config = WaveformConfig::default();
        assert_eq!(config.waveform, Waveform::Hangboard);

        let peak_kg = config.offset_kg + config.amplitude_kg;
        let mut low = f32::MAX;
        let mut high = f32::MIN;
        // Two full cycles, so the rest phase and the wrap are both covered.
        let steps = 20_000;
        for i in 0..steps {
            let t = 2.0 * config.period_s * i as f32 / steps as f32;
            let value = config.value_at(t);
            low = low.min(value);
            high = high.max(value);
        }

        assert!(
            low >= -0.01,
            "a fresh board must not generate negative load; dipped to {low:.2} kg"
        );
        assert!(
            low < 1.0,
            "the cycle must return to rest; floor was {low:.2} kg"
        );
        assert!(
            (0.9 * peak_kg..=1.05 * peak_kg).contains(&high),
            "peaked at {high:.1} kg against a configured peak of {peak_kg:.1} kg"
        );
    }

    #[test]
    fn sine_stays_within_its_envelope() {
        let config = WaveformConfig {
            waveform: Waveform::Sine,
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

    /// The rise has to be fast enough to be worth measuring.
    ///
    /// Peak rate of force development is the metric a hangboard rep exists to
    /// exercise, and a rise slower than a real pull makes the waveform useless
    /// for testing it. Bounded above as well as below: a rise so fast it is
    /// effectively a step would be just as unphysical.
    #[test]
    fn hangboard_rise_develops_force_at_a_realistic_rate() {
        let config = WaveformConfig {
            waveform: Waveform::Hangboard,
            offset_kg: 0.0,
            amplitude_kg: 45.0,
            period_s: 10.0,
            noise_kg: 0.0,
            ..WaveformConfig::default()
        };

        let step = 0.001;
        let mut peak_rfd: f32 = 0.0;
        let mut t = 0.0;
        while t < 1.0 {
            let slope = (config.value_at(t + step) - config.value_at(t)) / step;
            peak_rfd = peak_rfd.max(slope);
            t += step;
        }

        assert!(
            (100.0..=300.0).contains(&peak_rfd),
            "peak RFD was {peak_rfd:.0} kg/s; a real committed pull is 100-300"
        );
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
            Waveform::CriticalForce,
        ] {
            assert_eq!(Waveform::from_u8(waveform as u8), Some(waveform));
        }
        assert_eq!(Waveform::from_u8(8), None);
        assert_eq!(Waveform::from_u8(255), None);
    }

    #[test]
    fn critical_force_pulls_for_seven_seconds_and_rests_for_three() {
        let config = WaveformConfig::critical_force(45.0, 0.0);
        assert_eq!(config.period_s, 10.0);

        // Sample the first cycle at 1 ms resolution and find where load stops.
        let mut last_loaded_ms = 0u32;
        let mut first_loaded_ms = None;
        for ms in 0..10_000u32 {
            let value = config.value_at(ms as f32 / 1000.0);
            if value > 0.5 {
                first_loaded_ms.get_or_insert(ms);
                last_loaded_ms = ms;
            }
        }
        // Pull starts essentially at t=0 and ends by 7 s.
        assert!(first_loaded_ms.unwrap() < 100, "pull should start promptly");
        assert!(
            (6_800..=7_000).contains(&last_loaded_ms),
            "pull ended at {last_loaded_ms} ms, expected ~7000"
        );
        // Rest is genuinely unloaded.
        for ms in 7_100..10_000 {
            assert_eq!(config.value_at(ms as f32 / 1000.0), 0.0, "at {ms} ms");
        }
    }

    #[test]
    fn critical_force_reaches_the_requested_peak_on_the_first_rep() {
        let config = WaveformConfig::critical_force(45.0, 0.0);
        let mut peak = 0.0f32;
        for ms in 0..7_000u32 {
            peak = peak.max(config.value_at(ms as f32 / 1000.0));
        }
        assert!((peak - 45.0).abs() < 1.5, "first rep peaked at {peak} kg");
    }

    #[test]
    fn critical_force_decays_across_reps_toward_a_plateau() {
        let config = WaveformConfig::critical_force(45.0, 0.0);
        let rep_peak = |rep: u32| {
            let start = rep as f32 * 10.0;
            let mut peak = 0.0f32;
            for ms in 0..7_000u32 {
                peak = peak.max(config.value_at(start + ms as f32 / 1000.0));
            }
            peak
        };

        let peaks: Vec<f32> = (0..CRITICAL_FORCE_REPS).map(rep_peak).collect();

        // Monotonically falling — the signature of the test.
        for pair in peaks.windows(2) {
            assert!(pair[1] < pair[0], "rep force rose: {pair:?}");
        }
        // Converging on ~60% of the first rep rather than decaying to nothing.
        let plateau = 45.0 * CRITICAL_FORCE_FRACTION;
        let last = peaks[peaks.len() - 1];
        assert!(
            (last - plateau).abs() < 1.5,
            "settled at {last} kg, expected ~{plateau}"
        );
        // Still a substantial drop from the first rep.
        assert!(peaks[0] - last > 10.0, "not enough fatigue: {peaks:?}");
    }

    #[test]
    fn critical_force_restarts_after_the_protocol_length() {
        let config = WaveformConfig::critical_force(45.0, 0.0);
        let peak_at = |rep: u32| {
            let start = rep as f32 * 10.0;
            let mut peak = 0.0f32;
            for ms in 0..7_000u32 {
                peak = peak.max(config.value_at(start + ms as f32 / 1000.0));
            }
            peak
        };
        // Rep 24 is rep 0 of the next run through the protocol.
        assert!((peak_at(0) - peak_at(CRITICAL_FORCE_REPS)).abs() < 0.01);
    }

    #[test]
    fn critical_force_rises_fast_enough_for_a_realistic_rfd() {
        // Peak rate of force development, in kg/s, over the pull-on edge.
        let config = WaveformConfig::critical_force(45.0, 0.0);
        let step = 0.001f32;
        let mut peak_rate = 0.0f32;
        for i in 0..1_000 {
            let t = i as f32 * step;
            let rate = (config.value_at(t + step) - config.value_at(t)) / step;
            peak_rate = peak_rate.max(rate);
        }
        // A maximal pull develops force at 100-300 kg/s; anything much slower
        // would not exercise an app's RFD analysis.
        assert!(
            (100.0..300.0).contains(&peak_rate),
            "peak RFD was {peak_rate:.0} kg/s"
        );
    }

    #[test]
    fn critical_force_carries_tremor_and_accepts_noise() {
        // Tremor is intrinsic to the hold, before any noise is added.
        let quiet = WaveformConfig::critical_force(45.0, 0.0);
        let mut minimum = f32::MAX;
        let mut maximum = f32::MIN;
        for i in 0..300 {
            let value = quiet.value_at(3.0 + i as f32 / 1000.0);
            minimum = minimum.min(value);
            maximum = maximum.max(value);
        }
        assert!(maximum - minimum > 0.5, "no tremor: {minimum}..{maximum}");

        // Added measurement noise widens the spread further.
        let noisy = WaveformConfig::critical_force(45.0, 1.0);
        let mut generator = WaveformGenerator::new(noisy, 80);
        let mut noisy_min = f32::MAX;
        let mut noisy_max = f32::MIN;
        for index in 0..560 {
            let value = generator.next_kg();
            // Sample only the hold, away from the rise and release edges.
            if (80..480).contains(&index) {
                noisy_min = noisy_min.min(value);
                noisy_max = noisy_max.max(value);
            }
        }
        assert!(
            noisy_max - noisy_min > maximum - minimum,
            "noise did not widen the spread"
        );
    }
}
