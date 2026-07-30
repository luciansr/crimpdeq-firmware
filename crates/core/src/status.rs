//! Status colours for the addressable indicator LED.
//!
//! The colour model is pure arithmetic — no GPIO, no RMT, no timers — so it is
//! host-tested here and the firmware's `status_led` module only has to push the
//! resulting bytes down the wire.
//!
//! All maths is integer. The ESP32-C3 has no FPU, and this runs on every LED
//! refresh, so an HSV conversion in `f32` would be a surprisingly expensive way
//! to blink an LED.

/// A 24-bit colour, one byte per channel.
///
/// Channel *order on the wire* is the LED's business (WS2812-family parts take
/// green first); this type is plain RGB.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Rgb {
    /// Red channel.
    pub r: u8,
    /// Green channel.
    pub g: u8,
    /// Blue channel.
    pub b: u8,
}

impl Rgb {
    /// Fully off.
    pub const OFF: Rgb = Rgb::new(0, 0, 0);

    /// Build a colour from its channels.
    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }

    /// Scale every channel by `brightness / 255`.
    ///
    /// This is the only place overall brightness is applied, so the power cap
    /// cannot be bypassed by a state that forgets to dim itself.
    pub const fn scaled(self, brightness: u8) -> Self {
        Self {
            r: ((self.r as u16 * brightness as u16) / 255) as u8,
            g: ((self.g as u16 * brightness as u16) / 255) as u8,
            b: ((self.b as u16 * brightness as u16) / 255) as u8,
        }
    }

    /// The sum of all channels, as a stand-in for how much current the LED
    /// draws at this colour. Used by the power tests below.
    pub const fn channel_sum(self) -> u16 {
        self.r as u16 + self.g as u16 + self.b as u16
    }
}

/// What the firmware is doing, as far as the LED is concerned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DeviceStatus {
    /// Powering up and initialising peripherals.
    Booting,
    /// Advertising and waiting for a central to connect.
    Advertising,
    /// Connected, but not streaming measurements.
    Connected,
    /// Streaming measurements; `load_kg` is the most recent reported sample.
    Measuring {
        /// The latest reported load, in kilograms.
        load_kg: f32,
    },
    /// The battery is low enough to warn about.
    LowBattery,
    /// A sensor or bus fault the firmware could not recover from.
    Fault,
}

/// The load, in kilograms, that maps to full-scale red while measuring.
pub const FULL_SCALE_KG: f32 = 100.0;

/// Default overall brightness.
///
/// Deliberately low: this is a LiPo-powered device, and an addressable LED at
/// full brightness draws more than the rest of the board put together. At this
/// setting a single WS2812-family LED sits around 2 mA on top of its ~1 mA
/// quiescent draw, instead of the ~60 mA it can reach at full white.
pub const DEFAULT_BRIGHTNESS: u8 = 24;

/// Colour marking a **test-mode** build, shown whenever the sensor is mocked.
///
/// Magenta is used by no other state, so a mocked device can never be mistaken
/// for one reading a real load cell.
pub const TEST_MODE_COLOR: Rgb = Rgb::new(255, 0, 255);

/// Number of animation phase steps in one cycle.
pub const PHASE_STEPS: u16 = 256;

impl DeviceStatus {
    /// The colour to display at animation `phase` (0..[`PHASE_STEPS`]).
    ///
    /// `phase` is supplied by the caller's refresh loop rather than read from a
    /// clock here, which keeps this function pure and testable.
    pub fn color(&self, phase: u16) -> Rgb {
        let phase = phase % PHASE_STEPS;
        match self {
            // Fast white blink while bringing peripherals up.
            DeviceStatus::Booting => {
                if phase < PHASE_STEPS / 4 {
                    Rgb::new(255, 255, 255)
                } else {
                    Rgb::OFF
                }
            }
            // Slow blue breathing while waiting for a central.
            DeviceStatus::Advertising => {
                let level = triangle(phase);
                Rgb::new(0, 0, 255).scaled(level)
            }
            // Steady green once connected but idle.
            DeviceStatus::Connected => Rgb::new(0, 255, 0),
            // Load-mapped colour: green at rest through yellow to red at full
            // scale, with brightness rising alongside so a sine visibly pulses
            // even before the hue has shifted much.
            DeviceStatus::Measuring { load_kg } => load_color(*load_kg),
            // Amber double-blink for low battery.
            DeviceStatus::LowBattery => {
                if double_blink(phase) {
                    Rgb::new(255, 140, 0)
                } else {
                    Rgb::OFF
                }
            }
            // Red double-blink for a fault — same rhythm, unmistakable colour.
            DeviceStatus::Fault => {
                if double_blink(phase) {
                    Rgb::new(255, 0, 0)
                } else {
                    Rgb::OFF
                }
            }
        }
    }
}

/// A 0→255→0 triangle across one phase cycle, for breathing animations.
fn triangle(phase: u16) -> u8 {
    let half = PHASE_STEPS / 2;
    if phase < half {
        (phase * 255 / half) as u8
    } else {
        ((PHASE_STEPS - phase - 1) * 255 / half) as u8
    }
}

/// Two short pulses near the start of the cycle, then a pause.
fn double_blink(phase: u16) -> bool {
    matches!(phase, 0..=31 | 64..=95)
}

/// Map a load in kilograms onto a colour, green through yellow to red.
///
/// Hue runs from 120° (green, unloaded) to 0° (red, at [`FULL_SCALE_KG`]), and
/// value rises from a dim floor to full, so the LED both changes colour and
/// visibly pulses with the applied force. Negative loads — which mean the cell
/// is being pushed rather than pulled — show as blue, so they are obvious.
pub fn load_color(load_kg: f32) -> Rgb {
    /// Dimmest value shown while measuring, so the LED never looks dead.
    const FLOOR: u16 = 40;

    if load_kg.is_nan() {
        return Rgb::new(255, 0, 0);
    }
    if load_kg < 0.0 {
        let depth = scale_to_255(-load_kg);
        return Rgb::new(0, 0, (FLOOR + depth as u16 * (255 - FLOOR) / 255) as u8);
    }

    let fraction = scale_to_255(load_kg);
    let value = (FLOOR + fraction as u16 * (255 - FLOOR) / 255) as u8;
    // Hue 120° -> 0° is exactly the green-to-red edge of the colour wheel, so
    // it reduces to a two-channel ramp with no blue at all.
    let red = fraction;
    let green = 255 - fraction;
    Rgb::new(red, green, 0).scaled(value)
}

/// Map `0.0..=FULL_SCALE_KG` onto `0..=255`, saturating past full scale.
///
/// Callers filter NaN out first, so the only non-finite input reaching here is
/// an infinity — which is "past full scale" and saturates rather than folding
/// back to zero.
fn scale_to_255(load_kg: f32) -> u8 {
    if load_kg <= 0.0 {
        return 0;
    }
    // Infinity compares greater than full scale, so it saturates here rather
    // than reaching the cast below.
    if load_kg >= FULL_SCALE_KG {
        return 255;
    }
    (load_kg * 255.0 / FULL_SCALE_KG) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scaling_dims_every_channel_proportionally() {
        let white = Rgb::new(255, 255, 255);
        assert_eq!(white.scaled(255), white);
        assert_eq!(white.scaled(0), Rgb::OFF);
        let dim = white.scaled(DEFAULT_BRIGHTNESS);
        assert_eq!(dim, Rgb::new(24, 24, 24));
    }

    #[test]
    fn default_brightness_keeps_the_led_well_under_full_power() {
        // The power discipline this device needs: even full white at the
        // default brightness must stay under 10% of the LED's peak draw.
        let worst_case = Rgb::new(255, 255, 255).scaled(DEFAULT_BRIGHTNESS);
        let peak = Rgb::new(255, 255, 255);
        assert!(
            worst_case.channel_sum() * 10 < peak.channel_sum(),
            "default brightness draws {} of {}",
            worst_case.channel_sum(),
            peak.channel_sum()
        );
    }

    #[test]
    fn test_mode_colour_is_unlike_every_operational_state() {
        // A mocked device must never be confusable with a real one, so the
        // test-mode colour cannot coincide with any state's colour.
        let states = [
            DeviceStatus::Booting,
            DeviceStatus::Advertising,
            DeviceStatus::Connected,
            DeviceStatus::Measuring { load_kg: 0.0 },
            DeviceStatus::Measuring { load_kg: 50.0 },
            DeviceStatus::Measuring { load_kg: 100.0 },
            DeviceStatus::LowBattery,
            DeviceStatus::Fault,
        ];
        for state in states {
            for phase in 0..PHASE_STEPS {
                assert_ne!(
                    state.color(phase),
                    TEST_MODE_COLOR,
                    "{state:?} at phase {phase} collides with the test-mode colour"
                );
            }
        }
        // It is the only state with both red and blue fully lit and no green.
        assert_eq!(TEST_MODE_COLOR, Rgb::new(255, 0, 255));
    }

    #[test]
    fn unloaded_measuring_is_green_and_full_scale_is_red() {
        let unloaded = load_color(0.0);
        assert_eq!(unloaded.r, 0, "no red with no load");
        assert!(unloaded.g > 0, "should still be visibly lit");

        let loaded = load_color(FULL_SCALE_KG);
        assert_eq!(loaded.g, 0, "no green at full scale");
        assert_eq!(loaded.r, 255, "full red at full scale");
    }

    #[test]
    fn mid_load_is_yellow_ish() {
        let colour = load_color(FULL_SCALE_KG / 2.0);
        assert!(colour.r > 0 && colour.g > 0, "{colour:?} should mix");
        assert_eq!(colour.b, 0, "the green-to-red edge carries no blue");
    }

    #[test]
    fn brightness_rises_monotonically_with_load() {
        // The property that makes a mocked sine visible without an app.
        let mut previous = load_color(0.0).channel_sum();
        for step in 1..=20 {
            let load = step as f32 * FULL_SCALE_KG / 20.0;
            let current = load_color(load).channel_sum();
            assert!(
                current >= previous,
                "brightness dropped at {load} kg: {previous} -> {current}"
            );
            previous = current;
        }
    }

    #[test]
    fn load_beyond_full_scale_saturates_instead_of_wrapping() {
        let full = load_color(FULL_SCALE_KG);
        assert_eq!(load_color(FULL_SCALE_KG * 3.0), full);
        assert_eq!(load_color(f32::INFINITY), full);
    }

    #[test]
    fn negative_load_reads_as_blue() {
        let pushed = load_color(-20.0);
        assert_eq!(pushed.r, 0);
        assert_eq!(pushed.g, 0);
        assert!(pushed.b > 0, "compression should be visible");
    }

    #[test]
    fn a_not_a_number_load_shows_as_an_error_colour() {
        assert_eq!(load_color(f32::NAN), Rgb::new(255, 0, 0));
    }

    #[test]
    fn advertising_breathes_rather_than_sitting_still() {
        let levels: Vec<u16> = (0..PHASE_STEPS)
            .map(|phase| DeviceStatus::Advertising.color(phase).channel_sum())
            .collect();
        let minimum = levels.iter().copied().min().unwrap();
        let maximum = levels.iter().copied().max().unwrap();
        assert!(maximum > minimum, "advertising should animate");
        // Blue only.
        for phase in 0..PHASE_STEPS {
            let colour = DeviceStatus::Advertising.color(phase);
            assert_eq!((colour.r, colour.g), (0, 0));
        }
    }

    #[test]
    fn blinking_states_actually_turn_off() {
        for state in [
            DeviceStatus::Booting,
            DeviceStatus::LowBattery,
            DeviceStatus::Fault,
        ] {
            let off_count = (0..PHASE_STEPS)
                .filter(|phase| state.color(*phase) == Rgb::OFF)
                .count();
            assert!(off_count > 0, "{state:?} never blinks off");
            assert!(off_count < PHASE_STEPS as usize, "{state:?} is never lit");
        }
    }

    #[test]
    fn connected_is_steady() {
        let first = DeviceStatus::Connected.color(0);
        for phase in 1..PHASE_STEPS {
            assert_eq!(DeviceStatus::Connected.color(phase), first);
        }
    }

    #[test]
    fn phase_wraps_instead_of_panicking() {
        // The refresh loop supplies a free-running counter; out-of-range phases
        // must fold back rather than index out of bounds.
        assert_eq!(
            DeviceStatus::Advertising.color(PHASE_STEPS + 7),
            DeviceStatus::Advertising.color(7)
        );
        assert_eq!(
            DeviceStatus::Fault.color(u16::MAX),
            DeviceStatus::Fault.color(u16::MAX % PHASE_STEPS)
        );
    }
}
