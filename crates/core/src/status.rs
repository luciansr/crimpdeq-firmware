//! Status colours for the addressable indicator LED.
//!
//! The colour model is pure arithmetic — no GPIO, no PWM, no timers — so it is
//! host-tested here and the firmware's `status_led` module only has to push the
//! resulting bytes down the wire.
//!
//! All maths is integer and this runs on every LED refresh, so an HSV conversion
//! in `f32` would be a surprisingly expensive way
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

/// Below this the *indicator* shows a low battery, in millivolts.
///
/// **Not the same number as [`crate::battery::LOW_BATTERY_MV`]**, and the
/// difference is deliberate: that one is 3300 mV and is where the firmware emits
/// the protocol's low-power warning and then powers the device off. This one is
/// 200 mV higher so the light says "nearly empty" while there is still something
/// to say it about — a warning that arrives at the same instant as the shutdown
/// is not a warning.
///
/// Both were called `LOW_BATTERY_MV`, in one crate, with no cross-reference
/// either way. Renamed rather than unified, because unifying them is the wrong
/// fix — see the test below, which pins this one *above* the other.
pub const INDICATOR_LOW_BATTERY_MV: u32 = 3500;

/// What the indicator needs to know about the device, and nothing more.
///
/// Deliberately plain `bool`s rather than the firmware's `SleepState` and
/// `MeasurementTaskStatus`: the status module is behind its own cargo feature,
/// and making it name types from `progressor::state` would tie the two together
/// for no gain. The caller does the one-line translation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StatusSnapshot {
    /// Deep sleep has been requested or entered.
    pub sleeping: bool,
    /// A measurement run is in progress.
    pub measuring: bool,
    /// A central is connected.
    pub connected: bool,
    /// Last battery reading, in millivolts.
    pub battery_mv: u32,
    /// Most recently reported load, in kilograms.
    pub load_kg: f32,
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

/// Frames per second the animations below are timed against.
///
/// Phases are counted in frames, so a light refreshed at any other rate runs
/// every animation at the wrong speed.
pub const FRAMES_PER_SECOND: u32 = 30;

/// How often a resting status flashes: once a second.
pub const FLASH_PERIOD_FRAMES: u16 = FRAMES_PER_SECOND as u16;

/// How long each of those flashes lasts: 100 ms.
///
/// Being dark for the other nine tenths is the whole power saving, so this and
/// the period matter far more to the battery than the flash's brightness does.
pub const FLASH_ON_FRAMES: u16 = 3;

/// Number of animation phase steps in one cycle.
///
/// A whole number of flash periods, or the rhythm would stumble at the wrap.
pub const PHASE_STEPS: u16 = 240;

const _: () = assert!(PHASE_STEPS.is_multiple_of(FLASH_PERIOD_FRAMES));

/// How hard a light should drive the colour it is given.
///
/// The colour says what to show; this says whether it is on briefly or for
/// good, which is what decides how much brightness the battery can afford.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Glow {
    /// Lit for a moment and dark in between. Can be as bright as the part allows.
    Flash,
    /// Lit continuously, so its brightness is a standing cost.
    Steady,
}

impl DeviceStatus {
    /// What the indicator should show for a device in this condition.
    ///
    /// `None` means **blank the indicator and leave it blanked** — the device is
    /// going to sleep, and an LED is the one peripheral whose job ends before
    /// the CPU's does. That is why this returns an `Option` rather than an
    /// `Off` variant: "off" is not a status the device is in, it is the absence
    /// of any indication, and the caller has to stop refreshing rather than keep
    /// pushing a black frame at it.
    ///
    /// The order below is a priority, and the low battery sitting at the top of
    /// it is the point: a flat pack is the one condition worth interrupting
    /// every other display for, because it is the only one the user can act on.
    ///
    /// [`DeviceStatus::Booting`] and [`DeviceStatus::Fault`] are never returned.
    /// Booting is over by the time anything has a snapshot to hand, and nothing
    /// yet records a fault in the device state — when something does, it belongs
    /// here, above the battery.
    pub fn from_snapshot(snapshot: StatusSnapshot) -> Option<DeviceStatus> {
        if snapshot.sleeping {
            return None;
        }
        Some(if snapshot.battery_mv < INDICATOR_LOW_BATTERY_MV {
            DeviceStatus::LowBattery
        } else if snapshot.measuring {
            DeviceStatus::Measuring {
                load_kg: snapshot.load_kg,
            }
        } else if snapshot.connected {
            DeviceStatus::Connected
        } else {
            DeviceStatus::Advertising
        })
    }

    /// Whether this status blinks or stays lit.
    ///
    /// Only a run stays lit: its colour is the reading, and someone is watching.
    pub const fn glow(&self) -> Glow {
        match self {
            DeviceStatus::Measuring { .. } => Glow::Steady,
            DeviceStatus::Booting
            | DeviceStatus::Advertising
            | DeviceStatus::Connected
            | DeviceStatus::LowBattery
            | DeviceStatus::Fault => Glow::Flash,
        }
    }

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
            // A short blue flash while waiting for a central.
            DeviceStatus::Advertising => flash(phase, Rgb::new(0, 0, 255)),
            // The same flash in green once connected but idle.
            DeviceStatus::Connected => flash(phase, Rgb::new(0, 255, 0)),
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

/// `colour` for the first moment of every flash period, dark for the rest.
fn flash(phase: u16, colour: Rgb) -> Rgb {
    if phase % FLASH_PERIOD_FRAMES < FLASH_ON_FRAMES {
        colour
    } else {
        Rgb::OFF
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

    /// A healthy, awake, idle, disconnected device.
    fn awake() -> StatusSnapshot {
        StatusSnapshot {
            sleeping: false,
            measuring: false,
            connected: false,
            battery_mv: 4_100,
            load_kg: 0.0,
        }
    }

    #[test]
    fn a_sleeping_device_shows_nothing_at_all() {
        // Not a black frame — no frame. The refresh loop has to stop, which is
        // also why "off" and "stranded in deep sleep" look identical.
        assert_eq!(
            DeviceStatus::from_snapshot(StatusSnapshot {
                sleeping: true,
                ..awake()
            }),
            None
        );
    }

    #[test]
    fn sleep_outranks_every_other_condition() {
        assert_eq!(
            DeviceStatus::from_snapshot(StatusSnapshot {
                sleeping: true,
                measuring: true,
                connected: true,
                battery_mv: 3_000,
                load_kg: 40.0,
            }),
            None
        );
    }

    #[test]
    fn the_four_operational_conditions_map_to_their_own_state() {
        assert_eq!(
            DeviceStatus::from_snapshot(awake()),
            Some(DeviceStatus::Advertising)
        );
        assert_eq!(
            DeviceStatus::from_snapshot(StatusSnapshot {
                connected: true,
                ..awake()
            }),
            Some(DeviceStatus::Connected)
        );
        assert_eq!(
            DeviceStatus::from_snapshot(StatusSnapshot {
                connected: true,
                measuring: true,
                load_kg: 31.5,
                ..awake()
            }),
            Some(DeviceStatus::Measuring { load_kg: 31.5 })
        );
        assert_eq!(
            DeviceStatus::from_snapshot(StatusSnapshot {
                battery_mv: INDICATOR_LOW_BATTERY_MV - 1,
                ..awake()
            }),
            Some(DeviceStatus::LowBattery)
        );
    }

    #[test]
    fn advertising_and_connected_stay_distinguishable() {
        // The LED is a diagnostic instrument, and these are the two states you
        // most need to tell apart when a link is flapping. An earlier build
        // forced both to the same colour in test mode and made a repeatedly
        // dropping connection look exactly like an idle device.
        let advertising = DeviceStatus::from_snapshot(awake()).unwrap();
        let connected = DeviceStatus::from_snapshot(StatusSnapshot {
            connected: true,
            ..awake()
        })
        .unwrap();
        assert_ne!(advertising, connected);
        let differs =
            (0..PHASE_STEPS).any(|phase| advertising.color(phase) != connected.color(phase));
        assert!(differs, "the two states must not render identically");
    }

    #[test]
    fn a_low_battery_is_shown_even_mid_measurement() {
        // A flat pack is the only condition here the user can actually act on,
        // so it outranks the display they are looking at.
        let status = DeviceStatus::from_snapshot(StatusSnapshot {
            measuring: true,
            connected: true,
            battery_mv: 3_200,
            load_kg: 55.0,
            sleeping: false,
        });
        assert_eq!(status, Some(DeviceStatus::LowBattery));
    }

    #[test]
    fn the_low_battery_threshold_is_exclusive_at_the_boundary() {
        assert_eq!(
            DeviceStatus::from_snapshot(StatusSnapshot {
                battery_mv: INDICATOR_LOW_BATTERY_MV,
                ..awake()
            }),
            Some(DeviceStatus::Advertising),
            "exactly at the threshold is not yet low"
        );
    }

    #[test]
    fn the_low_battery_threshold_sits_above_the_cells_cliff() {
        // A single-cell LiPo falls off a cliff below ~3.3 V, so the warning has
        // to arrive with usable charge left — and below the ~3.7 V nominal, or
        // it would fire on a healthy pack.
        assert!((3_400..3_700).contains(&INDICATOR_LOW_BATTERY_MV));
    }

    /// The light must warn *before* the firmware powers the device off, or the
    /// warning arrives at the same instant as the shutdown and tells nobody
    /// anything. This is the relationship the two same-named constants used to
    /// leave implicit.
    #[test]
    fn the_indicator_warns_before_the_protocol_shuts_the_device_down() {
        const {
            assert!(
                INDICATOR_LOW_BATTERY_MV > crate::battery::LOW_BATTERY_MV,
                "the LED must warn above the shutdown threshold"
            );
        }
    }

    #[test]
    fn measuring_reports_whatever_load_it_was_given() {
        for load in [-12.0f32, 0.0, 45.0, 250.0] {
            let status = DeviceStatus::from_snapshot(StatusSnapshot {
                measuring: true,
                load_kg: load,
                ..awake()
            });
            assert_eq!(status, Some(DeviceStatus::Measuring { load_kg: load }));
        }
    }

    #[test]
    fn measuring_while_disconnected_still_reads_as_measuring() {
        // The run outlives the link by a moment on a disconnect, and showing
        // "advertising" during it would flicker.
        assert_eq!(
            DeviceStatus::from_snapshot(StatusSnapshot {
                measuring: true,
                connected: false,
                ..awake()
            }),
            Some(DeviceStatus::Measuring { load_kg: 0.0 })
        );
    }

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

    /// The two states a device spends its life in must be dark nearly all the
    /// time: 100 ms lit in every second.
    #[test]
    fn waiting_states_flash_for_a_tenth_of_every_second() {
        for (state, lit) in [
            (DeviceStatus::Advertising, Rgb::new(0, 0, 255)),
            (DeviceStatus::Connected, Rgb::new(0, 255, 0)),
        ] {
            let colours: Vec<Rgb> = (0..PHASE_STEPS).map(|phase| state.color(phase)).collect();
            for second in colours.chunks(FRAMES_PER_SECOND as usize) {
                assert_eq!(second.len(), 30);
                assert!(second[..3].iter().all(|colour| *colour == lit), "{state:?}");
                assert!(second[3..].iter().all(|colour| *colour == Rgb::OFF));
            }
        }
    }

    #[test]
    fn only_a_run_stays_lit() {
        // A state that is lit in every frame must not claim the flash budget.
        for state in [
            DeviceStatus::Booting,
            DeviceStatus::Advertising,
            DeviceStatus::Connected,
            DeviceStatus::Measuring { load_kg: 0.0 },
            DeviceStatus::LowBattery,
            DeviceStatus::Fault,
        ] {
            let always_lit = (0..PHASE_STEPS).all(|phase| state.color(phase) != Rgb::OFF);
            assert_eq!(always_lit, state.glow() == Glow::Steady, "{state:?}");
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
