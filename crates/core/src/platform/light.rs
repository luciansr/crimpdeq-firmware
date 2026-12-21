//! One light, and how to make several behave as one.
//!
//! [`Indicator`](super::Indicator) is what the *application* talks to: it takes
//! a [`DeviceStatus`] and knows nothing about colours, animation, or how many
//! lights exist. This module is the layer below it — an individual light, and
//! the pieces that turn a status into frames on one or more of them.
//!
//! # Why a light is its own port
//!
//! The two indicators on this board started life welded into one struct with one
//! brightness. That is fine right up to the moment two lights need different
//! settings, and they do: an addressable WS2812 at full white draws more than
//! the rest of the board put together, so it is capped hard at 24/255, while the
//! XIAO's built-in RGB is resistor-limited and draws nothing like it. Sharing
//! one brightness meant the external LED's power budget dimmed the internal one
//! — and on a production board with no WS2812 fitted, the internal one is the
//! *only* indicator.
//!
//! So [`RgbTarget::show`] takes the **logical, unscaled colour**, and every
//! implementation applies its own brightness policy internally. A light knows
//! its own settings; nothing above it can spend another light's budget.

use super::Indicator;
use crate::status::{DeviceStatus, Glow, PHASE_STEPS, Rgb, TEST_MODE_COLOR};

/// One RGB light.
///
/// The colour is **not** pre-scaled. Brightness, gamma, channel order and wire
/// format all belong to the implementation, because all four are properties of
/// the part rather than of what the device is doing.
#[allow(async_fn_in_trait)]
pub trait RgbTarget {
    /// Display a colour. Called once per refresh.
    ///
    /// `glow` says whether the colour is part of a brief flash or stays lit, so
    /// a light can afford to be bright for one and frugal for the other.
    async fn show(&mut self, colour: Rgb, glow: Glow);

    /// Blank this light and leave it blanked.
    async fn off(&mut self);

    /// How often this light wants a frame, in hertz.
    ///
    /// Should be [`FRAMES_PER_SECOND`](crate::status::FRAMES_PER_SECOND), which
    /// the animations are timed against.
    fn refresh_hz(&self) -> u32;
}

/// Drives two lights as one.
///
/// Composed rather than special-cased, so a board with one light, two, or none
/// is the same application code with a different type. Monomorphised and
/// zero-cost — there is no allocator here and no trait object.
///
/// The refresh rate is the **faster** of the two, so pairing a slow light with a
/// quick one cannot starve the quick one's animation.
pub struct Fanout<A, B> {
    first: A,
    second: B,
}

impl<A: RgbTarget, B: RgbTarget> Fanout<A, B> {
    /// Drive both lights from one status.
    pub const fn new(first: A, second: B) -> Self {
        Self { first, second }
    }
}

impl<A: RgbTarget, B: RgbTarget> RgbTarget for Fanout<A, B> {
    async fn show(&mut self, colour: Rgb, glow: Glow) {
        self.first.show(colour, glow).await;
        self.second.show(colour, glow).await;
    }

    async fn off(&mut self) {
        self.first.off().await;
        self.second.off().await;
    }

    fn refresh_hz(&self) -> u32 {
        let (first, second) = (self.first.refresh_hz(), self.second.refresh_hz());
        if first > second { first } else { second }
    }
}

/// Turns statuses into colours and pushes them at a light.
///
/// This is the whole of the status→colour policy, and it lives here rather than
/// in a board crate for one reason: **it is where the bugs are.** The colour
/// model in [`crate::status`] is heavily unit-tested, but the animation phase
/// and the test-mode overlay used to sit three layers down in a PWM driver where
/// no host test could reach them — and that is precisely the shape of the defect
/// recorded in `ISSUES.md` §6, where the tested component was innocent and the
/// untested one below it was at fault.
pub struct Lights<L> {
    light: L,
    phase: u16,
    test_mode: bool,
}

impl<L: RgbTarget> Lights<L> {
    /// Drive `light`, optionally with the test-mode overlay.
    pub const fn new(light: L, test_mode: bool) -> Self {
        Self {
            light,
            phase: 0,
            test_mode,
        }
    }

    /// The colour for a status at the current animation phase.
    ///
    /// **Test mode is an overlay, not a state**: one magenta frame in every
    /// eight, with the other seven showing the real status. It used to force
    /// every non-measuring state to solid magenta, which made a mocked board
    /// unmistakable and erased the difference between *advertising* and
    /// *connected* — the two states you most need to tell apart when a link is
    /// flapping. An instrument that hides the variable under test is worse than
    /// no instrument.
    fn colour_for(&self, status: DeviceStatus) -> Rgb {
        if self.test_mode && self.phase.is_multiple_of(8) {
            TEST_MODE_COLOR
        } else {
            status.color(self.phase)
        }
    }
}

impl<L: RgbTarget> Indicator for Lights<L> {
    async fn show(&mut self, status: DeviceStatus) {
        let colour = self.colour_for(status);
        self.phase = self.phase.wrapping_add(1) % PHASE_STEPS;
        self.light.show(colour, status.glow()).await;
    }

    async fn off(&mut self) {
        self.light.off().await;
    }

    fn refresh_hz(&self) -> u32 {
        self.light.refresh_hz()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A light that records the colours it was handed, unscaled.
    #[derive(Default)]
    struct SpyLight {
        shown: Vec<Rgb>,
        glows: Vec<Glow>,
        blanked: usize,
        refresh_hz: u32,
    }

    impl SpyLight {
        fn at(refresh_hz: u32) -> Self {
            Self {
                refresh_hz,
                ..Default::default()
            }
        }
    }

    impl RgbTarget for SpyLight {
        async fn show(&mut self, colour: Rgb, glow: Glow) {
            self.shown.push(colour);
            self.glows.push(glow);
        }

        async fn off(&mut self) {
            self.blanked += 1;
        }

        fn refresh_hz(&self) -> u32 {
            self.refresh_hz
        }
    }

    /// A light that dims everything it is given, standing in for the WS2812's
    /// current cap.
    struct DimmingLight {
        brightness: u8,
        shown: Vec<Rgb>,
    }

    impl RgbTarget for DimmingLight {
        async fn show(&mut self, colour: Rgb, _glow: Glow) {
            self.shown.push(colour.scaled(self.brightness));
        }

        async fn off(&mut self) {}

        fn refresh_hz(&self) -> u32 {
            30
        }
    }

    #[test]
    fn every_light_gets_the_same_logical_colour() {
        pollster::block_on(async {
            let mut fanout = Fanout::new(SpyLight::at(30), SpyLight::at(30));
            fanout.show(Rgb::new(10, 20, 30), Glow::Steady).await;
            assert_eq!(fanout.first.shown, [Rgb::new(10, 20, 30)]);
            assert_eq!(fanout.second.shown, [Rgb::new(10, 20, 30)]);
        });
    }

    /// The point of the whole refactor: one light's brightness cap must not
    /// reach the other. Before this, both lights shared a single scaling step,
    /// so the external LED's ~2 mA current budget dimmed the onboard RGB — which
    /// on a production board with no WS2812 fitted is the only indicator there is.
    #[test]
    fn one_lights_brightness_cap_does_not_dim_the_other() {
        pollster::block_on(async {
            let dim = DimmingLight {
                brightness: 24,
                shown: Vec::new(),
            };
            let mut fanout = Fanout::new(dim, SpyLight::at(30));
            fanout.show(Rgb::new(255, 255, 255), Glow::Flash).await;

            assert_eq!(fanout.first.shown, [Rgb::new(24, 24, 24)], "capped light");
            assert_eq!(
                fanout.second.shown,
                [Rgb::new(255, 255, 255)],
                "the other light must be untouched by its neighbour's budget"
            );
        });
    }

    #[test]
    fn blanking_reaches_every_light() {
        pollster::block_on(async {
            let mut fanout = Fanout::new(SpyLight::at(30), SpyLight::at(30));
            fanout.off().await;
            assert_eq!(fanout.first.blanked, 1);
            assert_eq!(fanout.second.blanked, 1);
        });
    }

    /// The faster light sets the pace, or its animation steps.
    #[test]
    fn a_fanout_refreshes_as_fast_as_its_quickest_light() {
        let fanout = Fanout::new(SpyLight::at(10), SpyLight::at(60));
        assert_eq!(fanout.refresh_hz(), 60);
        let swapped = Fanout::new(SpyLight::at(60), SpyLight::at(10));
        assert_eq!(swapped.refresh_hz(), 60);
    }

    #[test]
    fn a_production_build_never_shows_the_test_mode_colour() {
        pollster::block_on(async {
            let mut lights = Lights::new(SpyLight::at(30), false);
            for _ in 0..PHASE_STEPS {
                lights.show(DeviceStatus::Connected).await;
            }
            assert!(
                !lights.light.shown.contains(&TEST_MODE_COLOR),
                "magenta leaked into a production build"
            );
        });
    }

    /// One frame in eight is magenta; the other seven show the real state. A
    /// mocked board is unmistakable *and* still distinguishes advertising from
    /// connected, which is what the old always-magenta behaviour destroyed.
    #[test]
    fn test_mode_is_an_overlay_rather_than_a_state() {
        pollster::block_on(async {
            let mut lights = Lights::new(SpyLight::at(30), true);
            for _ in 0..PHASE_STEPS {
                lights.show(DeviceStatus::Advertising).await;
            }
            let magenta = lights
                .light
                .shown
                .iter()
                .filter(|colour| **colour == TEST_MODE_COLOR)
                .count();
            assert_eq!(magenta, PHASE_STEPS as usize / 8);
            assert!(
                magenta < lights.light.shown.len(),
                "the real state must still be visible"
            );
        });
    }

    /// The light cannot tell a flash from a run by its colour, so it has to be
    /// told; getting this backwards costs either visibility or battery.
    #[test]
    fn a_light_is_told_whether_the_status_flashes_or_stays_lit() {
        pollster::block_on(async {
            let mut lights = Lights::new(SpyLight::at(30), false);
            lights.show(DeviceStatus::Connected).await;
            lights.show(DeviceStatus::Measuring { load_kg: 5.0 }).await;
            assert_eq!(lights.light.glows, [Glow::Flash, Glow::Steady]);
        });
    }

    /// The animation has to advance, or a flashing state sits at one colour.
    #[test]
    fn the_phase_advances_and_wraps_without_panicking() {
        pollster::block_on(async {
            let mut lights = Lights::new(SpyLight::at(30), false);
            for _ in 0..(PHASE_STEPS as usize * 3) {
                lights.show(DeviceStatus::Advertising).await;
            }
            assert_eq!(lights.phase, 0, "phase must wrap cleanly");
            let distinct = {
                let mut seen = lights.light.shown.clone();
                seen.sort_by_key(|c| (c.r, c.g, c.b));
                seen.dedup();
                seen.len()
            };
            assert!(distinct > 1, "a flash must actually go dark");
        });
    }
}
