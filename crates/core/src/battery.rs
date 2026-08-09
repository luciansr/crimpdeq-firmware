//! When to warn that the battery is empty, and the arithmetic to read one.
//!
//! # What is here and what is not
//!
//! This module used to hold two *named boards'* conversions —
//! `xiao_nrf52840_battery_mv` and an ESP32-C3 divider — which is the same
//! breach the load-cell drivers had one layer up: a hardware-agnostic crate
//! that knew which hardware it was talking about.
//!
//! The straightforward fix, moving each into its board crate, would have cost
//! both their tests: a board crate is `no_std`, builds for `thumbv7em`, and
//! cannot run on the host at all. So the *arithmetic* stayed and the *identity*
//! left. What is below describes a resistor divider and a ratiometric ADC in
//! general; the reference voltage, the count range and the divider ratio are
//! numbers a board passes in and names for itself.
//!
//! Which is arguably where the line always was. A divider is not a board any
//! more than I2C is — see `sensor/hx711.rs` for the same argument about a
//! protocol.

/// Battery millivolts from a ratiometric ADC reading in counts, through a
/// divider named by **its two resistors**.
///
/// `raw` counts out of `full_scale_counts` span `full_scale_mv` at the ADC
/// input, which sits at the midpoint of a `high_ohms` over `low_ohms` pair. The
/// pack is `V_adc * (high + low) / low`, and evaluating the whole thing as one
/// `u64` expression means the result is rounded once rather than at every step.
///
/// # Why the resistors and not a ratio
///
/// This used to take a single `u32` `divider_ratio`, and that signature was the
/// bug. The XIAO nRF52840's divider is 1 MΩ over 510 kΩ — a ratio of
/// **1510/510 = 2.96078**, which no integer can express. It was passed as `3`,
/// which over-reports every reading by **1.32%**: a 4200 mV pack read 4256 mV,
/// and the low-battery cutoff fired at a true 3257 mV rather than the 3300 mV
/// [`LOW_BATTERY_MV`] promises. Taking the resistors makes that unrepresentable
/// — a divider is described by what is soldered to it, and a rounded ratio is a
/// lossy encoding of that.
///
/// Rounds to nearest rather than truncating, and treats a negative count as
/// zero: a converter can read slightly below its own zero, and that is not a
/// negative battery.
///
/// The XIAO nRF52840 passes `(raw, 4096, 3600, 1_000_000, 510_000)` — a 12-bit
/// SAADC against the 0.6 V internal reference at 1/6 gain. Note **4096**, not
/// 4095: the SAADC maps a full-scale input to `2^RESOLUTION` and saturates at
/// 4095, so 4095 is the largest representable count, not the span. Those five
/// numbers live in that board's crate.
pub fn battery_mv_from_divided_counts(
    raw: i16,
    full_scale_counts: u32,
    full_scale_mv: u32,
    high_ohms: u32,
    low_ohms: u32,
) -> u32 {
    let low = low_ohms.max(1) as u64;
    let counts = full_scale_counts.max(1) as u64;
    let raw = raw.max(0) as u64;

    // Worst case for the shipped numbers is 4095 * 3600 * 1_510_000 ~= 2.2e13,
    // four million times short of `u64::MAX`. The saturating cast at the end is
    // for the clamped-denominator cases below, which produce nonsense on
    // purpose — nonsense is visible in a log where a panic is not.
    let numerator = raw * full_scale_mv as u64 * (high_ohms as u64 + low);
    let denominator = counts * low;
    ((numerator + denominator / 2) / denominator).min(u32::MAX as u64) as u32
}

/// Battery millivolts from a divider output already expressed in millivolts.
///
/// For a converter whose HAL hands back a calibrated voltage rather than raw
/// counts. `V_battery = V_adc * (high + low) / low`, the ordinary unloaded
/// divider equation — a 33 kΩ over 10 kΩ pair scales by 4.3. Rounds to nearest,
/// for the same reason [`battery_mv_from_divided_counts`] does.
///
/// No board on this branch has one; it is kept because it is the other half of
/// the same arithmetic, it is tested, and a second controller that measures its
/// pack this way should not have to rediscover it.
pub fn battery_mv_through_divider(adc_mv: u32, high_ohms: u32, low_ohms: u32) -> u32 {
    let low = low_ohms.max(1) as u64;
    ((adc_mv as u64 * (high_ohms as u64 + low) + low / 2) / low).min(u32::MAX as u64) as u32
}

/// Battery voltage below which the pack is treated as empty, in millivolts.
///
/// A single-cell LiPo is essentially flat at 3.3 V and its discharge curve falls
/// off a cliff below that, so continuing to measure risks a brownout mid-pull —
/// which corrupts a session rather than merely ending it. The Tindeq API says the
/// device emits response `0x04` and then powers itself off.
pub const LOW_BATTERY_MV: u32 = 3300;

/// Millivolts of recovery needed before a warning can fire again.
///
/// A loaded pack sags under the radio's transmit bursts and springs back between
/// them, so a bare threshold would flap across it and emit a warning every time.
pub const LOW_BATTERY_HYSTERESIS_MV: u32 = 150;

/// The smallest reading treated as a real battery rather than a floating input.
///
/// An unpopulated divider reads near zero and would otherwise trip the warning
/// on every boot of a USB-powered bench board — which is most of them.
pub const IMPLAUSIBLE_BELOW_MV: u32 = 2000;

/// Voltage reported in place of an implausible reading, in millivolts.
///
/// A board with no pack fitted has a floating divider input, and whatever it
/// happens to read gets reported to the app as the battery level. Apps treat that
/// as a flat battery — some show a dead-battery indicator, some refuse to start a
/// measurement at all — so a bench board looks broken for a reason that has
/// nothing to do with the firmware under test.
///
/// 4100 mV is a healthy single-cell LiPo, comfortably clear of every threshold an
/// app might gate on, without claiming a suspiciously perfect 4200 mV.
pub const NOMINAL_BATTERY_MV: u32 = 4100;

/// The voltage a test-mode build should report for a raw reading.
///
/// Only substitutes when the reading is implausible — below
/// [`IMPLAUSIBLE_BELOW_MV`], which is a floating input rather than a cell. A
/// test-mode board with a real pack attached still reports the real pack, so the
/// battery path stays exercisable.
pub fn reported_battery_mv(raw_mv: u32) -> u32 {
    if raw_mv < IMPLAUSIBLE_BELOW_MV {
        NOMINAL_BATTERY_MV
    } else {
        raw_mv
    }
}

/// Consecutive low readings required before the warning fires.
///
/// The warning is not advisory: the firmware powers the device down behind it,
/// into a deep sleep with no wake source, so only a power cycle brings the board
/// back. Acting on a single sample makes that irreversible step hostage to one
/// ADC excursion — and on a board with no pack fitted the divider input *floats*,
/// so it drifts through the plausible range on its own. Being above
/// [`IMPLAUSIBLE_BELOW_MV`] is therefore not evidence of a battery.
///
/// A discharging cell stays low across successive reads; a floating pin does not.
/// Three of them, at the battery task's 45 s cadence, is a little over two minutes
/// of sustained low voltage — far too long to be noise, and far shorter than the
/// time a real pack takes to fall from 3.3 V to a brownout.
pub const CONFIRMATIONS_BEFORE_WARNING: u8 = 3;

/// Decides when to warn that the battery is empty.
///
/// Separate from the reading itself because the decision is the part with rules:
/// warn once per genuine discharge, ignore the noise of a sagging pack, never
/// warn on an implausible reading from a floating ADC input on a bench board, and
/// never act on a single reading at all.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LowBatteryMonitor {
    warned: bool,
    consecutive_low: u8,
}

impl LowBatteryMonitor {
    /// A monitor that has not warned yet.
    pub const fn new() -> Self {
        Self {
            warned: false,
            consecutive_low: 0,
        }
    }

    /// Whether a warning should be sent for this reading.
    ///
    /// Returns `true` exactly once per discharge, and only after
    /// [`CONFIRMATIONS_BEFORE_WARNING`] consecutive low readings. The pack has to
    /// recover past the threshold plus [`LOW_BATTERY_HYSTERESIS_MV`] — a charge,
    /// in practice — before another warning can fire.
    pub fn update(&mut self, battery_mv: u32) -> bool {
        if battery_mv >= LOW_BATTERY_MV + LOW_BATTERY_HYSTERESIS_MV {
            self.warned = false;
            self.consecutive_low = 0;
            return false;
        }
        if !(IMPLAUSIBLE_BELOW_MV..LOW_BATTERY_MV).contains(&battery_mv) {
            // Either a healthy pack inside the hysteresis band or a reading no
            // battery could produce. Both break the run of low readings, so a
            // floating input has to drift low and *stay* there to count.
            self.consecutive_low = 0;
            return false;
        }
        if self.warned {
            return false;
        }
        self.consecutive_low = self.consecutive_low.saturating_add(1);
        if self.consecutive_low < CONFIRMATIONS_BEFORE_WARNING {
            return false;
        }
        self.warned = true;
        true
    }

    /// Whether a warning has already been sent for the current discharge.
    pub const fn has_warned(&self) -> bool {
        self.warned
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_healthy_pack_never_warns() {
        let mut monitor = LowBatteryMonitor::new();
        for millivolts in [4200, 4000, 3800, 3600, 3450] {
            assert!(!monitor.update(millivolts), "warned at {millivolts} mV");
        }
    }

    /// Drive the monitor to the brink of warning without tipping it over.
    fn confirm_all_but_one(monitor: &mut LowBatteryMonitor, millivolts: u32) {
        for _ in 1..CONFIRMATIONS_BEFORE_WARNING {
            assert!(
                !monitor.update(millivolts),
                "warned before {CONFIRMATIONS_BEFORE_WARNING} confirmations"
            );
        }
    }

    #[test]
    fn an_empty_pack_warns_once() {
        let mut monitor = LowBatteryMonitor::new();
        confirm_all_but_one(&mut monitor, 3250);
        assert!(monitor.update(3250), "should warn once confirmed empty");
        assert!(monitor.has_warned());
        for _ in 0..10 {
            assert!(!monitor.update(3200), "must not warn repeatedly");
        }
    }

    /// The regression that powered a bench board off within a minute of boot and
    /// left it unreachable until it was physically unplugged.
    ///
    /// The warning is followed by `rtc.sleep_deep(&[])` — no wake source — so a
    /// false positive is not a spurious notification, it is a device that has
    /// gone away. With no pack fitted the divider input floats and wanders, and
    /// wandering *through* the plausible band is not evidence of a battery.
    #[test]
    fn one_low_reading_is_never_enough_to_power_the_device_off() {
        let mut monitor = LowBatteryMonitor::new();
        assert!(!monitor.update(2400), "a lone low reading must not warn");
        assert!(!monitor.has_warned());
    }

    #[test]
    fn a_floating_input_wandering_through_the_plausible_band_does_not_warn() {
        let mut monitor = LowBatteryMonitor::new();
        // Alternating: never three low readings in a row.
        for _ in 0..20 {
            assert!(!monitor.update(2400), "drifted into the band");
            assert!(!monitor.update(1200), "drifted back out");
        }
        assert!(!monitor.has_warned());
    }

    /// A run of low readings broken by any non-low one starts over. Without
    /// resetting the count, a floating pin that dips low often enough would
    /// eventually accumulate its way to a shutdown.
    #[test]
    fn the_confirmation_run_restarts_after_any_healthy_reading() {
        let mut monitor = LowBatteryMonitor::new();
        confirm_all_but_one(&mut monitor, 3250);
        assert!(!monitor.update(4100), "a healthy reading breaks the run");
        confirm_all_but_one(&mut monitor, 3250);
        assert!(
            !monitor.has_warned(),
            "the run restarted, so still no warning"
        );
        assert!(monitor.update(3250), "a full fresh run does warn");
    }

    /// A pack really does keep falling, so the feature still has to fire.
    #[test]
    fn a_genuinely_discharging_pack_still_warns() {
        let mut monitor = LowBatteryMonitor::new();
        let mut warnings = 0;
        for millivolts in [3290, 3270, 3250, 3230, 3210, 3190] {
            if monitor.update(millivolts) {
                warnings += 1;
            }
        }
        assert_eq!(warnings, 1, "exactly one warning across a real discharge");
    }

    /// The radio's transmit bursts sag a loaded pack and it springs back between
    /// them. Without hysteresis that flapping emits a warning every cycle, which
    /// is worse than not warning at all — an app would show it constantly.
    #[test]
    fn a_sagging_pack_does_not_re_warn_on_every_dip() {
        let mut monitor = LowBatteryMonitor::new();
        confirm_all_but_one(&mut monitor, 3250);
        assert!(monitor.update(3250));
        for _ in 0..5 {
            assert!(!monitor.update(3350), "recovered, but not past hysteresis");
            assert!(!monitor.update(3250), "sagged again");
        }
    }

    #[test]
    fn a_recharged_pack_can_warn_again() {
        let mut monitor = LowBatteryMonitor::new();
        confirm_all_but_one(&mut monitor, 3250);
        assert!(monitor.update(3250));
        assert!(!monitor.update(4100), "charging does not warn");
        assert!(!monitor.has_warned(), "recovery clears the latch");
        confirm_all_but_one(&mut monitor, 3250);
        assert!(monitor.update(3250), "a second discharge warns again");
    }

    /// Most development boards have no battery at all: the divider input floats
    /// and reads near zero. Warning there would make the feature noise.
    #[test]
    fn an_unpopulated_divider_does_not_warn() {
        let mut monitor = LowBatteryMonitor::new();
        for millivolts in [0, 500, 1400, 1943] {
            assert!(!monitor.update(millivolts), "warned at {millivolts} mV");
        }
        assert!(!monitor.has_warned());
    }

    /// A floating divider reported ~1492 mV on the bench board, which apps read as
    /// a flat battery — and at least one then declines to measure, so the device
    /// looks broken for a reason unrelated to anything under test.
    #[test]
    fn an_implausible_reading_is_reported_as_a_healthy_pack() {
        for millivolts in [0, 800, 1492, 1999] {
            assert_eq!(reported_battery_mv(millivolts), NOMINAL_BATTERY_MV);
        }
    }

    #[test]
    fn a_real_pack_is_reported_as_measured() {
        for millivolts in [2000, 3250, 3700, 4200] {
            assert_eq!(reported_battery_mv(millivolts), millivolts);
        }
    }

    /// The substituted value must not itself trip the warning it exists to avoid,
    /// nor sit inside the hysteresis band where it would merely fail to clear a
    /// previous warning.
    const _: () = assert!(NOMINAL_BATTERY_MV >= LOW_BATTERY_MV + LOW_BATTERY_HYSTERESIS_MV);

    #[test]
    fn the_nominal_voltage_never_warns() {
        let mut monitor = LowBatteryMonitor::new();
        for _ in 0..10 {
            assert!(!monitor.update(NOMINAL_BATTERY_MV));
        }
    }

    /// A 33 kΩ over 10 kΩ divider scales by 4.3.
    #[test]
    fn a_resistor_divider_scales_by_its_own_ratio() {
        assert_eq!(battery_mv_through_divider(1000, 33_000, 10_000), 4300);
        assert_eq!(battery_mv_through_divider(0, 33_000, 10_000), 0);
        // 977 mV at the ADC -> ~4.2 V battery.
        assert_eq!(battery_mv_through_divider(977, 33_000, 10_000), 4201);
        // A 1:1 divider halves the pack, so the reading doubles.
        assert_eq!(battery_mv_through_divider(2000, 10_000, 10_000), 4000);
    }

    /// A zero denominator would be a divide-by-zero panic. It cannot happen
    /// with constants read off a schematic, which is exactly why it would go
    /// unnoticed until the one build that got it wrong panicked on the bench —
    /// and a panic in the battery task takes the whole device down.
    ///
    /// Everything clamps to 1 instead. The results are nonsense, and
    /// deliberately so: nonsense is visible in a log where a dead device is not.
    #[test]
    fn a_zero_denominator_does_not_divide_by_zero() {
        assert_eq!(battery_mv_through_divider(1000, 33_000, 0), 33_001_000);
        // Zero counts of full scale: the clamp leaves the divider maths intact.
        assert_eq!(
            battery_mv_from_divided_counts(100, 0, 3600, 1_000_000, 510_000),
            1_065_882
        );
        // A zero low-side resistor is not a divider at all, and must still not panic.
        assert_eq!(
            battery_mv_from_divided_counts(100, 4096, 3600, 1_000_000, 0),
            87_890_713
        );
    }

    /// Nonsense inputs must saturate rather than wrap. A wrapped `u32` lands
    /// somewhere plausible, which is the one outcome worse than an absurd number.
    #[test]
    fn an_absurd_divider_saturates_rather_than_wrapping() {
        assert_eq!(
            battery_mv_from_divided_counts(i16::MAX, 1, 3600, u32::MAX, 1),
            u32::MAX
        );
    }

    /// The numbers a XIAO nRF52840 passes in: a 12-bit SAADC against the 0.6 V
    /// internal reference at 1/6 gain (3.6 V full scale), through the module's
    /// built-in 1 MΩ over 510 kΩ divider.
    #[test]
    fn a_ratiometric_reading_scales_by_reference_and_divider() {
        let pack_mv = |raw| battery_mv_from_divided_counts(raw, 4096, 3600, 1_000_000, 510_000);

        assert_eq!(pack_mv(0), 0);
        // 3600 mV x 1510/510 x 4095/4096 — the largest count, not the span.
        assert_eq!(pack_mv(4095), 10_656);
        // A 4.2 V pack appears as 1418.5 mV at the input, which is 1614 counts.
        assert_eq!(pack_mv(1614), 4200);
    }

    /// The defect this signature exists to prevent, pinned so it cannot return.
    ///
    /// The divider was passed as the integer `3` because a `u32` cannot hold
    /// 1510/510 = 2.96078. Every reading came out 1.32% high: a full pack read
    /// 4256 mV, and the low-battery cutoff fired at a true 3257 mV instead of
    /// the 3300 mV [`LOW_BATTERY_MV`] documents. Nothing errored, because every
    /// value involved stayed entirely plausible.
    #[test]
    fn the_old_integer_ratio_over_reported_by_one_and_a_third_percent() {
        let pack_mv = |raw| battery_mv_from_divided_counts(raw, 4096, 3600, 1_000_000, 510_000);
        // What the removed `battery_mv_from_counts(raw, 4095, 3600, 3)` computed.
        let old_mv = |raw: u64| ((raw * 3600 * 3 + 2047) / 4095) as u32;

        assert_eq!(pack_mv(1614), 4200, "the pack really is at 4.2 V");
        assert_eq!(old_mv(1614), 4257, "and the integer ratio claimed 4257");

        // The error is systematic, so it is worst exactly where it matters: at
        // the threshold that powers the device off.
        let at_cutoff: i16 = 1268; // a pack sitting exactly on the 3300 mV cutoff
        assert_eq!(pack_mv(at_cutoff), LOW_BATTERY_MV);
        assert_eq!(
            old_mv(at_cutoff as u64),
            3344,
            "the old path called an empty pack healthy"
        );
    }

    /// A converter can read a little below its own zero. That is noise, not a
    /// battery with negative voltage, and it must not wrap when cast.
    #[test]
    fn a_negative_count_reads_as_zero_rather_than_wrapping() {
        assert_eq!(
            battery_mv_from_divided_counts(-1, 4096, 3600, 1_000_000, 510_000),
            0
        );
        assert_eq!(
            battery_mv_from_divided_counts(i16::MIN, 4096, 3600, 1_000_000, 510_000),
            0
        );
    }

    /// Rounding to nearest rather than truncating: a whole millivolt of bias on
    /// every reading would sit right on top of a 150 mV hysteresis band.
    #[test]
    fn counts_round_to_the_nearest_millivolt() {
        // 1 count of 4096 across 3600 mV x 1510/510 is 2.602 mV, so it rounds to 3.
        assert_eq!(
            battery_mv_from_divided_counts(1, 4096, 3600, 1_000_000, 510_000),
            3
        );
    }
}
