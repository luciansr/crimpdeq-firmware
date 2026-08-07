//! Battery voltage conversion.

/// Convert a measured ADC voltage (millivolts) to the battery voltage
/// (millivolts) through the on-board resistor divider.
///
/// The divider is `R1 = 33 kΩ`, `R2 = 10 kΩ`, so
/// `V_battery = V_adc * (R1 + R2) / R2 = V_adc * 43 / 10`.
pub fn battery_mv_from_adc(adc_mv: u32) -> u32 {
    adc_mv * 43 / 10
}

/// Convert a 12-bit nRF52840 SAADC reading from the XIAO's built-in battery
/// divider to battery millivolts.
///
/// SAADC uses the 0.6 V internal reference at 1/6 gain (3.6 V full scale). The
/// XIAO divider is approximately 3:1 (1 MΩ over 510 kΩ), so the battery voltage
/// is `raw / 4095 * 3600 mV * 3`.
pub fn xiao_nrf52840_battery_mv(raw: i16) -> u32 {
    const SAADC_MAX: u64 = 4095;
    const SAADC_FULL_SCALE_MV: u64 = 3600;
    const DIVIDER_RATIO: u64 = 3;

    let raw = raw.max(0) as u64;
    ((raw * SAADC_FULL_SCALE_MV * DIVIDER_RATIO + SAADC_MAX / 2) / SAADC_MAX) as u32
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

    #[test]
    fn divider_scales_by_4_point_3() {
        assert_eq!(battery_mv_from_adc(1000), 4300);
        assert_eq!(battery_mv_from_adc(0), 0);
        // 977 mV at the ADC -> ~4.2 V battery.
        assert_eq!(battery_mv_from_adc(977), 4201);
    }

    #[test]
    fn xiao_nrf_saadc_scales_the_builtin_divider() {
        assert_eq!(xiao_nrf52840_battery_mv(0), 0);
        assert_eq!(xiao_nrf52840_battery_mv(-1), 0);
        assert_eq!(xiao_nrf52840_battery_mv(4095), 10_800);
        // A 4.2 V pack appears as 1.4 V at AIN7: about 1592 counts.
        assert!((xiao_nrf52840_battery_mv(1592) as i32 - 4200).abs() <= 2);
    }
}
