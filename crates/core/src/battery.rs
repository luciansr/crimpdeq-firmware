//! Battery voltage conversion.

/// Convert a measured ADC voltage (millivolts) to the battery voltage
/// (millivolts) through the on-board resistor divider.
///
/// The divider is `R1 = 33 kΩ`, `R2 = 10 kΩ`, so
/// `V_battery = V_adc * (R1 + R2) / R2 = V_adc * 43 / 10`.
pub fn battery_mv_from_adc(adc_mv: u32) -> u32 {
    adc_mv * 43 / 10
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

/// Decides when to warn that the battery is empty.
///
/// Separate from the reading itself because the decision is the part with rules:
/// warn once per genuine discharge, ignore the noise of a sagging pack, and never
/// warn on an implausible reading from a floating ADC input on a bench board.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LowBatteryMonitor {
    warned: bool,
}

/// The smallest reading treated as a real battery rather than a floating input.
///
/// An unpopulated divider reads near zero and would otherwise trip the warning
/// on every boot of a USB-powered bench board — which is most of them.
pub const IMPLAUSIBLE_BELOW_MV: u32 = 2000;

impl LowBatteryMonitor {
    /// A monitor that has not warned yet.
    pub const fn new() -> Self {
        Self { warned: false }
    }

    /// Whether a warning should be sent for this reading.
    ///
    /// Returns `true` exactly once per discharge: the pack has to recover past
    /// the threshold plus [`LOW_BATTERY_HYSTERESIS_MV`] — a charge, in practice —
    /// before another warning can fire.
    pub fn update(&mut self, battery_mv: u32) -> bool {
        if battery_mv >= LOW_BATTERY_MV + LOW_BATTERY_HYSTERESIS_MV {
            self.warned = false;
            return false;
        }
        if !(IMPLAUSIBLE_BELOW_MV..LOW_BATTERY_MV).contains(&battery_mv) || self.warned {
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

    #[test]
    fn an_empty_pack_warns_once() {
        let mut monitor = LowBatteryMonitor::new();
        assert!(monitor.update(3250), "should warn when first seen empty");
        assert!(monitor.has_warned());
        for _ in 0..10 {
            assert!(!monitor.update(3200), "must not warn repeatedly");
        }
    }

    /// The radio's transmit bursts sag a loaded pack and it springs back between
    /// them. Without hysteresis that flapping emits a warning every cycle, which
    /// is worse than not warning at all — an app would show it constantly.
    #[test]
    fn a_sagging_pack_does_not_re_warn_on_every_dip() {
        let mut monitor = LowBatteryMonitor::new();
        assert!(monitor.update(3250));
        for _ in 0..5 {
            assert!(!monitor.update(3350), "recovered, but not past hysteresis");
            assert!(!monitor.update(3250), "sagged again");
        }
    }

    #[test]
    fn a_recharged_pack_can_warn_again() {
        let mut monitor = LowBatteryMonitor::new();
        assert!(monitor.update(3250));
        assert!(!monitor.update(4100), "charging does not warn");
        assert!(!monitor.has_warned(), "recovery clears the latch");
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

    #[test]
    fn divider_scales_by_4_point_3() {
        assert_eq!(battery_mv_from_adc(1000), 4300);
        assert_eq!(battery_mv_from_adc(0), 0);
        // 977 mV at the ADC -> ~4.2 V battery.
        assert_eq!(battery_mv_from_adc(977), 4201);
    }
}
