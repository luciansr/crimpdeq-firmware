//! Battery voltage conversion.

/// Convert a measured ADC voltage (millivolts) to the battery voltage
/// (millivolts) through the on-board resistor divider.
///
/// The divider is `R1 = 33 kΩ`, `R2 = 10 kΩ`, so
/// `V_battery = V_adc * (R1 + R2) / R2 = V_adc * 43 / 10`.
pub fn battery_mv_from_adc(adc_mv: u32) -> u32 {
    adc_mv * 43 / 10
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn divider_scales_by_4_point_3() {
        assert_eq!(battery_mv_from_adc(1000), 4300);
        assert_eq!(battery_mv_from_adc(0), 0);
        // 977 mV at the ADC -> ~4.2 V battery.
        assert_eq!(battery_mv_from_adc(977), 4201);
    }
}
