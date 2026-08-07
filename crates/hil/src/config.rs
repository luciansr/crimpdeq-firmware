//! The build configurations the harness knows how to flash and check.
//!
//! Each entry pairs the feature list that gets flashed with the numbers the
//! firmware should then resolve to. Restating them here rather than importing
//! them is the point: if `rates.rs` changes what a feature set means, the boot
//! log stops matching this table and a test fails, instead of both sides moving
//! together and staying silently consistent.

/// One flashable configuration and the behaviour expected of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BuildConfig {
    /// Name used on the command line, e.g. `CRIMPDEQ_HIL_CONFIG=decimate-4`.
    pub name: &'static str,
    /// Cargo features, passed after `--no-default-features`.
    pub features: &'static str,
    /// Acquisition rate the mock should impersonate, in hertz.
    pub adc_hz: u32,
    /// Rate weight measurements should be notified at, in hertz.
    pub report_hz: u32,
    /// Samples the firmware should pack into one notification.
    pub samples_per_packet: usize,
    /// Depth the measurement queue should resolve to, in packets.
    pub queue_depth: usize,
}

impl BuildConfig {
    /// Input samples averaged into each reported sample.
    pub const fn decimation(&self) -> u32 {
        self.adc_hz / self.report_hz
    }

    /// Nominal notifications per second.
    pub fn packets_per_second(&self) -> f64 {
        self.report_hz as f64 / self.samples_per_packet as f64
    }

    /// Wall-clock backlog the queue can absorb, in seconds.
    pub fn queue_seconds(&self) -> f64 {
        self.queue_depth as f64 / self.packets_per_second()
    }

    /// Nominal microseconds between reported samples.
    pub fn period_us(&self) -> f64 {
        1_000_000.0 / self.report_hz as f64
    }
}

/// Every configuration the suite can run against.
///
/// All are test-mode builds: the point is to exercise the software end of the
/// system with no load cell attached, so the ADC rate is whatever the mock is
/// told to impersonate.
pub const CONFIGS: &[BuildConfig] = &[
    // The shipped default shape: ratio 1, 80 Hz, exactly what a real Progressor
    // reports and what third-party apps are written against.
    BuildConfig {
        name: "default",
        features: "board-xiao-nrf52840,test-mode,status-led",
        adc_hz: 80,
        report_hz: 80,
        samples_per_packet: 5,
        queue_depth: 8,
    },
    // An ADS1220 at 330 SPS, reported natively. The only shipped rate whose
    // period is not a whole number of microseconds (1e6/330 = 3030.30...), so it
    // is the one configuration that exercises the decimator's rational timestamp
    // arithmetic rather than letting exact division hide a rounding bug. Ratio 1
    // by necessity: nothing on the report ladder divides 330.
    BuildConfig {
        name: "ads-330",
        features: "board-xiao-nrf52840,test-mode,mock-rate-330",
        adc_hz: 330,
        report_hz: 330,
        samples_per_packet: 20,
        queue_depth: 9,
    },
    // Decimation by a small even ratio, the common real case (NAU7802 at 320).
    BuildConfig {
        name: "decimate-2",
        features: "board-xiao-nrf52840,test-mode,mock-rate-320,report-rate-160",
        adc_hz: 320,
        report_hz: 160,
        samples_per_packet: 10,
        queue_depth: 8,
    },
    // The recommended pairing for a 1000 Hz ADC: 1000 -> 80 is rejected at build
    // time (ratio 12.5), so 250 is the closest Tindeq-shaped rate.
    BuildConfig {
        name: "decimate-4",
        features: "board-xiao-nrf52840,test-mode,mock-rate-1000,report-rate-250",
        adc_hz: 1000,
        report_hz: 250,
        samples_per_packet: 15,
        queue_depth: 9,
    },
    // The largest offered ratio. Averaging 25 samples per report is where an
    // accumulator overflow or a rounding bias would show up first.
    BuildConfig {
        name: "decimate-25",
        features: "board-xiao-nrf52840,test-mode,mock-rate-1000,report-rate-40",
        adc_hz: 1000,
        report_hz: 40,
        samples_per_packet: 2,
        queue_depth: 10,
    },
    // The stress case: maximum packet size, ~45 notifications a second, and the
    // deepest queue. This is the configuration most likely to drop packets.
    BuildConfig {
        name: "fast",
        features: "board-xiao-nrf52840,test-mode,mock-rate-1000",
        adc_hz: 1000,
        report_hz: 1000,
        samples_per_packet: 22,
        queue_depth: 23,
    },
];

/// Look a configuration up by name.
pub fn by_name(name: &str) -> Option<&'static BuildConfig> {
    CONFIGS.iter().find(|config| config.name == name)
}

/// Every configuration name, for error messages.
pub fn names() -> Vec<&'static str> {
    CONFIGS.iter().map(|config| config.name).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The table describes real builds, so the arithmetic in it has to hold.
    /// A typo here would otherwise assert the wrong thing against the device.
    #[test]
    fn every_configuration_is_internally_consistent() {
        for config in CONFIGS {
            assert_eq!(
                config.adc_hz % config.report_hz,
                0,
                "{}: the report rate must divide the ADC rate exactly",
                config.name
            );
            assert!(
                config.samples_per_packet >= 1 && config.samples_per_packet <= 22,
                "{}: {} samples per packet is outside the ATT-safe range",
                config.name,
                config.samples_per_packet
            );
            let seconds = config.queue_seconds();
            assert!(
                (0.4..=0.65).contains(&seconds),
                "{}: queue holds {:.0} ms, not the ~500 ms the depth targets",
                config.name,
                seconds * 1000.0
            );
        }
    }

    #[test]
    fn configuration_names_are_unique() {
        let mut seen = names();
        seen.sort_unstable();
        let count = seen.len();
        seen.dedup();
        assert_eq!(seen.len(), count, "duplicate configuration name");
    }
}
