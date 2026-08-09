//! The ADC acquisition rate and the BLE report rate, resolved at compile time.
//!
//! These are **independent**. The ADC runs as fast as the selected sensor is
//! configured for; the firmware reports to the Tindeq API at whatever rate the
//! `report-rate-*` feature asks for, averaging the surplus samples away through
//! [`crimpdeq_core::resample::Decimator`].
//!
//! # The integer-ratio rule
//!
//! The report rate must divide the ADC rate **exactly**. Uniform averaging
//! windows mean every reported sample carries the same noise bandwidth and the
//! same effective filter; a fractional ratio would make consecutive samples
//! differ in both, which is worse than not offering the rate at all. Invalid
//! pairs are rejected below with a `compile_error!` naming the rates that do
//! work for the selected ADC rate.
//!
//! # Defaults
//!
//! `report-rate-native` — report at the ADC rate, ratio 1 — is the default, so
//! every build behaves exactly as it did before the resampler existed. The
//! default build (HX711) resolves to 80 Hz, which is what the real Tindeq
//! Progressor reports at and what its apps expect.
//!
//! # What is here and what is not
//!
//! This module resolves **which** rates a build runs at, from cargo features.
//! It is the only place both numbers are visible, so the cross-rate
//! `compile_error!` guards below live here too. The arithmetic they feed —
//! packet sizing, queue depth, the divisibility test — is
//! [`crimpdeq_core::rates`], where it is host-tested against every rate at once
//! rather than only the one being compiled.

use crimpdeq_core::rates;
pub use crimpdeq_core::rates::MAX_SAMPLES_PER_PACKET;

// ---------------------------------------------------------------------------
// ADC acquisition rate — determined by the selected sensor and its rate feature.
// ---------------------------------------------------------------------------

// Each definition excludes `test-mode`, so combining a real sensor with the mock
// surfaces `sensor.rs`'s explanatory error rather than a duplicate-definition one.

/// The HX711 is free-running at its nominal 80 SPS; the firmware polls it and
/// cannot change the rate, so this is fixed.
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub const ADC_RATE_HZ: u32 = 80;

// The NAU7802 and ADS1220 rates below are written as plain numbers rather than
// read off the driver's `Config`, because the driver is no longer this crate's
// to name — see [`crate::bus`]. The rate *feature* is a build configuration this
// crate declares, so resolving it here costs nothing; what would be lost is the
// guarantee that the number and the register value the driver writes agree.
// That guarantee moved rather than went away: the binary, which owns both, pins
// them together with a `const` assertion (`crates/firmware/src/sensor.rs`).

/// The NAU7802 runs at the rate its `nau-rate-*` feature selects (80 SPS default).
#[cfg(all(
    feature = "sensor-nau7802",
    feature = "nau-rate-320",
    not(feature = "test-mode")
))]
pub const ADC_RATE_HZ: u32 = 320;
#[cfg(all(
    feature = "sensor-nau7802",
    not(feature = "nau-rate-320"),
    not(feature = "test-mode")
))]
pub const ADC_RATE_HZ: u32 = 80;

/// The ADS1220 runs at the rate its `ads-rate-*` feature selects (90 SPS default).
#[cfg(all(
    feature = "sensor-ads1220",
    feature = "ads-rate-1000",
    not(feature = "test-mode")
))]
pub const ADC_RATE_HZ: u32 = 1000;
/// Turbo mode, not normal — the only rate here that is. See
/// `crimpdeq_core::sensor::ads1220::SampleRate` for why 350 SPS turbo is quieter
/// than the 330 SPS beside it.
#[cfg(all(
    feature = "sensor-ads1220",
    feature = "ads-rate-350",
    not(feature = "ads-rate-1000"),
    not(feature = "test-mode")
))]
pub const ADC_RATE_HZ: u32 = 350;
#[cfg(all(
    feature = "sensor-ads1220",
    feature = "ads-rate-330",
    not(any(feature = "ads-rate-350", feature = "ads-rate-1000")),
    not(feature = "test-mode")
))]
pub const ADC_RATE_HZ: u32 = 330;
#[cfg(all(
    feature = "sensor-ads1220",
    not(any(
        feature = "ads-rate-330",
        feature = "ads-rate-350",
        feature = "ads-rate-1000"
    )),
    not(feature = "test-mode")
))]
pub const ADC_RATE_HZ: u32 = 90;

/// The mock impersonates any acquisition rate, so test mode can exercise ratios
/// no real sensor here reaches.
#[cfg(all(feature = "test-mode", feature = "mock-rate-1000"))]
pub const ADC_RATE_HZ: u32 = 1000;
#[cfg(all(feature = "test-mode", feature = "mock-rate-350"))]
pub const ADC_RATE_HZ: u32 = 350;
#[cfg(all(feature = "test-mode", feature = "mock-rate-330"))]
pub const ADC_RATE_HZ: u32 = 330;
#[cfg(all(feature = "test-mode", feature = "mock-rate-320"))]
pub const ADC_RATE_HZ: u32 = 320;
#[cfg(all(feature = "test-mode", feature = "mock-rate-250"))]
pub const ADC_RATE_HZ: u32 = 250;
#[cfg(all(
    feature = "test-mode",
    not(any(
        feature = "mock-rate-250",
        feature = "mock-rate-320",
        feature = "mock-rate-330",
        feature = "mock-rate-350",
        feature = "mock-rate-1000"
    ))
))]
pub const ADC_RATE_HZ: u32 = 80;

// At most one mock rate.
#[cfg(any(
    all(feature = "mock-rate-80", feature = "mock-rate-250"),
    all(feature = "mock-rate-80", feature = "mock-rate-320"),
    all(feature = "mock-rate-80", feature = "mock-rate-1000"),
    all(feature = "mock-rate-250", feature = "mock-rate-320"),
    all(feature = "mock-rate-250", feature = "mock-rate-1000"),
    all(feature = "mock-rate-320", feature = "mock-rate-1000"),
    all(feature = "mock-rate-80", feature = "mock-rate-330"),
    all(feature = "mock-rate-250", feature = "mock-rate-330"),
    all(feature = "mock-rate-320", feature = "mock-rate-330"),
    all(feature = "mock-rate-330", feature = "mock-rate-1000"),
))]
compile_error!("Select at most one mock-rate-* feature");

#[cfg(all(
    not(feature = "test-mode"),
    any(
        feature = "mock-rate-80",
        feature = "mock-rate-250",
        feature = "mock-rate-320",
        feature = "mock-rate-330",
        feature = "mock-rate-1000"
    )
))]
compile_error!("mock-rate-* only applies to test-mode builds; enable the test-mode feature");

// ---------------------------------------------------------------------------
// Report rate — chosen independently of the ADC.
// ---------------------------------------------------------------------------

// The definitions cascade — each excludes the ones above it — so exactly one
// exists even when several features are set by mistake. That keeps the
// "select at most one" error below as the only thing reported, instead of
// burying it under a duplicate-definition error.

/// The rate weight measurements are notified to the client, in hertz.
#[cfg(feature = "report-rate-40")]
pub const REPORT_RATE_HZ: u32 = 40;
#[cfg(all(feature = "report-rate-80", not(feature = "report-rate-40")))]
pub const REPORT_RATE_HZ: u32 = 80;
#[cfg(all(
    feature = "report-rate-125",
    not(any(feature = "report-rate-40", feature = "report-rate-80"))
))]
pub const REPORT_RATE_HZ: u32 = 125;
#[cfg(all(
    feature = "report-rate-160",
    not(any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-125"
    ))
))]
pub const REPORT_RATE_HZ: u32 = 160;
#[cfg(all(
    feature = "report-rate-250",
    not(any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-125",
        feature = "report-rate-160"
    ))
))]
pub const REPORT_RATE_HZ: u32 = 250;
#[cfg(all(
    feature = "report-rate-320",
    not(any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-125",
        feature = "report-rate-160",
        feature = "report-rate-250"
    ))
))]
pub const REPORT_RATE_HZ: u32 = 320;
#[cfg(all(
    feature = "report-rate-500",
    not(any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-125",
        feature = "report-rate-160",
        feature = "report-rate-250",
        feature = "report-rate-320"
    ))
))]
pub const REPORT_RATE_HZ: u32 = 500;
#[cfg(all(
    feature = "report-rate-1000",
    not(any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-125",
        feature = "report-rate-160",
        feature = "report-rate-250",
        feature = "report-rate-320",
        feature = "report-rate-500"
    ))
))]
pub const REPORT_RATE_HZ: u32 = 1000;
/// Default: report at the ADC rate (ratio 1, no resampling).
#[cfg(not(any(
    feature = "report-rate-40",
    feature = "report-rate-80",
    feature = "report-rate-125",
    feature = "report-rate-160",
    feature = "report-rate-250",
    feature = "report-rate-320",
    feature = "report-rate-500",
    feature = "report-rate-1000",
)))]
pub const REPORT_RATE_HZ: u32 = ADC_RATE_HZ;

// At most one explicit report rate. `report-rate-native` is the absence of the
// others, so it may not be combined with them either.
#[cfg(any(
    all(feature = "report-rate-native", feature = "report-rate-40"),
    all(feature = "report-rate-native", feature = "report-rate-80"),
    all(feature = "report-rate-native", feature = "report-rate-125"),
    all(feature = "report-rate-native", feature = "report-rate-160"),
    all(feature = "report-rate-native", feature = "report-rate-250"),
    all(feature = "report-rate-native", feature = "report-rate-320"),
    all(feature = "report-rate-native", feature = "report-rate-500"),
    all(feature = "report-rate-native", feature = "report-rate-1000"),
    all(feature = "report-rate-40", feature = "report-rate-80"),
    all(feature = "report-rate-40", feature = "report-rate-125"),
    all(feature = "report-rate-40", feature = "report-rate-160"),
    all(feature = "report-rate-40", feature = "report-rate-250"),
    all(feature = "report-rate-40", feature = "report-rate-320"),
    all(feature = "report-rate-40", feature = "report-rate-500"),
    all(feature = "report-rate-40", feature = "report-rate-1000"),
    all(feature = "report-rate-80", feature = "report-rate-125"),
    all(feature = "report-rate-80", feature = "report-rate-160"),
    all(feature = "report-rate-80", feature = "report-rate-250"),
    all(feature = "report-rate-80", feature = "report-rate-320"),
    all(feature = "report-rate-80", feature = "report-rate-500"),
    all(feature = "report-rate-80", feature = "report-rate-1000"),
    all(feature = "report-rate-125", feature = "report-rate-160"),
    all(feature = "report-rate-125", feature = "report-rate-250"),
    all(feature = "report-rate-125", feature = "report-rate-320"),
    all(feature = "report-rate-125", feature = "report-rate-500"),
    all(feature = "report-rate-125", feature = "report-rate-1000"),
    all(feature = "report-rate-160", feature = "report-rate-250"),
    all(feature = "report-rate-160", feature = "report-rate-320"),
    all(feature = "report-rate-160", feature = "report-rate-500"),
    all(feature = "report-rate-160", feature = "report-rate-1000"),
    all(feature = "report-rate-250", feature = "report-rate-320"),
    all(feature = "report-rate-250", feature = "report-rate-500"),
    all(feature = "report-rate-250", feature = "report-rate-1000"),
    all(feature = "report-rate-320", feature = "report-rate-500"),
    all(feature = "report-rate-320", feature = "report-rate-1000"),
    all(feature = "report-rate-500", feature = "report-rate-1000"),
))]
compile_error!("Select at most one report-rate-* feature");

// ---------------------------------------------------------------------------
// The integer-ratio rule, with a message naming the rates that do work.
// ---------------------------------------------------------------------------

// One guard per ADC rate, listing the report rates that do *not* divide it.
// `cfg` predicates cannot contain macro calls, so the rate sets are written out
// longhand; the `const _` assertion at the end of this section is the backstop
// that catches anything these miss.

// --- 80 Hz ADC (HX711, NAU7802 at 80 SPS, mock at 80 SPS): 80 and 40 divide ---
#[cfg(all(
    any(
        feature = "sensor-hx711",
        all(feature = "sensor-nau7802", not(feature = "nau-rate-320")),
        all(
            feature = "test-mode",
            not(any(
                feature = "mock-rate-250",
                feature = "mock-rate-320",
                feature = "mock-rate-1000"
            ))
        ),
    ),
    any(
        feature = "report-rate-125",
        feature = "report-rate-160",
        feature = "report-rate-250",
        feature = "report-rate-320",
        feature = "report-rate-500",
        feature = "report-rate-1000",
    ),
))]
compile_error!(
    "80 Hz ADC: the report rate must divide 80 exactly. Valid features are \
     report-rate-native (80 Hz), report-rate-80 and report-rate-40."
);

// --- 90 Hz ADC (ADS1220 at 90 SPS, the default ADS rate): nothing divides ---
//
// The `not(any(...))` must name *every* other ADS rate, or this fires alongside
// that rate's own guard and reports an ADC rate the build is not using. Two
// compile errors where one is wrong is worse than one, because the wrong one
// names a rate nobody selected.
#[cfg(all(
    feature = "sensor-ads1220",
    not(any(
        feature = "ads-rate-330",
        feature = "ads-rate-350",
        feature = "ads-rate-1000"
    )),
    any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-125",
        feature = "report-rate-160",
        feature = "report-rate-250",
        feature = "report-rate-320",
        feature = "report-rate-500",
        feature = "report-rate-1000",
    ),
))]
compile_error!(
    "90 Hz ADC: no offered report rate divides 90 exactly (80 Hz would be 1.125). \
     Use report-rate-native to report at 90 Hz, or select ads-rate-1000, which \
     supports report-rate-1000 / 500 / 250 / 125 / 40."
);

// --- 330 Hz ADC (ADS1220 at 330 SPS, or the mock impersonating it) ---
//
// Same shape as 90 Hz: 330 = 2 x 3 x 5 x 11, while every offered report rate is
// a power of two times 5 or 125, so none of them divides it. The nearest
// temptation is 320, which gives 1.03 - not a ratio, just a number that looks
// close enough to try.
#[cfg(all(
    any(
        all(feature = "sensor-ads1220", feature = "ads-rate-330"),
        feature = "mock-rate-330",
    ),
    any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-125",
        feature = "report-rate-160",
        feature = "report-rate-250",
        feature = "report-rate-320",
        feature = "report-rate-500",
        feature = "report-rate-1000",
    ),
))]
compile_error!(
    "330 Hz ADC: no offered report rate divides 330 exactly (320 Hz would be 1.03,      250 Hz would be 1.32). Use report-rate-native to report at 330 Hz, or select      ads-rate-1000, which supports report-rate-1000 / 500 / 250 / 125 / 40."
);

// --- 350 Hz ADC (ADS1220 in turbo mode, or the mock impersonating it) ---
//
// 350 = 2 x 5^2 x 7, while every offered report rate is a power of two times 5
// or 125, so none of them divides it. This is the shipped ADS1220 rate and it
// reports 1:1 by design — the turbo mode's whole point is a quieter sample at
// the rate the client actually receives, which averaging back down would spend.
#[cfg(all(
    any(
        all(feature = "sensor-ads1220", feature = "ads-rate-350"),
        feature = "mock-rate-350",
    ),
    any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-125",
        feature = "report-rate-160",
        feature = "report-rate-250",
        feature = "report-rate-320",
        feature = "report-rate-500",
        feature = "report-rate-1000",
    ),
))]
compile_error!(
    "350 Hz ADC: no offered report rate divides 350 exactly (320 Hz would be 1.09, \
     250 Hz would be 1.4, 125 Hz would be 2.8). Use report-rate-native to report at \
     350 Hz, which is what this configuration is for, or select ads-rate-1000, which \
     supports report-rate-1000 / 500 / 250 / 125 / 40."
);

// --- 250 Hz ADC (mock only): 250 and 125 divide ---
#[cfg(all(
    feature = "mock-rate-250",
    any(
        feature = "report-rate-40",
        feature = "report-rate-80",
        feature = "report-rate-160",
        feature = "report-rate-320",
        feature = "report-rate-500",
        feature = "report-rate-1000",
    ),
))]
compile_error!(
    "250 Hz ADC: the report rate must divide 250 exactly. Valid features are \
     report-rate-native (250 Hz), report-rate-250 and report-rate-125."
);

// --- 320 Hz ADC (NAU7802 at 320 SPS, mock at 320 SPS): 320/160/80/40 divide ---
#[cfg(all(
    any(
        all(feature = "sensor-nau7802", feature = "nau-rate-320"),
        feature = "mock-rate-320",
    ),
    any(
        feature = "report-rate-125",
        feature = "report-rate-250",
        feature = "report-rate-500",
        feature = "report-rate-1000",
    ),
))]
compile_error!(
    "320 Hz ADC: the report rate must divide 320 exactly. Valid features are \
     report-rate-native (320 Hz), report-rate-320, report-rate-160, \
     report-rate-80 and report-rate-40."
);

// --- 1000 Hz ADC (ADS1220 at 1000 SPS, mock at 1000 SPS) ---
// 1000/500/250/125/40 divide; 80, 160 and 320 do not.
#[cfg(all(
    any(
        all(feature = "sensor-ads1220", feature = "ads-rate-1000"),
        feature = "mock-rate-1000",
    ),
    any(
        feature = "report-rate-80",
        feature = "report-rate-160",
        feature = "report-rate-320",
    ),
))]
compile_error!(
    "1000 Hz ADC: the report rate must divide 1000 exactly — 80 Hz does not \
     (1000/80 = 12.5), nor do 160 or 320. Valid features are \
     report-rate-native (1000 Hz), report-rate-1000, report-rate-500, \
     report-rate-250, report-rate-125 and report-rate-40. For Tindeq-compatible \
     reporting from a 1000 Hz ADC, report-rate-250 is the closest usable rate."
);

/// Belt and braces: if a rate pair ever slips past the guards above — say a new
/// ADC rate is added without a matching message — the arithmetic still fails the
/// build rather than silently resampling to something fractional.
const _: () = assert!(
    rates::divides_exactly(ADC_RATE_HZ, REPORT_RATE_HZ),
    "the report rate must divide the ADC rate exactly (integer ratio only)"
);

/// The ADS1220's turbo configuration reports **1:1**, and says so positively.
///
/// The `compile_error!` above says which pairings are illegal, which is not the
/// same claim: it would still be satisfied by a future report rate that happened
/// to divide 350. Turbo mode exists to make the sample the client actually
/// receives quieter, and averaging it back down would spend exactly what was
/// paid for — so this configuration is 1:1 by intent, not by arithmetic
/// coincidence, and that intent belongs in the build.
#[cfg(any(
    all(feature = "sensor-ads1220", feature = "ads-rate-350"),
    feature = "mock-rate-350",
))]
const _: () = assert!(
    REPORT_RATE_HZ == ADC_RATE_HZ,
    "the 350 SPS turbo configuration must report 1:1, with no decimation"
);

// ---------------------------------------------------------------------------
// Derived quantities. The arithmetic is `crimpdeq_core::rates`; what is fixed
// here is only which rates it is applied to.
// ---------------------------------------------------------------------------

/// Input samples averaged into each reported sample.
pub const DECIMATION_RATIO: u32 = rates::decimation_ratio(ADC_RATE_HZ, REPORT_RATE_HZ);

/// Number of samples packed into each BLE weight-measurement notification.
pub const SAMPLES_PER_PACKET: usize = rates::samples_per_packet(REPORT_RATE_HZ);

/// Whether one report period is a whole number of microseconds.
pub const REPORT_PERIOD_IS_WHOLE_US: bool = rates::report_period_is_whole_us(REPORT_RATE_HZ);

/// Nominal notification rate, in packets per second, for startup logging.
pub const PACKETS_PER_SECOND: u32 = rates::packets_per_second(REPORT_RATE_HZ);

/// Depth of the data-point queue, in notifications.
pub const DATA_POINT_QUEUE_DEPTH: usize = rates::queue_depth(REPORT_RATE_HZ);

// The sizing rules themselves are pinned by host tests in `crimpdeq_core::rates`,
// which check every rate at once. These two are the part a test cannot reach:
// they hold for the configuration actually being compiled, so a rate pair that
// slipped past both the guards above and the core tests still fails here.
const _: () = assert!(SAMPLES_PER_PACKET <= MAX_SAMPLES_PER_PACKET);
const _: () = assert!(SAMPLES_PER_PACKET >= 1);
const _: () = assert!(DATA_POINT_QUEUE_DEPTH >= 8 && DATA_POINT_QUEUE_DEPTH <= 32);
