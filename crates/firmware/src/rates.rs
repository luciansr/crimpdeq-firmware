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

/// Largest number of samples that still fits one ATT notification.
///
/// A conservative 185-byte MTU (what iOS negotiates) leaves 182 bytes of ATT
/// payload; 22 samples at 8 bytes plus the 2-byte data-point header is 178, so
/// nothing has to be fragmented across L2CAP.
pub const MAX_SAMPLES_PER_PACKET: usize = 22;

/// Target notification rate, in packets per second.
///
/// Packing `report_rate / 16` samples keeps end-to-end latency near 62.5 ms
/// across the whole rate range while the radio still wakes only ~16 times a
/// second. Faster report rates therefore pack more per packet rather than
/// waking the radio more often — until the ATT limit above caps them.
const TARGET_PACKETS_PER_SECOND: u32 = 16;

// ---------------------------------------------------------------------------
// ADC acquisition rate — determined by the selected sensor and its rate feature.
// ---------------------------------------------------------------------------

// Each definition excludes `test-mode`, so combining a real sensor with the mock
// surfaces `sensor.rs`'s explanatory error rather than a duplicate-definition one.

/// The HX711 is free-running at its nominal 80 SPS; the firmware polls it and
/// cannot change the rate, so this is fixed.
#[cfg(all(feature = "sensor-hx711", not(feature = "test-mode")))]
pub const ADC_RATE_HZ: u32 = 80;

#[cfg(all(feature = "sensor-nau7802", not(feature = "test-mode")))]
pub const ADC_RATE_HZ: u32 = crate::sensor::NAU_CONFIG.rate.samples_per_second();

#[cfg(all(feature = "sensor-ads1220", not(feature = "test-mode")))]
pub const ADC_RATE_HZ: u32 = crate::sensor::ADS_CONFIG.rate.samples_per_second();

/// The mock impersonates any acquisition rate, so test mode can exercise ratios
/// no real sensor here reaches.
#[cfg(all(feature = "test-mode", feature = "mock-rate-1000"))]
pub const ADC_RATE_HZ: u32 = 1000;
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
#[cfg(all(
    feature = "sensor-ads1220",
    not(any(feature = "ads-rate-330", feature = "ads-rate-1000")),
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
    ADC_RATE_HZ.is_multiple_of(REPORT_RATE_HZ),
    "the report rate must divide the ADC rate exactly (integer ratio only)"
);

// ---------------------------------------------------------------------------
// Derived quantities.
// ---------------------------------------------------------------------------

/// Input samples averaged into each reported sample.
pub const DECIMATION_RATIO: u32 = ADC_RATE_HZ / REPORT_RATE_HZ;

/// Number of samples packed into each BLE weight-measurement notification.
///
/// Derived from the **report** rate, not the ADC rate: what has to fit inside an
/// ATT notification is the data actually being sent.
pub const SAMPLES_PER_PACKET: usize = samples_per_packet(REPORT_RATE_HZ);

/// Samples per packet for a report rate, clamped to a sane, ATT-safe range.
const fn samples_per_packet(report_rate_hz: u32) -> usize {
    let target = report_rate_hz / TARGET_PACKETS_PER_SECOND;
    if target < 1 {
        1
    } else if target > MAX_SAMPLES_PER_PACKET as u32 {
        MAX_SAMPLES_PER_PACKET
    } else {
        target as usize
    }
}

/// Whether one report period is a whole number of microseconds.
///
/// Timestamps stay drift-free either way — the decimator derives them with exact
/// rational arithmetic — but when this is `false` consecutive stamps are not
/// evenly spaced to the microsecond, so the firmware logs it at startup.
pub const REPORT_PERIOD_IS_WHOLE_US: bool = 1_000_000u32.is_multiple_of(REPORT_RATE_HZ);

/// Nominal notification rate, in packets per second, for startup logging.
pub const PACKETS_PER_SECOND: u32 = REPORT_RATE_HZ / SAMPLES_PER_PACKET as u32;

/// How much wall-clock backlog the data-point queue is sized to absorb.
///
/// The queue exists to ride out transient link stalls — a phone starting a scan,
/// a Wi-Fi coexistence burst — not to store history. Half a second covers those
/// while staying under the point where the added latency is worse than the gap
/// it prevents: BLE cannot re-send what it never lost, so a packet released late
/// is plotted behind newer data rather than recovered.
const QUEUE_BUFFER_MS: u32 = 500;

/// Depth of the data-point queue, in notifications.
///
/// Derived from the packet rate rather than fixed, because a fixed packet count
/// buys wildly different amounts of time: eight packets is 500 ms at 80 Hz but
/// only 176 ms at 1000 Hz, which is short enough that ordinary link transients
/// start costing samples. Sizing by time makes every build equally tolerant.
pub const DATA_POINT_QUEUE_DEPTH: usize = queue_depth(REPORT_RATE_HZ);

/// Packets needed to cover [`QUEUE_BUFFER_MS`] at a report rate, rounded up.
///
/// Computed from the report rate directly rather than from [`PACKETS_PER_SECOND`],
/// whose integer division truncates (1000 Hz reports 45 packets/s, not 45.45) and
/// would quietly under-size the queue.
const fn queue_depth(report_rate_hz: u32) -> usize {
    let numerator = report_rate_hz * QUEUE_BUFFER_MS;
    let denominator = samples_per_packet(report_rate_hz) as u32 * 1000;
    numerator.div_ceil(denominator) as usize
}

// Every existing configuration must keep the packet size it shipped with, so
// adopting the resampler cannot change any build's on-air behaviour.
const _: () = assert!(samples_per_packet(80) == 5, "80 Hz must still pack 5");
const _: () = assert!(samples_per_packet(90) == 5, "90 Hz must still pack 5");
const _: () = assert!(samples_per_packet(320) == 20, "320 Hz must still pack 20");
const _: () = assert!(samples_per_packet(330) == 20, "330 Hz must pack 20");
const _: () = assert!(samples_per_packet(1000) == 22, "1000 Hz must still pack 22");
// And no rate may ever exceed what one ATT notification holds.
const _: () = assert!(SAMPLES_PER_PACKET <= MAX_SAMPLES_PER_PACKET);
const _: () = assert!(SAMPLES_PER_PACKET >= 1);

// The default build must keep the depth it shipped with, and every rate must land
// somewhere sane: deep enough to be worth having, shallow enough that the static
// allocation stays in the low kilobytes (23 x 178 bytes at 1000 Hz).
const _: () = assert!(queue_depth(80) == 8, "80 Hz must still queue 8 packets");
const _: () = assert!(queue_depth(40) == 10);
const _: () = assert!(queue_depth(90) == 9);
const _: () = assert!(queue_depth(125) == 9);
const _: () = assert!(queue_depth(160) == 8);
const _: () = assert!(queue_depth(250) == 9);
const _: () = assert!(queue_depth(320) == 8);
const _: () = assert!(queue_depth(330) == 9);
const _: () = assert!(queue_depth(500) == 12);
const _: () = assert!(queue_depth(1000) == 23);
const _: () = assert!(DATA_POINT_QUEUE_DEPTH >= 8 && DATA_POINT_QUEUE_DEPTH <= 32);
