//! Rate arithmetic: packet sizing, queue depth, and the integer-ratio rule.
//!
//! **Which** rates a build runs at is a compile-time decision made from cargo
//! features, and that stays in the firmware — it is the only place both the ADC
//! rate and the report rate are visible. What lives here is the arithmetic those
//! features feed: given a report rate, how many samples fit a packet, how deep
//! the queue has to be, and whether a rate pair is legal at all.
//!
//! Splitting it this way is what makes the sizing testable. The firmware pinned
//! every shipped configuration with `const _: () = assert!(…)`, which fails the
//! build if the arithmetic drifts but can only ever check the *one* configuration
//! being compiled. The same pins are `#[test]`s at the bottom of this file, so a
//! flag-free `cargo test` checks all of them at once.
//!
//! # The integer-ratio rule
//!
//! The report rate must divide the ADC rate **exactly**. Uniform averaging
//! windows mean every reported sample carries the same noise bandwidth and the
//! same effective filter; a fractional ratio would make consecutive samples
//! differ in both, which is worse than not offering the rate at all.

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

/// How much wall-clock backlog the data-point queue is sized to absorb.
///
/// The queue exists to ride out transient link stalls — a phone starting a scan,
/// a Wi-Fi coexistence burst — not to store history. Half a second covers those
/// while staying under the point where the added latency is worse than the gap
/// it prevents: BLE cannot re-send what it never lost, so a packet released late
/// is plotted behind newer data rather than recovered.
const QUEUE_BUFFER_MS: u32 = 500;

/// Samples per packet for a report rate, clamped to a sane, ATT-safe range.
///
/// Derived from the **report** rate, not the ADC rate: what has to fit inside an
/// ATT notification is the data actually being sent.
pub const fn samples_per_packet(report_rate_hz: u32) -> usize {
    let target = report_rate_hz / TARGET_PACKETS_PER_SECOND;
    if target < 1 {
        1
    } else if target > MAX_SAMPLES_PER_PACKET as u32 {
        MAX_SAMPLES_PER_PACKET
    } else {
        target as usize
    }
}

/// Packets needed to cover [`QUEUE_BUFFER_MS`] at a report rate, rounded up.
///
/// Computed from the report rate directly rather than from [`packets_per_second`],
/// whose integer division truncates (1000 Hz reports 45 packets/s, not 45.45) and
/// would quietly under-size the queue.
///
/// Derived from the packet rate rather than fixed, because a fixed packet count
/// buys wildly different amounts of time: eight packets is 500 ms at 80 Hz but
/// only 176 ms at 1000 Hz, which is short enough that ordinary link transients
/// start costing samples. Sizing by time makes every build equally tolerant.
pub const fn queue_depth(report_rate_hz: u32) -> usize {
    let numerator = report_rate_hz * QUEUE_BUFFER_MS;
    let denominator = samples_per_packet(report_rate_hz) as u32 * 1000;
    numerator.div_ceil(denominator) as usize
}

/// Input samples averaged into each reported sample.
///
/// Only meaningful when [`divides_exactly`] holds; the firmware refuses to build
/// a pair where it does not.
pub const fn decimation_ratio(adc_rate_hz: u32, report_rate_hz: u32) -> u32 {
    adc_rate_hz / report_rate_hz
}

/// Whether a report rate is a legal partner for an ADC rate.
pub const fn divides_exactly(adc_rate_hz: u32, report_rate_hz: u32) -> bool {
    report_rate_hz != 0 && adc_rate_hz.is_multiple_of(report_rate_hz)
}

/// Nominal notification rate, in packets per second, for startup logging.
pub const fn packets_per_second(report_rate_hz: u32) -> u32 {
    report_rate_hz / samples_per_packet(report_rate_hz) as u32
}

/// Whether one report period is a whole number of microseconds.
///
/// Timestamps stay drift-free either way — the decimator derives them with exact
/// rational arithmetic — but when this is `false` consecutive stamps are not
/// evenly spaced to the microsecond, so the firmware logs it at startup.
pub const fn report_period_is_whole_us(report_rate_hz: u32) -> bool {
    1_000_000u32.is_multiple_of(report_rate_hz)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every report rate the firmware offers a `report-rate-*` feature for,
    /// plus the two native-only ADC rates (90 and 330) that can also be
    /// reported at.
    const OFFERED_REPORT_RATES: [u32; 11] = [40, 80, 90, 125, 160, 250, 320, 330, 350, 500, 1000];

    #[test]
    fn shipped_configurations_keep_the_packet_size_they_shipped_with() {
        // Adopting the resampler must not change any build's on-air behaviour,
        // so these are pinned rather than merely derived.
        assert_eq!(samples_per_packet(80), 5, "80 Hz must still pack 5");
        assert_eq!(samples_per_packet(90), 5, "90 Hz must still pack 5");
        assert_eq!(samples_per_packet(320), 20, "320 Hz must still pack 20");
        assert_eq!(samples_per_packet(330), 20, "330 Hz must pack 20");
        assert_eq!(samples_per_packet(350), 21, "350 Hz must pack 21");
        assert_eq!(samples_per_packet(1000), 22, "1000 Hz must still pack 22");
    }

    /// 350 Hz — the ADS1220's turbo rate, reported 1:1 — lands one sample below
    /// the ATT cap, which is the last rate that does. 352 Hz (16 x 22) is where
    /// the cap starts deciding instead of the target packet rate, so this is the
    /// boundary worth pinning rather than merely deriving.
    #[test]
    fn the_turbo_rate_sits_just_inside_the_att_cap() {
        assert_eq!(samples_per_packet(350), 21);
        assert!(samples_per_packet(350) < MAX_SAMPLES_PER_PACKET);
        assert_eq!(samples_per_packet(352), MAX_SAMPLES_PER_PACKET);
        // 21 x 8 + 2 = 170 bytes, inside the 182-byte iOS ATT payload.
        assert_eq!(samples_per_packet(350) * 8 + 2, 170);
    }

    #[test]
    fn no_rate_overflows_one_att_notification() {
        for rate in OFFERED_REPORT_RATES {
            let samples = samples_per_packet(rate);
            assert!(
                (1..=MAX_SAMPLES_PER_PACKET).contains(&samples),
                "{rate} Hz packs {samples} samples"
            );
        }
    }

    #[test]
    fn a_slow_rate_still_packs_at_least_one_sample() {
        // Integer division would give zero below the target packet rate, and a
        // zero-sample packet is a batch that never flushes.
        for rate in [1, 5, 15, 16, 31] {
            assert_eq!(samples_per_packet(rate), 1, "{rate} Hz");
        }
    }

    #[test]
    fn shipped_configurations_keep_the_queue_depth_they_shipped_with() {
        assert_eq!(queue_depth(80), 8, "80 Hz must still queue 8 packets");
        assert_eq!(queue_depth(40), 10);
        assert_eq!(queue_depth(90), 9);
        assert_eq!(queue_depth(125), 9);
        assert_eq!(queue_depth(160), 8);
        assert_eq!(queue_depth(250), 9);
        assert_eq!(queue_depth(320), 8);
        assert_eq!(queue_depth(330), 9);
        assert_eq!(queue_depth(350), 9);
        assert_eq!(queue_depth(500), 12);
        assert_eq!(queue_depth(1000), 23);
    }

    #[test]
    fn every_queue_depth_lands_in_a_sane_range() {
        // Deep enough to be worth having, shallow enough that the static
        // allocation stays in the low kilobytes (23 x 178 bytes at 1000 Hz).
        for rate in OFFERED_REPORT_RATES {
            let depth = queue_depth(rate);
            assert!((8..=32).contains(&depth), "{rate} Hz queues {depth}");
        }
    }

    #[test]
    fn the_queue_holds_at_least_half_a_second_at_every_rate() {
        // The property the depth exists for, checked directly rather than
        // trusting the arithmetic that produced the numbers above. Truncating
        // instead of rounding up here is what would silently under-size it.
        for rate in OFFERED_REPORT_RATES {
            let buffered_samples = queue_depth(rate) * samples_per_packet(rate);
            let buffered_ms = buffered_samples as u32 * 1000 / rate;
            assert!(
                buffered_ms >= QUEUE_BUFFER_MS,
                "{rate} Hz buffers only {buffered_ms} ms"
            );
        }
    }

    #[test]
    fn the_packet_rate_stays_near_the_target_until_the_att_cap_bites() {
        // Below 352 Hz (16 x 22) the packet rate should hold near 16/s. Above
        // it the sample cap takes over and packets get more frequent instead,
        // which is the documented trade and not a defect.
        for rate in [80, 90, 125, 160, 250, 320, 330, 350] {
            let packets = packets_per_second(rate);
            assert!(
                (TARGET_PACKETS_PER_SECOND..TARGET_PACKETS_PER_SECOND + 4).contains(&packets),
                "{rate} Hz sends {packets} packets/s"
            );
        }
        assert!(packets_per_second(1000) > TARGET_PACKETS_PER_SECOND * 2);
    }

    #[test]
    fn the_integer_ratio_rule_accepts_exactly_the_documented_pairs() {
        // The table in CLAUDE.md, as an assertion. Each entry is an ADC rate
        // and every report rate that legally divides it.
        let table: [(u32, &[u32]); 7] = [
            (80, &[80, 40]),
            (90, &[90]),
            (330, &[330]),
            // 350 = 2 x 5^2 x 7, and every offered report rate is a power of
            // two times 5 or 125. Nothing divides it, so the ADS1220's turbo
            // rate reports 1:1 or not at all.
            (350, &[350]),
            (250, &[250, 125]),
            (320, &[320, 160, 80, 40]),
            (1000, &[1000, 500, 250, 125, 40]),
        ];
        for (adc, valid) in table {
            for report in OFFERED_REPORT_RATES {
                let expected = valid.contains(&report);
                assert_eq!(
                    divides_exactly(adc, report),
                    expected,
                    "{adc} Hz ADC with a {report} Hz report rate"
                );
            }
        }
    }

    #[test]
    fn the_temptingly_close_pairs_are_rejected() {
        // Each of these is within a few percent of an integer ratio, which is
        // exactly what makes it worth naming: they look usable.
        assert!(!divides_exactly(1000, 80), "1000/80 = 12.5");
        assert!(!divides_exactly(1000, 320), "1000/320 = 3.125");
        assert!(!divides_exactly(330, 320), "330/320 = 1.03");
        assert!(!divides_exactly(90, 80), "90/80 = 1.125");
        assert!(!divides_exactly(350, 320), "350/320 = 1.09");
        assert!(!divides_exactly(350, 250), "350/250 = 1.4");
        assert!(!divides_exactly(350, 125), "350/125 = 2.8");
    }

    #[test]
    fn a_native_report_rate_is_always_legal_and_never_decimates() {
        for rate in OFFERED_REPORT_RATES {
            assert!(divides_exactly(rate, rate));
            assert_eq!(decimation_ratio(rate, rate), 1);
        }
    }

    #[test]
    fn the_decimation_ratio_matches_the_rates_it_came_from() {
        assert_eq!(decimation_ratio(320, 160), 2);
        assert_eq!(decimation_ratio(1000, 250), 4);
        assert_eq!(decimation_ratio(1000, 40), 25);
        assert_eq!(decimation_ratio(80, 40), 2);
    }

    #[test]
    fn a_zero_report_rate_is_rejected_rather_than_dividing_by_zero() {
        assert!(!divides_exactly(1000, 0));
    }

    #[test]
    fn only_the_odd_rates_have_a_fractional_microsecond_period() {
        // 90, 330 and 350 Hz are the three the ADS1220 offers that do not
        // divide 1_000_000, which is why the firmware warns about them at
        // startup. 1e6/350 = 2857.14 us, so integer stamps alternate
        // 2857/2857/2858 — truncation, not jitter in the signal.
        assert!(!report_period_is_whole_us(90));
        assert!(!report_period_is_whole_us(330));
        assert!(!report_period_is_whole_us(350));
        for rate in [40, 80, 125, 160, 250, 320, 500, 1000] {
            assert!(report_period_is_whole_us(rate), "{rate} Hz");
        }
    }
}
