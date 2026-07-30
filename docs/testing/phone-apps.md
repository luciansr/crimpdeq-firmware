# Phone-app compatibility: Tindeq and Frez Dyno

The firmware implements the Tindeq Progressor API, so third-party climbing apps
should treat it as a Progressor. This is the checklist for confirming that — and
for finding out what actually breaks when the report rate goes above the 80 Hz
those apps were written against.

Run these against a **test-mode build**, so there is a known, repeatable signal
and no load cell required:

```bash
cargo +nightly run --release --no-default-features \
  --features board-xiao-esp32c3,test-mode,status-led
```

> The status LED shows magenta whenever test mode is active, so a mocked device is
> never mistaken for a real one at a glance.

---

## Before you start

Set a waveform that looks like a real pull, so the apps have something plausible
to render. Over the host client:

```bash
cd tools/ble_test_client
python crimpdeq_client.py waveform --shape critical-force --amplitude 45 --noise 0.3
```

Or by hand in nRF Connect: write `7F0107` (critical force), `7F0200003442`
(45 kg), `7F079A99993E` (0.3 kg noise).

---

## Tindeq Progressor app

| # | Check | Expected | Notes |
| - | ----- | -------- | ----- |
| 1 | Device appears in the device list | Shows as `Progressor_7125` | Needs the `Progressor_` name prefix |
| 2 | Connects | Connects and stays connected | |
| 3 | Reads firmware version | Shows `2.0.4` (the `DEVICE_VERSION_NUMBER` build var) | Opcode `6B` |
| 4 | Reads battery | Shows a plausible percentage | Opcode `6F`; with no battery attached the ADC reads garbage — expect a nonsense value on a USB-powered bare board |
| 5 | Tare | Live value drops to ~0 | Tares against whatever the mock is emitting at that instant, so tare on a `constant` waveform for a clean result |
| 6 | Live load display | Tracks the waveform | A 1 Hz sine should visibly sweep |
| 7 | Max force tracking | Peak matches the waveform peak | `critical-force` at 45 kg should read ~45 kg |
| 8 | Rate of force development | Produces a plausible number | `critical-force` rises in ~0.4 s → ~170 kg/s |
| 9 | Its own test protocols | Complete without error | Max hang / repeaters / critical force |
| 10 | Disconnect and reconnect | Clean, repeatable | |

## Frez Dyno app

| # | Check | Expected |
| - | ----- | -------- |
| 1 | Discovers the device | Listed as a Progressor |
| 2 | Connects | |
| 3 | Tare | Zeroes |
| 4 | Live load | Tracks the waveform |
| 5 | Max / peak | Matches the waveform peak |
| 6 | Its standard test modes | Complete without error |
| 7 | Session export, if it has one | Contains the synthetic curve |

## Things that will look wrong, and are not bugs

- **Battery percentage is nonsense on a bare board.** The battery ADC reads a
  floating divider pin with no LiPo attached. Ignore it unless a battery is wired.
- **Tare on an oscillating waveform gives an offset.** Tare averages 16 samples of
  whatever is being generated. Use `constant` or `7F0100` first if you want a
  clean zero.
- **Calibration changes nothing visible.** The mock generates kilograms and
  inverts them through the *current* calibration factor, so it stays correct
  through a recalibration by construction. That is the point — it proves the
  calibration path runs, not that it changes the reading.

---

## The real question: what breaks above 80 Hz?

The genuine Tindeq Progressor reports at 80 Hz. Nothing obliges a third-party app
to cope with more, so **80 Hz is the default report rate** and everything above is
opt-in. This is how to find out what actually survives.

Build one configuration at a time — the rates are compile-time features:

```bash
# 80 Hz reporting (the compatibility baseline)
cargo +nightly run --release --no-default-features \
  --features board-xiao-esp32c3,test-mode,mock-rate-320,report-rate-80

# 250 Hz reporting
cargo +nightly run --release --no-default-features \
  --features board-xiao-esp32c3,test-mode,mock-rate-1000,report-rate-250

# 500 Hz reporting
cargo +nightly run --release --no-default-features \
  --features board-xiao-esp32c3,test-mode,mock-rate-1000,report-rate-500

# 1000 Hz reporting — expect trouble
cargo +nightly run --release --no-default-features \
  --features board-xiao-esp32c3,test-mode,mock-rate-1000,report-rate-1000
```

For each build, record in this table:

| Report rate | Packets/s | Tindeq: connects | Tindeq: live value | Tindeq: max | Frez: connects | Frez: live | Notes |
| ----------- | --------- | ---------------- | ------------------ | ----------- | -------------- | ---------- | ----- |
| 80 Hz | 16 | | | | | | baseline |
| 160 Hz | 16 | | | | | | |
| 250 Hz | 16.7 | | | | | | |
| 500 Hz | 22.7 | | | | | | |
| 1000 Hz | 45.5 | | | | | | |

### What to look for, in the order it tends to fail

1. **Timestamp assumptions.** An app that assumes 12500 µs between samples — or
   that infers elapsed time from a sample count — will report time running fast
   at higher rates. A 10-second pull might show as 2.5 seconds at 320 Hz. This is
   the most likely failure and the hardest to spot, because nothing errors; the
   numbers are just wrong. Check a stopwatch against the app's own duration.
2. **Notification throughput.** `packets/s = report_rate ÷ samples_per_packet`.
   The firmware keeps this near 16/s by packing more samples per packet as the
   rate rises, so it stays flat until the ATT cap (22 samples) is hit at 500 Hz —
   after which packets/s climbs with the rate. Above roughly 50/s, expect the
   phone's BLE stack to start dropping.
3. **MTU.** A 22-sample packet is 178 bytes and needs an ATT MTU ≥ 181. iOS
   negotiates 185, Android usually 517. An app that never requests a larger MTU
   is stuck at the 23-byte default and will see fragmentation. Check the MTU in
   nRF Connect first — if it is 23, high rates cannot work.
4. **Buffer overruns in the app.** Some apps size a fixed ring for 80 Hz. The
   symptom is a live display that lags further and further behind.
5. **Graph rendering.** 1000 points/s into a chart widget will drop frames long
   before the BLE link does.

### Confirming it is the app and not the firmware

Run the host client against the same build first. If it reports the correct rate,
even spacing, no gaps and the right tone frequency, the firmware side is sound and
anything the phone app gets wrong is the app:

```bash
python crimpdeq_client.py measure --seconds 20 --frequency 3
```

Then compare against what the app displays.
