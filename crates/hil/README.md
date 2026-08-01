# crimpdeq-hil — hardware-in-the-loop tests

Builds a firmware configuration, flashes it over `probe-rs`, reads the boot log
over RTT, then connects over BLE and asserts on what the device *actually* does.

It exists because the interesting failures are invisible everywhere else. A
phone app just draws a line. Host unit tests never run an executor, so the bug
that motivated this — a mocked `read_raw` with no yield starving embassy's
cooperative scheduler, killing the BLE link with no panic and no disconnect
event to show for it — passed 103 green tests and only appeared on silicon.

## Requirements

- A board on USB (`probe-rs list` should show it)
- `probe-rs` and a nightly Rust toolchain with the `riscv32imc-unknown-none-elf` target
- A Bluetooth LE adapter

`btleplug` covers Windows (WinRT), Linux (BlueZ) and macOS (CoreBluetooth), so
the suite runs unchanged on all three.

## Running

Hardware tests are `#[ignore]`d, so `cargo test` at the repo root never touches a
board. There is one board and one radio, hence `--test-threads=1`:

```bash
cargo test -p crimpdeq-hil -- --ignored --test-threads=1 --nocapture
```

Pick a different build with `CRIMPDEQ_HIL_CONFIG`:

| Name | Features | ADC → report | Why it is in the matrix |
| ---- | -------- | ------------ | ----------------------- |
| `default` | `test-mode,status-led` | 80 → 80 | The shipped shape; what real Progressor apps expect |
| `decimate-2` | `mock-rate-320,report-rate-160` | 320 → 160 | Small even ratio, the common real case |
| `decimate-4` | `mock-rate-1000,report-rate-250` | 1000 → 250 | The recommended pairing for a 1000 Hz ADC |
| `decimate-25` | `mock-rate-1000,report-rate-40` | 1000 → 40 | Largest ratio — where accumulator overflow would show |
| `fast` | `mock-rate-1000` | 1000 → 1000 | 22-sample packets, ~45/s, deepest queue |

```bash
CRIMPDEQ_HIL_CONFIG=decimate-4 cargo test -p crimpdeq-hil -- --ignored --test-threads=1
```

To run the whole matrix without babysitting it, `sweep` drives one `cargo test`
process per configuration — separate processes because the suite resolves its
configuration once per process, and there is one board to flash:

```bash
cargo run -p crimpdeq-hil --bin sweep                      # all five, ~25 min
cargo run -p crimpdeq-hil --bin sweep -- decimate-2 fast   # just these
cargo run -p crimpdeq-hil --bin sweep -- --help            # list configurations
```

It echoes each test as it lands, keeps a full log per configuration in
`target/hil-logs/`, and ends with a table. The distinction it exists to draw is
**failed** versus **never flashed**: `probe-rs` segfaults mid-flash often enough
here that a crashed flash otherwise reports as 25 test failures against firmware
that never reached the board. Setup failures are retried once and reported as
`NEVER FLASHED`; failing tests are never retried.

Other knobs:

- `CRIMPDEQ_HIL_NO_FLASH=1` — test whatever is already flashed (skips build,
  flash and the boot-log assertions)
- `CRIMPDEQ_HIL_SECONDS=30` — length of the shared baseline recording

## What it checks

**Boot (RTT)** — no panic; the test-mode banner is present at `error` level; the
pipeline line's ADC rate, report rate, ratio, samples/packet and queue depth all
match what that feature set is supposed to mean. A mismatch is a `rates.rs`
regression, not a misbehaving device.

**Pacing** — a long measurement completes with roughly the expected sample count.
This is the regression test for the executor-starvation hang.

**Timing** — observed report rate within 1% of configured; mean spacing within
1 µs of nominal; spacing spread ≤ 1 µs; **zero** jitter (stamps are
counter-derived, so anything else means the derivation changed); strictly
monotonic; no malformed packets; no gaps on an idle link.

**Waveforms** — a sine survives the resampler at the right frequency and
amplitude; a noiseless constant load is flat; all eight shapes produce samples;
critical force alternates between pull and rest in roughly the 7 s / 3 s ratio.

**The split queue** — a battery poll *during* a measurement is answered, five
times out of five. This is the case that used to be broken: one shared queue
meant a measurement could evict a queued control response, and the Tindeq app
polls battery while measuring.

## If the board disappears

The firmware deep-sleeps after **4 idle minutes** and calls `rtc.sleep_deep(&[])`
with an empty wake-source list, so it cannot wake itself. Deep sleep also powers
down the ESP32-C3's USB Serial/JTAG peripheral, so the board vanishes from USB
*and* stops advertising — `probe-rs list` finds nothing and a scan finds nothing.

Only a power cycle brings it back. Unplug and replug. The harness checks for a
probe before flashing and says this explicitly rather than reporting "no debug
probes were found", which sends you looking for a cable fault that isn't there.

The practical consequence: don't leave long gaps between runs. A full suite takes
~200 s and keeps the device busy throughout, so it never sleeps mid-run.

## Interactive use

The same code, driven by hand. Replaces the former Python client, so there is
one toolchain and one wire-format implementation:

```bash
cargo run -p crimpdeq-hil -- scan
cargo run -p crimpdeq-hil -- info
cargo run -p crimpdeq-hil -- waveform --shape sine --frequency 3 --amplitude 20 --offset 0
cargo run -p crimpdeq-hil -- measure --seconds 20 --frequency 3
cargo run -p crimpdeq-hil -- matrix
```

`waveform` needs a test-mode build: opcode `0x7F` does not exist in a production
build and is ignored there, which the command reports rather than hanging.

## Why the decoder is not shared with the firmware

`proto.rs` implements the Tindeq wire format from the published API, deliberately
**not** by importing `crimpdeq-core`. If the harness decoded notifications with
the same code the firmware encodes them with, an error in that code would cancel
out and the test would pass. The only things borrowed from the firmware are
feature names and expected rates, which are data rather than behaviour — and
restating them is the point, since that is what makes a `rates.rs` change fail
the build instead of silently moving both sides together.

## Host-testable parts

`proto`, `analysis`, `config` and `board`'s helpers have ordinary unit tests that
need no hardware and run in CI with everything else:

```bash
cargo test -p crimpdeq-hil --lib
```

They cover the framing decoder (including truncated and ragged payloads), the
gap-versus-jitter distinction, tone recovery, and the internal consistency of the
build matrix.
