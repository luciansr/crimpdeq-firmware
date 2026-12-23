# Crimpdeq Firmware — Contributor & Agent Guide

Firmware for **Crimpdeq**, a portable digital force sensor for climbers, running on
the **Seeed Studio XIAO nRF52840** and written in Rust (`no_std`, `embassy` async runtime). It reads a
load cell through a 24-bit ADC and streams calibrated weight measurements over BLE
using the [Tindeq Progressor API].

> `AGENTS.md` points agents to this canonical guide.
>
> **Current nRF52840 work:** before continuing the port or operating the connected
> board, read [`HANDOFF_NRF52840.md`](HANDOFF_NRF52840.md). It records the wiring,
> protected flash ranges, attempts and results so far, current board state, and
> exact next steps.

[Tindeq Progressor API]: https://tindeq.com/progressor_api/

## The maintainer's hardware

Use these for power, battery-life and wiring questions instead of asking again:

- **ADC: ADS1220.** Not the default build, which is the HX711: build with
  `sensor-ads1220` (see "Sensors").
- **Battery:** single-cell LiPo, 20 × 23 × 5 mm by the maintainer's measurement,
  charged at 100 mA (P0.13 held low). **Labelled 600 mAh, but use 200–250 mAh** for
  estimates: 600 would need ~965 Wh/L, beyond any pack this size. That range is
  inferred from the volume; the capacity has not been measured.
- **Load cell:** from a WeiHeng WH-C100 crane scale, 150 kg. **Bridge resistance
  975 Ω** (E+ to E−, by multimeter, 2026-12-21; not recorded whether the wires were
  off the scale's board, which could make it read low). That is ~3.4 mA at 3.3 V.
  Wires, from a photo of the scale's board: red E+, black E−, blue and white the
  signal pair, polarity not confirmed. The scale's box gives 0.2–150 kg, an
  overload warning beyond 5% over capacity, 2.4–3.3 V operation, 0–40 °C, and says
  to avoid impact or shock. The cell and board appear to be marked WH-C07; the box
  says WH-C100 series.
- **ADS1220 module:** purple breakout with REFP0, REFN0, AIN0–AIN3, CLK, AVDD, DVDD,
  AGND and DGND each on their own pin. REFN0 is not tied to AGND (checked with a
  meter), so the switched-bridge wiring in `docs/hardware/ads1220.md` is usable
  without cutting anything.
- **Status, 2026-12-21:** the ADS1220 module has its pins on and sits in a
  breadboard. It is not known to be wired to the XIAO or the cell yet, and the
  final board is not soldered. Update this line as that changes.

## Workspace layout

This is a four-crate Cargo workspace, split into **controller** and **application**
layers. The **repo root defaults to the host target**, so `cargo test` from the
root "just works" with no flags:

```
crates/core                    crimpdeq-core        no HAL, host-tested
  ├─ sensor/                   EVERY driver: hx711, nau7802, ads1220, mock
  ├─ progressor/ resample/ rfd/ calibration/ status/ battery/ rates/
  ├─ platform/                 the PORTS a board implements
  └─ app/                      the policy loops, generic over those ports
                                    ▲
crates/boards/nrf52840-xiao    crimpdeq-board-nrf52840-xiao
crates/boards/esp32c3-xiao     (expected next)     one crate per board
  pins, bus, ble, storage, status_led, ws2812, usb_diag, memory.x,
  bind_interrupts!, NVIC priorities, FICR, and Board::init
                                    ▲
crates/firmware                crimpdeq (bin)       ~230 lines
  panic/HardFault/DefaultHandler, one task shim per loop, the policy consts,
  and sensor.rs: which driver is on the board's bus
                                    │
crates/layering                architecture tests   asserts the two arrows above
```

- **`crates/core`** (`package = crimpdeq-core`) — hardware-agnostic logic, unit-tested
  on the host. It is `no_std` in normal builds (`#![cfg_attr(not(test), no_std)]`) but
  compiles and tests on the host, so it carries no HAL/`trouble-host`/`embassy`/
  `defmt` dependency. `platform/` holds the ports a controller implements; `app/`
  holds the loops written against them.
- **`crates/boards/nrf52840-xiao`** (`package = crimpdeq-board-nrf52840-xiao`) — the Seeed Studio
  XIAO nRF52840 controller. Owns `embassy-nrf`, Nordic MPSL/SDC, `trouble-host` and
  every peripheral. Also carries `memory.x` and the three bench probe binaries,
  which drive peripherals directly by design.

  **It exposes buses, not drivers.** `bus.rs` hands up a `SensorBus` — an I2C
  master, or an SPI device plus a data-ready pin, or two GPIOs — along with the
  flash page a calibration is persisted to. Which converter answers on that bus
  is the binary's business, because I2C, SPI and the HX711's two-wire clocking
  are *protocols* any controller can speak, while "a device is on I2C at D4/D5"
  is wiring. `crates/layering`'s `no_board_crate_names_a_driver` enforces it.
- **`crates/firmware`** — the firmware binary (`package = crimpdeq`). `no_std`/`no_main`,
  built for `thumbv7em-none-eabihf`. It names **no peripheral at all**: panic handlers,
  task shims, `type Board`, and the build-time policy choices. Its own
  `crates/firmware/.cargo/config.toml` sets the chip target, linker flags and the
  `probe-rs` runner, so building and flashing are natural from that directory.

  `sensor.rs` composes the selected driver onto the board's bus and owns the
  register `CONFIG`, `SENSOR_NAME`, and the concrete `type Sensor` the task shim
  needs — the alias has to stay concrete somewhere, because
  `#[embassy_executor::task]` needs a concrete type, async trait methods are not
  object-safe, and there is no allocator. It still names no peripheral: the bus
  types come from `board::bus`, which is what lets the alias be spelled without
  the binary knowing that "I2C on this controller" means `Twim`.
- **`crates/hil`** (`package = crimpdeq-hil`) — the hardware-in-the-loop harness and
  the `crimpdeq` BLE client. Host-side `std`, needs a board attached, so its hardware
  tests are `#[ignore]`d and it is **not** a default workspace member: bare
  `cargo test` stays fast and hardware-free. It does **not** depend on
  `crimpdeq-core`, which is what stops it being fooled by a moved constant. See
  [`crates/hil/README.md`](crates/hil/README.md).

**The layering is enforced by cargo, not by convention.** `crimpdeq-core` cannot name
a board crate because the dependency points the other way, so "no hardware in the
application" is a property of the build graph. `crates/layering` (a CI job, and part of a bare `cargo test`)
covers the half cargo cannot see — the binary quietly growing hardware code again.
It strips comments before matching, deliberately: the useful prose in core says
things like "core gains no dependency on embassy", and a guard that forced that
sentence to be deleted would be making the docs worse to satisfy a regex.

Adding a second controller — `crates/boards/esp32c3-xiao` is the expected next one — is
a sibling directory with the same public surface: `ports::*` plus `Board::init`, and no
change above it. `crates/layering` discovers every crate under `crates/boards/` and
asserts that contract, so a new board is covered by those tests the moment it exists.
Boards are siblings and may not depend on each other; anything two of them share belongs
in `crimpdeq-core`.

Build profiles (`[profile.*]`) live in the **root** `Cargo.toml`: Cargo ignores profiles
declared in a non-root workspace member, so keeping them at the root is what actually
applies the firmware's release optimization settings. `lto = "thin"` rather than `fat`
is a workaround for LLVM heap corruption when linking this image on Windows, and it
costs roughly 4 KB of `.text` in cross-crate inlining across the board boundary.

## Why `no_std` / `no_main`

The firmware runs bare-metal on the nRF52840 — there is no operating system, so there is
no `std` (no files, threads, or OS allocator) and no OS-provided `main` entry point.
`#![no_std]` opts out of the standard library; `#![no_main]` lets `embassy`
provide the real entry point. These are **required** for embedded and must stay. Because
`std` is unavailable, host unit tests can't live in the firmware crate — that is exactly
why host-testable logic lives in `crates/core`, which is `std` under `cfg(test)`.

## Toolchain, build, test

- Firmware builds use **stable** Rust and the precompiled `thumbv7em-none-eabihf` core.
  Formatting still needs **nightly** `rustfmt` because `rustfmt.toml` uses unstable options.
- **BLE is TrouBLE over `nrf-sdc`, not the factory S140.** Nordic's controller is
  linked as an ordinary static library, so the application owns the chip. The
  factory S140 image is left on flash and never enabled. Going through it with
  `nrf-softdevice` was tried and abandoned — see `HANDOFF_NRF52840.md` for the
  two probes that settled it and the four distinct ways the S140/MBR seam breaks
  an Embassy application.
- BLE versions come from TrouBLE's own
  [`examples/nrf52`](https://github.com/embassy-rs/trouble/blob/main/examples/nrf52/Cargo.toml):
  `trouble-host` 0.7, `bt-hci` 0.9, `embassy-nrf` 0.11, `embassy-executor` 0.10,
  `embassy-time` 0.5, `embassy-sync` 0.8, and `nrf-mpsl` 0.3 / `nrf-sdc` 0.4
  redirected by `[patch.crates-io]` in the workspace root to a pinned revision of
  `alexmoon/nrf-sdc`. **Do not bump one alone**: `trouble-host` and `nrf-sdc` must
  agree on `bt-hci`, and both must agree with `embassy-nrf` on `embassy-sync`.
  After any change, confirm exactly one version of each — a duplicate
  `embassy-executor` builds and links fine and then panics on the board with
  `Found waker not created by the Embassy executor`:

  ```bash
  cargo tree --target thumbv7em-none-eabihf -e normal | grep -E "embassy-|heapless|bt-hci"
  ```

  `nrf-sdc` needs **`multirole`**, not `peripheral`: `trouble-host`'s control
  runner calls `LeCreateConnCancel`, `LeSetScanEnable` and `LeSetExtAdvEnable`
  unconditionally, and only `libsoftdevice_controller_multirole.a` defines all
  three. `peripheral` compiles and then fails at link.

  An earlier version of this guide claimed the git dependency "does not package
  Nordic's binary/header payload". **That was wrong**, and it cost a session.
  `nrf-sdc-sys/third_party` is a *symlink* to `../nrf-mpsl-sys/third_party`, where
  the payload really lives; git on Windows checks symlinks out as plain text files
  unless Developer Mode and `core.symlinks` are on. The fix is one junction, in
  `HANDOFF_NRF52840.md`. Linux and macOS need nothing.
- Nordic's controller bindings run bindgen, which needs libclang **and** the
  freestanding C headers clang ships in its resource directory. `tools/clang-freestanding/`
  supplies the headers nrfxlib needs, and `crates/firmware/.cargo/config.toml` points
  `CPATH` at them. libclang itself comes from the system (`libclang-dev` on Linux,
  Xcode tools or `brew install llvm` on macOS); where it is not on the default search
  path, set `LIBCLANG_PATH` in your shell. It is deliberately **not** set in the
  config file: a machine-specific path there breaks every other machine and CI.
- `cortex-m-rt` needs the **`set-vtor`** feature. The factory bootloader jumps to
  the application without pointing VTOR at its vector table, so without it `main`
  runs but no interrupt handler is ever reached — USB never enumerates and every
  `Timer`, and therefore every `await`, blocks forever.
- The firmware target and embedded link flags live in `crates/firmware/.cargo/config.toml`,
  scoped to that directory so they don't leak into host builds at the root.
- Logging is `defmt`/RTT; enable via `DEFMT_LOG` in `crates/firmware/.cargo/config.toml`.

```bash
# Host unit tests for the core logic (from the repo root — no flags)
cargo test

# Firmware: build / flash from the firmware crate
cd crates/firmware
cargo build --release
cargo run --release                     # flash + RTT logs via probe-rs and external SWD

# No probe attached? Flash over USB DFU and read the firmware's own console.
# Needs no reset button: the running firmware resets itself into the factory
# bootloader on a 1200-baud touch. See `crates/boards/nrf52840-xiao/src/usb_diag.rs`.
cargo run -p crimpdeq-hil --bin flash
cargo run -p crimpdeq-hil --bin monitor

# Format check (as CI runs it), from the repo root
cargo +nightly fmt --all -- --check

# Hardware-in-the-loop: builds, flashes, and drives a real board over BLE.
# One board and one radio, hence --test-threads=1.
cargo test -p crimpdeq-hil -- --ignored --test-threads=1
CRIMPDEQ_HIL_CONFIG=decimate-4 cargo test -p crimpdeq-hil -- --ignored --test-threads=1

# Every rate configuration, one command: builds, flashes and tests each in turn.
# ~5 minutes per configuration, so ~25 minutes for all five.
cargo run -p crimpdeq-hil --bin sweep
cargo run -p crimpdeq-hil --bin sweep -- decimate-2 decimate-4   # just these two
cargo run -p crimpdeq-hil --bin sweep -- --help                  # list them
```

The sweep prints each test as it lands, writes a full log per configuration to
`target/hil-logs/`, and ends with a table. It distinguishes **a configuration
that failed** from **one that was never flashed** — `probe-rs` segfaults mid-flash
often enough on this box that the first sweep reported 25 failures for firmware
that never reached the board. A setup failure is retried once and reported as
`NEVER FLASHED`; a real test failure is never retried, because a suite you re-run
until it passes has stopped measuring anything.

Three layers of test, and each catches what the others cannot:

| Layer | Command | Catches |
| ----- | ------- | ------- |
| Host unit tests | `cargo test` | Logic: the device state machine, every application loop, resampling arithmetic, pacing schedule, waveform shapes, protocol codec, calibration |
| Compile-time guards | CI `rate-guards` job | Configurations that must not build (a fractional rate ratio) |
| Layering | `cargo test -p crimpdeq-layering` | Hardware code leaking back into the binary, a HAL or a *board's name* into `crimpdeq-core`, or a board crate naming a driver |
| Hardware-in-the-loop | `cargo test -p crimpdeq-hil -- --ignored` | Anything needing a real executor, radio and clock |

The third layer is not optional insurance. The mock load cell once returned samples
with no `await` that yields, turning the measurement loop into a spin that starved
embassy's cooperative executor and killed the BLE link — with no panic and no
disconnect event. It passed every host test, because host tests never run an
executor. Only silicon showed it.

## Boards

This branch has one board feature: `board-xiao-nrf52840` (the default), covering both
the XIAO nRF52840 and Sense variants. `crates/boards/nrf52840-xiao/src/pins.rs` is the single place
GPIOs are named. Battery measurement uses the built-in divider on P0.31 and holds its
active-low enable, P0.14, low while sampling.

The linker preserves the factory UF2 boot chain. Do not move calibration to the physical
last flash page: that page holds bootloader settings.

| Flash range | Owner |
| ----------- | ----- |
| `0x00000..0x26FFF` | Factory MBR and S140 image |
| `0x27000..0xF2FFF` | Crimpdeq application |
| `0xF3000..0xF3FFF` | Calibration page |
| `0xF4000..0xFFFFF` | Factory bootloader and settings |

```bash
cargo build --release
```

## Sensors

The load-cell ADC is selected at compile time by a mutually-exclusive `sensor-*` feature; the
default is the bit-banged HX711 (upstream behavior). **Every driver lives in
`crates/core::sensor`** and is host-tested against a mock bus or mock pins;
`crates/boards/nrf52840-xiao/src/bus.rs` brings up the bus they sit on and
`crates/firmware/src/sensor.rs` composes the one this build selected.

The `LoadCell` trait carries two lifecycle points beyond the obvious `read_raw`.
`read_raw` must **block until the converter has a conversion**, because that is
what paces the measurement loop — the loop has no timer of its own. And
`start_run()` (a no-op by default) marks the beginning of a measurement run, for
drivers that keep a schedule or a phase of their own. Real drivers need neither
beyond the first: they wait on DRDY, and no supported converter has a FIFO.

| Sensor  | Feature          | Bus  | Firmware pins                          | Rate feature(s)                           | ADC rate   |
| ------- | ---------------- | ---- | -------------------------------------- | ----------------------------------------- | ---------- |
| HX711   | `sensor-hx711`   | GPIO | D3/P0.29 clock, D2/P0.28 data           | fixed                                     | ~80 Hz     |
| NAU7802 | `sensor-nau7802` | I2C  | D4/P0.04 SDA, D5/P0.05 SCL              | `nau-rate-80` (default) / `nau-rate-320`  | 80 / 320   |
| ADS1220 | `sensor-ads1220` | SPI  | D8 SCK, D9 MISO, D10 MOSI, D2 CS, D3 DRDY | `ads-rate-90` (default) / `ads-rate-330` / **`ads-rate-350`** / `ads-rate-1000` | 90 / 330 / 350 / 1000 |
| Mock    | `test-mode`      | none | none                                    | `mock-rate-80` (default) / `250` / `320` / `330` / `350` / `1000` | 80–1000 |

The ADS1220 is wired ratiometrically (reference = bridge excitation on REFP0/REFN0) — see
[`docs/hardware/ads1220.md`](docs/hardware/ads1220.md), which is the only place the analog
side is written down and the thing most likely to be missed on a first bring-up.

**`ads-rate-350` is turbo mode; every other rate is normal mode.** An earlier version of
this guide said the driver ran in normal mode only, because turbo doubles the analog supply
current for rates the design did not need. That was the wrong way round for a load cell.
What turbo buys at a *fixed* output rate is oversampling ratio, and OSR is the whole noise
story: turbo clocks the modulator at 512 kHz instead of 256 kHz, so 350 SPS turbo has the
same OSR as **normal mode at 175 SPS** — about 1.4× quieter than the 330 SPS beside it,
with slightly more bandwidth. The price is roughly 200 µA more analog current, which is
small next to the radio. `SampleRate` carries the `MODE` and `DR` fields together so a rate
can never be written against the wrong modulator clock.

**350 Hz reports 1:1.** 350 = 2·5²·7 and every offered report rate is a power of two times
5 or 125, so nothing divides it — 250 would be 1.4, 125 would be 2.8. That is enforced by a
`compile_error!` naming the near misses, *and* by a positive
`assert!(REPORT_RATE_HZ == ADC_RATE_HZ)`: the two say different things, and the second is
the one that says decimating this configuration would spend exactly what turbo bought.

```bash
# NAU7802 at 320 SPS on the XIAO
cargo build --release --no-default-features \
  --features board-xiao-nrf52840,sensor-nau7802,nau-rate-320
# ADS1220 at 350 SPS turbo, reported 1:1 — the quiet configuration
cargo build --release --no-default-features \
  --features board-xiao-nrf52840,sensor-ads1220,ads-rate-350
# ADS1220 at 1000 SPS, normal mode
cargo build --release --no-default-features \
  --features board-xiao-nrf52840,sensor-ads1220,ads-rate-1000
```

## ADC rate vs. report rate

**The ADC acquisition rate and the rate reported to the Tindeq API are independent.**
`crates/boards/nrf52840-xiao/src/rates.rs` resolves both at compile time and
`crimpdeq_core::resample::Decimator` bridges them.

Every sensor — real or mocked — feeds **one** chain:

```
sensor.read_raw() -> i32   →   Decimator::push()   →   to_kg()   →   packet
   (at the ADC rate)          (integer averaging)    (at the report rate)
```

Three properties this buys, all of which are easy to get wrong:

- **Averaging, not sample-dropping.** Every input sample in an output bin is summed
  and divided once. For white ADC noise that is the maximum-likelihood mean, so
  noise falls by `sqrt(ratio)`; naive decimation would instead fold out-of-band
  noise straight into the measurement band. The limitation is narrowband
  interference — a box filter's first sidelobe is only −13 dB. If mains hum ever
  shows up, the cheap fix is a second accumulator stage (sinc²); it is not built.
- **Integers until the last moment.** Accumulating in `i64` means the raw→kg conversion happens once
  per *reported* sample rather than per *acquired* one.
- **Counter-derived timestamps.** Each stamp is `(2n+1) × 1e6 / (2 × report_rate)`
  in `u64` — exact, monotonic, jitter-free, and drift-free even at rates whose
  period is not a whole number of microseconds (the ADS1220's 90 SPS). The stamp
  marks the **centre** of the averaging window, which is the honest instant for an
  averaged bin.

### The integer-ratio rule

The report rate **must divide the ADC rate exactly**. Uniform averaging windows
mean every reported sample carries the same noise bandwidth and the same effective
filter; a fractional ratio would vary both. Invalid pairs are a `compile_error!`
naming the rates that do work.

| ADC rate | Valid report rates (besides `native`) |
| -------- | ------------------------------------- |
| 80 Hz    | 80, 40 |
| 90 Hz    | **none** — `native` (90 Hz) only |
| 330 Hz   | **none** — `native` (330 Hz) only |
| 350 Hz   | **none** — `native` (350 Hz) only |
| 250 Hz   | 250, 125 |
| 320 Hz   | 320, 160, 80, 40 |
| 1000 Hz  | 1000, 500, 250, 125, 40 |

Notably **1000 → 80 is rejected** (ratio 12.5), as are 1000 → 160 and 1000 → 320.
For Tindeq-compatible reporting from a 1000 Hz ADC, use `report-rate-250`.

### Defaults and packet sizing

`report-rate-native` — report at the ADC rate, ratio 1 — is the default, so **every
build behaves exactly as it did before the resampler existed**. The default build
(HX711) resolves to 80 Hz, which is what a real Progressor reports at.

`SAMPLES_PER_PACKET` derives from the **report** rate (not the ADC rate), targeting
~16 packets/s and capped at 22 so a packet still fits one ATT notification
(22 × 8 + 2 = 178 bytes, inside iOS's 182-byte payload).

| Report rate | Samples/packet | Packets/s | Latency | Queue depth |
| ----------- | -------------- | --------- | ------- | ----------- |
| 40 Hz  | 2  | 20   | 50 ms   | 10 |
| **80 Hz** (default) | **5** | **16** | **62.5 ms** | **8** |
| 90 Hz  | 5  | 18   | 55 ms   | 9  |
| 125 Hz | 7  | 17.9 | 56 ms   | 9  |
| 160 Hz | 10 | 16   | 62.5 ms | 8  |
| 250 Hz | 15 | 16.7 | 60 ms   | 9  |
| 320 Hz | 20 | 16   | 62.5 ms | 8  |
| 330 Hz | 20 | 16.5 | 60.6 ms | 9  |
| 350 Hz | 21 | 16.7 | 60 ms   | 9  |
| 500 Hz | 22 | 22.7 | 44 ms   | 12 |
| 1000 Hz| 22 | 45.5 | 22 ms   | 23 |

Const assertions pin 80→5, 90→5, 320→20, 330→20, 350→21 and 1000→22 so the shipped
configurations cannot drift, and pin every queue depth in the last column for the
same reason. 350 Hz is the last rate below the ATT cap: 352 (16 × 22) is where the
cap starts deciding the packet size instead of the target packet rate.

**API compatibility:** the real Tindeq Progressor reports at 80 Hz and third-party
apps are written against that. Treat anything above as opt-in and verify it — see
[`docs/testing/phone-apps.md`](docs/testing/phone-apps.md).

### Queueing

There are **two** `embassy_sync::Channel` ring buffers, not one, and the split is
what makes "measurements may be dropped, command responses may not" a structural
property rather than a rule someone has to remember.

- **Measurements** — lossy. The send is non-blocking and discards the *oldest*
  queued packet under backpressure, counting the drops. Blocking would stall the
  acquisition loop, and because timestamps come from a counter rather than a
  clock, a stall would emit contiguous timestamps across a discontinuous signal —
  silently time-compressing the waveform. Dropping makes the loss visible as a
  timestamp gap instead, which the test client detects.
- **Control responses** — lossless, 4 deep, blocking send. They answer a specific
  request, so a dropped one looks to the app like a command that did nothing. The
  notification task `select`s control first, so a battery reply polled *during* a
  measurement goes out ahead of the backlog instead of behind half a second of it.

The measurement depth is derived from the report rate to hold a constant **~500 ms**
of backlog (`rates::DATA_POINT_QUEUE_DEPTH`), not a constant packet count: eight
packets is 500 ms at 80 Hz but only 176 ms at 1000 Hz, short enough that ordinary
link transients — a phone starting a scan, a Wi-Fi coexistence burst — start costing
samples. The default build is unaffected, still 8.

Half a second is also the ceiling. There is nothing to retransmit: BLE's link layer
already retries every PDU until acked, so the only loss is the drop the firmware
chose. Releasing a packet later would plot it behind newer data and push the whole
backlog further out — for live force telemetry a gap is honest and late data is not.
If you ever need genuinely lossless capture at 1000 Hz, that is on-device logging to
flash plus a download, not a deeper queue.

## Test mode (mocked ADC)

A supported, first-class feature — documented, host-tested and built in CI — for
validating the software end of the system with **no load cell and no ADC attached**.

It cannot be enabled by accident: `test-mode` counts as a **sensor selection**, so
it is mutually exclusive with every `sensor-*` feature. Adding the flag to a
default build is a compile error; you have to drop the real sensor explicitly.
Startup also logs a banner at `error` level, and the status LED shows magenta.

Three concessions to the bench, all `cfg`-gated so production builds are unchanged.

**The battery.** A board running test mode has no battery, so its divider input
**floats** — this one read 1492 mV, which apps display as a dead battery and at
least one treats as a reason not to start measuring at all. Test-mode builds
therefore report a nominal **4100 mV** for any reading below 2000 mV (logged at
`warn`), and never power the device down on a battery reading. A test-mode board
with a real pack still reports that pack.

**The idle timeout does not sleep.** `sleep_deep(&[])` arms no wake source and
takes USB Serial/JTAG down with it, so an idle bench board vanishes from the air
*and* the debugger until a human presses reset — it cost three resets in one
session before this changed. A test-mode build logs
`TEST MODE: idle for … staying awake` and resets its own activity timer instead.
Same reasoning as the battery: on a board that exists to be tested, a sleep nobody
asked for costs a physical unplug.

**A client's explicit `Shutdown` (`0x6E`) no longer powers the device off**, in
any build. app.crimpdeq.com sends it as disconnect cleanup, so obeying it
literally stranded the device. It now stops any measurement and leaves the device
idle; `ON_SHUTDOWN` in `crates/firmware/src/main.rs` restores the literal
behaviour for a build with no physical switch. See ISSUES.md §1.

```bash
cd crates/firmware

# Simplest: mock at 80 Hz, reporting at 80 Hz
cargo +nightly run --release --no-default-features \
  --features board-xiao-nrf52840,test-mode,status-led

# 1000 Hz acquisition decimated 4:1 to a 250 Hz report rate
cargo +nightly run --release --no-default-features \
  --features board-xiao-nrf52840,test-mode,mock-rate-1000,report-rate-250,status-led
```

The mock implements the same `LoadCell` trait as the real drivers and generates
**raw counts** through the inverse calibration, so tare and calibration commands
drive the real flash-backed `Calibration<S>` path and the same resample chain — not
a parallel one.

### Waveforms

| Shape | Selector | Description |
| ----- | -------- | ----------- |
| Constant | 0 | Steady load at `offset` |
| Sine | 1 | `offset + amplitude·sin(2πft)` |
| Ramp | 2 | Sawtooth, `offset` → `offset + amplitude` |
| Step | 3 | Square wave between the two levels |
| Chirp | 4 | Linear sweep `frequency` → `chirp_end` over `period` |
| Hangboard | 5 | Rise → plateau with 9 Hz tremor and fatigue sag → release → rest |
| Table | 6 | Linear replay of an embedded `(ms, kg)` curve |
| Critical force | 7 | 7 s pull / 3 s rest × 24 reps, peak force decaying to 60% |

Defaults: **hangboard**, `offset` 25 kg + `amplitude` 20 kg (so a 45 kg peak),
`period` 10 s, noise ±0.05 kg — a 7-on/3-off repeater.

It was a sine, which exercised the dynamic range but was a poor thing to meet
first: a sine spends half its cycle below its own mean, and the firmware's boot
tare zeroed against that mean, so a freshly flashed board plotted a curve
swinging to −30 kg. Apps read that as broken. A repeater rests at zero and pulls
positive, which is the shape climbing apps are built to draw, and it exercises
the rise rate the peak-RFD path measures.

Two supporting changes, both `test-mode` only:

- **No boot tare.** A real cell boots unloaded, so taring against it is correct.
  The mock boots mid-waveform, so its `tare()` adopts the generator's own output
  as zero and shifts every reported load by whatever the waveform happened to be
  doing. Skipping it makes reported kilograms equal generated kilograms, which is
  the point of a mock. An explicit tare from an app is untouched.
- **The waveform restarts on `StartMeasurement`.** Joining a free-running
  generator means a run can open halfway up a plateau — different every time, and
  nothing like a pull. Starting from the top of the cycle makes runs begin at rest
  and makes two runs of the same waveform comparable.

Both now happen through `LoadCell::start_run()`, which the measurement loop calls
on the epoch change for **every** sensor. The same call resynchronises the mock's
pacer, which is what stops an idle gap being replayed as a burst — see "Fixed this
session" below for why that mattered.

Measured on hardware after the change: **−0.05 … 46.73 kg** (the floor is noise,
the peak is 45 kg plus tremor), against **−30 … +3 kg** before.

**Critical force** is the protocol test: each rep rises in ~0.4 s (≈170 kg/s peak
RFD, in the range a real maximal pull produces), holds for 7 s with tremor, releases,
then rests 3 s. Peak force decays exponentially across reps toward 60% of the first,
which is the fatigue curve the test exists to measure; after 24 reps it restarts.

### Changing the waveform at runtime

Reflashing to change a waveform is painful, so waveform, amplitude, offset,
frequency, chirp end, period and noise are all settable live over **vendor control
opcode `0x7F`**. The rates stay compile-time — they size buffers and are the thing
being tested as a *build* configuration.

The opcode is compiled out entirely when `test-mode` is off: the `ControlOpCode`
enum has no such variant, so `0x7F` falls through the existing unknown-opcode path
and the production API surface is byte-identical.

```bash
cargo run -p crimpdeq-hil -- info                                 # is this a test build?
cargo run -p crimpdeq-hil -- waveform --shape sine --frequency 3 --amplitude 20 --offset 0
cargo run -p crimpdeq-hil -- measure --seconds 20 --frequency 3   # did the tone survive?
cargo run -p crimpdeq-hil -- waveform --shape critical-force --amplitude 45 --noise 0.3
cargo run -p crimpdeq-hil -- matrix                               # sweep every waveform
```

By hand in nRF Connect, write to the Control Point: `7F0101` selects sine, `7F09`
asks the device to report its configuration. Full byte tables are in
[`docs/testing/nrf-connect.md`](docs/testing/nrf-connect.md).

## Status LED

**One feature per light**, because each is its own peripheral, its own pins and its
own brightness. `status-led-external` drives the WS2812-family LED on D6/P1.11
through PWM0/EasyDMA at 800 kHz, capped at 24/255 because an addressable part at
full white draws more than the rest of the board put together.
`status-led-onboard` drives the XIAO's built-in active-low channels (red P0.26,
green P0.30, blue P0.06) on PWM1: 255/255 for a brief flash, 64/255 for a colour
that stays lit. The PWM is switched off while the light is dark. `status-led` enables both and is the default; enabling neither
gives `platform::NoIndicator`.

**A production board that fits only the built-in LED should build
`status-led-onboard`.** Nothing breaks with the external feature on and no LED
attached — PWM0 disables itself between frames and the pin idles low — but the
image carries the WS2812 encoder, holds PWM0, and drives D6 into open air 30
times a second. More to the point, the two lights shared one brightness until
they became separate types, so the external LED's current cap dimmed the *only*
indicator on a board that had no external LED.

The status→colour mapping, the animation phase and the test-mode overlay live in
`crimpdeq_core::platform::light` (`Lights` and `Fanout`) and are host-tested.
They used to sit inside the board's PWM driver, which is the same shape as
[`ISSUES.md`](ISSUES.md) §6 — the heavily tested colour model was innocent and the
untested code three layers below it was at fault. See
[`docs/hardware/status-led.md`](docs/hardware/status-led.md).

**The wire format is `crates/boards/nrf52840-xiao/src/ws2812.rs`**, shared with
the bench diagnostic so both drive the same encoder. Every sequence word carries
the nRF PWM **polarity bit**, and a block of `const` assertions enforces that:
without it the waveform is inverted, the 80 µs latch window is held *high*, the
part never decodes a frame, and nothing anywhere reports an error because every
value is still legal. That is exactly what shipped until it was found — see
[`ISSUES.md`](ISSUES.md) §6, which is worth reading before touching either LED,
because the same one bit had the onboard channels showing complementary colours
and the two symptoms look nothing alike.

**Check an LED with `led-self-test`, not with the firmware.** It drives both
indicators directly, needs no BLE, no sensor and no console, and returns itself
to the bootloader when done:

```bash
cargo run -p crimpdeq-hil --bin flash -- --bin led-self-test
```

Three passes of: onboard RGB (red/green/blue/white, no wiring needed), a dark
gap, then the external LED through the same PWM0/EasyDMA path the firmware uses.
Its module docs carry the diagnosis order for the external LED — wiring and
power, then channel order, then bit timing, then the latch gap — each written so
it rules out the next.

| State | Colour |
| ----- | ------ |
| Booting | white, fast blink |
| Advertising | blue, 100 ms flash every second |
| Connected, idle | green, 100 ms flash every second |
| Measuring | green → yellow → red; hue **and** brightness track the load |
| Low battery | amber, double blink |
| Fault | red, double blink |
| Deep sleep | off |

**Test mode is an overlay, not a state.** One magenta frame in every eight; the
other seven show the state above. So a mocked board flickers magenta about four
times a second between the green or blue flashes, and a production build shows the
table unmodified.

It used to force every non-measuring state to solid magenta. That made the mock
unmistakable but erased the difference between **advertising** and **connected** —
the two states you most need to tell apart when a link is flapping — so a
connection dropping repeatedly looked identical to a device sitting idle. The LED
is a diagnostic instrument, and an instrument that hides the variable under test is
worse than no instrument. See [`ISSUES.md`](ISSUES.md) §2 for what it found once
fixed.

The colour model lives in `crimpdeq_core::status` and is host-tested — including a
test that no operational state can ever collide with the test-mode magenta.
The external LED is capped at 24/255 (~2–3 mA); both are blanked before deep
sleep, which is why "off" and "stranded in deep sleep" look the same.

## Building for production

The default feature set is a **bring-up** configuration. For a device that runs on
its battery, pick the sensor and the lights explicitly. For example, an HX711 with
only the onboard RGB (swap the sensor features for your converter):

```bash
cd crates/firmware
cargo build --release --no-default-features \
  --features board-xiao-nrf52840,sensor-hx711,status-led-onboard,usb-diag
```

Or an ADS1220 in turbo mode:

```bash
cd crates/firmware
cargo build --release --no-default-features \
  --features board-xiao-nrf52840,sensor-ads1220,ads-rate-350,status-led-onboard,usb-diag
```

What differs from the default set, and why:

- **`usb-diag` can stay.** It used to hold HFXO on for USBD for the life of the
  program — by far the largest avoidable draw in the image. The request is now
  held only while USB power is present (`usb_diag::usb_power_task`), and safe mode
  only parks the board when USB power is present too, so on battery the console
  costs a 1 Hz watchdog feed and nothing else. Leaving it in keeps the console,
  retained panics and button-free flashing whenever the device is plugged in.
  Drop it only if you want the smallest possible image.
- **`status-led-external`.** Nothing breaks with the WS2812 feature on and no LED
  fitted, but the image carries the encoder, holds PWM0, and drives D6 at 800 kHz
  into open air 30 times a second.

Also check before shipping: the device must be **calibrated**. A board on its
driver's default factor logs `UNCALIBRATED` at boot and reports kilograms scaled
from an assumed cell — plausible numbers, uniformly wrong, and nothing downstream
can tell.

### Unused drivers already cost nothing — measured

`crimpdeq-core` declares all three sensor modules unconditionally, which looks
like every image carries every driver. It does not. The drivers are generic over
their bus, so a driver that is never instantiated is never monomorphised and no
code is emitted for it. Read out of the ELF symbol table:

| Build | `.text` + `.rodata` + `.data` | hx711 | ads1220 | nau7802 | ws2812 |
| ----- | ----: | ----: | ----: | ----: | ----: |
| `sensor-hx711,status-led-onboard` | 175,232 | 854 B | **0** | **0** | **0** |
| `sensor-ads1220,ads-rate-350,status-led-onboard` | 180,460 | **0** | 1,184 B | **0** | **0** |
| the same, `status-led` (both lights) | 182,172 | — | — | — | 292 B |

So gating the modules behind `sensor-*` features would remove **zero bytes**,
while adding a feature-matrix dimension that `cargo test` — which needs all three
drivers compiled to test them — would have to work around. Not worth doing. The
one thing that *does* show up is the external LED, which is why
`status-led-external` is a separate feature.

Re-measure with the ELF section and symbol tables rather than the file size:
the on-disk ELF is ~4 MB and almost all of that is debug info.

Still open and *not* handled by a build flag: System OFF arms no wake source, so
once the idle timeout powers the device down (4 minutes with no client connected
and nothing measuring), it needs the power switch or the reset button to come
back. See [`ISSUES.md`](ISSUES.md) §1.

## Hardware / wiring

Connection manuals (LiPo + XIAO nRF52840 + ADC + load cell) live
in [`docs/hardware/`](docs/hardware/README.md), plus
[`status-led.md`](docs/hardware/status-led.md) for the indicator LED.

## Testing and flashing

- [`ISSUES.md`](ISSUES.md) — **known defects**, one section each so any can be
  raised upstream on its own. Read this before diagnosing odd behaviour: the
  symptoms are written up with the capture that proves them, one disproved
  hypothesis is kept so it is not re-investigated, and §3 is kept after being
  fixed because the cause was nowhere near where the symptom pointed.
- [`docs/flashing-xiao.md`](docs/flashing-xiao.md) — build, flash layout, external
  SWD flashing with `probe-rs`, and how to turn `defmt` logging on.
- [`docs/testing/nrf-connect.md`](docs/testing/nrf-connect.md) — driving the device
  by hand: advertising layout, UUIDs, the exact hex for every command, and how to
  decode a notification byte by byte.
- [`docs/testing/phone-apps.md`](docs/testing/phone-apps.md) — Tindeq and Frez Dyno
  checklists, and what breaks as the report rate rises above 80 Hz.
- [`docs/testing/tindeq-api-audit.md`](docs/testing/tindeq-api-audit.md) — where the
  implementation conforms to the published Progressor API and where it deviates.
- [`crates/hil/`](crates/hil/README.md) — the hardware-in-the-loop suite and the
  `crimpdeq` BLE client: measures the observed report rate, timestamp jitter,
  dropped packets and whether a generated tone survives the resampler.

`measure` also reports the run's **first timestamp**, and `--settle-ms 0` turns
off the 400 ms window that otherwise discards a run's opening. The default settle
exists to drop whatever `btleplug` buffered before the run, but it also hides the
origin — so with a settle in play the report says the number is not the origin,
rather than printing it as though it were. That distinction is what separated a
real pacing defect from a delivery race:

```bash
cargo run -p crimpdeq-hil -- measure --seconds 3 --settle-ms 0
```

## Roadmap (multi-sensor support)

Delivered as a stack of small branches off `main`, **restructure first**:

1. **`feat/workspace`** (this branch) — move the firmware into `crates/firmware`, add the
   host-testable `crates/core` crate, and bootstrap it with the smallest real extraction
   (`battery::battery_mv_from_adc`, which the firmware's battery task now calls). CI splits
   into a host `core` job (flag-free `cargo test`) and a chip `firmware` job. Firmware
   behavior is unchanged.
2. **`feat/core-calibration`** — extract the load-cell `calibration` logic (least-squares
   fit, raw→kg conversion, and the persisted blob over `embedded-storage`) into
   `crates/core` with host tests; the firmware's HX711 driver delegates to it. Behavior
   identical.
3. **`feat/board-features`** — historical ESP board selection work. On this branch,
   `board-xiao-nrf52840` is the sole board feature. A `board` module remains the single
   place GPIOs are named.
4. **`feat/sensor-nau7802`** — introduce a `LoadCell` trait and a NAU7802 (I2C) driver in
   core with mock-I2C tests; the firmware dispatches on the selected sensor. Compile-time
   sample rate (`nau-rate-80`/`nau-rate-320`).
5. **`feat/sensor-ads1220`** — ADS1220 (SPI) driver with a ratiometric reference + mock-SPI
   tests; compile-time sample rate (`ads-rate-90`/`ads-rate-1000`).

6. **`refactor/controller-layers`** (this branch) — split the controller from the
   application. `crimpdeq-core` gains `platform/` (the ports) and `app/` (the policy
   loops written against them); `crates/boards/nrf52840-xiao` takes every peripheral; the
   binary drops to ~200 lines and names none. Host tests 138 -> 288.

Each sensor is selected at compile time by a mutually-exclusive `sensor-*` feature. The
default build is XIAO nRF52840 + HX711 + both status LEDs.

7. **`refactor/controller-layers`, continued** — finish the abstraction. The
   board stops naming *drivers* and exposes buses; the binary composes them. The
   HX711 joins its siblings in `crimpdeq-core`, generic over `embedded-hal`
   pins — an earlier version of this guide said it would stay board-native
   because its microsecond timing and critical sections were device-specific.
   That was wrong: `critical-section` is a portable interface, two GPIOs are two
   GPIOs, and leaving it out meant the *default* sensor was the only one with no
   host coverage. Host tests 288 -> 314.

8. **`refactor/controller-layers`, continued** — accuracy, turbo, and one light
   per light. Seven commits, all host-verified, **none of them yet run on
   hardware**:

   - **`fix(battery)`** — the divider was passed as the integer `3`, but the
     XIAO's is 1 MΩ/510 kΩ = 1510/510 = 2.96078, so every reading came out
     **1.32% high** and the low-battery cutoff fired at a true 3257 mV. The
     conversion now takes the two resistors, which makes the defect
     unrepresentable. Also 4096 rather than 4095 for the SAADC's full scale,
     `Time::_40US` (the divider's ~338 kΩ source impedance needs ≥20 µs and
     embassy defaults to 10, so every reading was biased *low*), and the offset
     calibration that was never called.
   - **`docs(ads1220)`** — REFP0, REFN0, AVDD, CLK and the cell's own four wires
     appeared nowhere in `docs/`, while the driver hard-requires an external
     ratiometric reference.
   - **`feat(ads1220)`** — turbo mode at **350 SPS, reported 1:1**.
   - **`feat(calibration)`** — per-driver default factors; the ADS1220's is
     derived rather than inherited, and a board on a default now says so at boot.
   - **`refactor(led)`** — one `RgbTarget` per light, each with its own
     brightness.
   - **`perf`** — removed ~765 µs/frame of LED busy-wait and made the ADS1220's
     DRDY wait a port so the board can use GPIOTE.
   - **`fix`** — `flush_partial` dropped its eviction count on the floor.

   Host tests 314 -> 333.

9. **`claude/latest-version-branch-giq541`** — fixes from a review for use on a
   real device. All host-verified and built across the configurations CI checks,
   **none yet run on hardware**:

   - **`fix(storage)`** — calibration writes go through `nrf_mpsl::Flash` inside
     an MPSL timeslot instead of a direct NVMC erase that stalled the radio's
     interrupts for ~85 ms (ISSUES.md §7).
   - **`fix(boot)`** — safe mode only when `usb-diag` is built in **and** USB
     power is present; otherwise a failed boot retries normally
     (`BootDecision::Recovered`, ISSUES.md §8).
   - **`fix(usb-diag)`** — HFXO is held for USBD only while USB power is present,
     so `usb-diag` can ship on a battery device.
   - **`fix(sleep)`** — a connected client holds off the idle timeout
     (ISSUES.md §4).
   - **`build`** — `LIBCLANG_PATH` is no longer pinned to a machine-local path.

   Host tests 336 -> 338 in `crates/core`.

10. **`claude/relaxed-maxwell-6t671r`** — battery life. All host-verified and
    built, **none yet run on hardware**, and every saving is an estimate:

    - **`perf(power)`** — the DC/DC converter (`REG1`) instead of the LDO.
    - **`feat(ads1220)`** — `PSW` set, so a bridge returning through AIN3/REFN1 is
      off whenever the converter is. Needs the wiring in
      [`ads1220.md`](docs/hardware/ads1220.md); harmless without it.
    - **`feat(measurement)`** — the sensor rests after 30 s with nothing to read
      (`Policy::rest_sensor_after_ms`). ADS1220 only; `sensor::REST_AFTER_MS`
      says why the others are not.
    - **`feat(led)`** — waiting states flash instead of staying lit.
    - **`feat(power)`** — charge at 100 mA instead of the board's default 50 mA.
      Not a saving, just a shorter charge. To check: battery current while
      charging from below ~4 V, which should be about 100 mA.

    Host tests 338 -> 347 in `crates/core`.

## Current state, open defects and open questions

Branch `refactor/controller-layers` carries the controller/application split and is
pushed; `claude/latest-version-branch-giq541` adds step 9 on top, and
`claude/relaxed-maxwell-6t671r` step 10. Host tests: **347** in `crates/core` plus **9** in
`crates/layering`; all eighteen firmware configurations build and are clippy clean
at `-D warnings`, and both bench binaries build (they did not, until now).

**Everything in step 8 above is host-verified only.** The battery arithmetic, the
350 SPS turbo configuration, the per-light brightness split and the GPIOTE DRDY
wait have not been on a board. The bench steps that would settle them are the
ones no automated suite can stand in for: a known voltage on BAT against the
`SAADC battery raw` debug line, and an ADS1220 actually wired up.

The refactor landed in six steps, each committed on its own and each gated on
hardware at 25/25 with **no HIL test edited** — which is what makes "behaviour
unchanged" a measurement rather than a claim. The default test-mode image grew
3.1% overall (204,204 -> 210,628 bytes), almost all of it the `.text` cost of
cross-crate inlining lost at the board boundary under thin LTO.

On nRF52840 hardware, as of the second session: **the port works.** 25 of 25 HIL
tests pass in the default 80 Hz configuration, and `measure` reports 80.00 Hz
with zero jitter, zero gaps and zero malformed packets — matching the ESP32-C3
reference numbers exactly.

Two things to know before running the suite here:

- **The HIL harness cannot flash this board yet.** `board::provision()` shells
  out to `probe-rs run` and reads RTT, which is the ESP32-C3 path; the nRF52840
  board has no SWD probe. Run it against an already-flashed board with
  `CRIMPDEQ_HIL_NO_FLASH=1`, and see `HANDOFF_NRF52840.md` for the fix — the
  harness should take the controller type and dispatch to the DFU + USB-console
  path that `--bin flash` and `--bin monitor` already implement.
- **The first boot after a flash lands in safe mode** when USB is attached,
  because the retained record survives DFU with `BOOT_IN_PROGRESS` set. (On
  battery, or without `usb-diag`, it boots normally instead — ISSUES.md §8.) Clear it with
  `cargo run -p crimpdeq-hil --bin monitor -- --send clear`.

[`HANDOFF_NRF52840.md`](HANDOFF_NRF52840.md) carries the detail and the ordered
next steps. Read it before touching this port.

### Open defects

**[`ISSUES.md`](ISSUES.md) is the list**, one issue per section, each written to be
raised upstream on its own with its capture or failing test attached. Currently:

1. **A client's Shutdown command stranded the device** — **fixed**. `0x6E` now
   stops measuring and idles instead of entering System OFF (`ON_SHUTDOWN` in
   `main.rs`). System OFF still arms no wake source, so the idle timeout's power-off
   still needs the switch or reset.
2. **Every StartMeasurement is immediately followed by StopMeasurement** —
   *confirmed*. The link is healthy and every command arrives; the client cancels
   the run before it can report. This is what "the board ignores my Measure
   click" actually is. An earlier connection-churn hypothesis was disproved by
   instrumenting the connection `select`; ISSUES.md records it as superseded so
   it is not re-investigated.
3. **A run's timestamps do not start at zero** — **fixed**, root cause below;
   ISSUES.md §3 carries the full account. Test-mode only: it was the mock's
   pacer, and no production build could reach it.
4. **The idle timeout ran while connected** — **fixed**. A connected client now
   counts as activity; the timer restarts from the disconnect.
5. **`decimate-25` sheds ~15% of its packets** — *confirmed, not root-caused*.
   The resampler is exonerated; the device's own queue overruns at 20 packets/s
   while `fast` sustains ~45. Found by running the last unrun configuration.
6. **Both status LEDs had inverted PWM polarity** — **fixed**. One bit in every
   sequence word, legal either way, so nothing errored: the external LED's data
   line sat high and never latched, and the onboard channels showed
   complementary colours. Kept in the file because the two symptoms look nothing
   alike and because the diagnostic that should have caught it could not compile.
7. **Calibration writes erased flash underneath the radio** — **fixed, not yet on
   a board**. Writes now go through an MPSL timeslot.
8. **One panic left the device dead until all power was removed** — **fixed**.
   Safe mode only parks the board when a host could use it.

Keep that file honest: it distinguishes confirmed from hypothesised, and says
where a cause is not yet established rather than guessing.

### Inherited fix: the mock's pacer replayed every missed tick

The defect that read as "a run's timestamps do not start at zero" was never in
the resampler. `Decimator::reset()`, the epoch bump and the loop's reset branch
were all doing exactly what they said. The fault was in how the mock was paced.

`TickerPacer` used embassy's `Ticker`, whose `next()` advances its deadline by
one period per tick and **never skips a missed one**. The measurement loop polls
the pacer only while a run is active, so every second spent stopped left
`ADC_RATE_HZ` ticks already due. The next run read them back to back, as fast as
the CPU could synthesise samples — no `await` ever suspending, because every
deadline was already in the past.

Measured on the earlier XIAO ESP32-C3 target at 320 Hz: a 30 s pause made the next run dump ~9600 samples
in under a second, overrun the packet queue, log **2928 dropped packets blamed on
BLE**, and open its timeline 6 439 062 µs from zero. Every downstream assertion
still passed, because counter-derived timestamps stay perfectly spaced however
fast the samples behind them arrive. It is mock-only: real drivers wait on DRDY
and no supported converter has a FIFO to hand back a backlog.

The fix has three parts, and the shape of it matters more than the patch:

- **`LoadCell::start_run()`**, a provided method defaulting to a no-op. The run
  boundary is now part of the sensor interface rather than a `#[cfg(test-mode)]`
  call to `restart_waveform()`. The firmware knew when a run started; it just had
  no general way to say so.
- **`Pacer::reset()`**, *required*, not defaulted. A pacer owns a clock and stops
  being polled between runs; what to do about that gap is not a decision anyone
  should make by omission.
- **`paced::Schedule`** in `crates/core` holds the deadline arithmetic, clock-free
  and host-tested. `next_deadline()` **drops** missed ticks instead of replaying
  them and is always strictly in the future, which is what keeps the caller's wait
  a real suspension point. `TimerPacer` in the firmware supplies only "sleep until
  this instant" via `Timer::at`.

Previously verified on ESP32-C3 hardware at 320 Hz: a 10 s run after a 30 s idle went from 2960
samples to 3180, back-to-back runs deliver a full 3200, and no drop warning
appears at any run boundary.

**What remains is much smaller and is not the same bug.** With `--settle-ms 0`,
four consecutive 1000 Hz runs reported first timestamps of 22500, **500**, 22500,
22500 µs. The 500 µs run is the contract exactly, so the device's origin is
right; what varies is whether the *opening packet is delivered*. When it is not,
exactly one packet is missing, with no drop counted on the device and no gap in
the capture. That race is in the subscription path — peripheral stack, Windows or
`btleplug` — and was **not** root-caused. `a_run_starts_its_clock_from_zero`
therefore tolerates one packet and says so; the bound still fails hard on the
original defect, which opened runs ~2060 samples — a hundred packets — late.

**Why it hid for so long, which is the transferable part.** It survived 24 green
tests because **every other timing assertion measures *spacing*, and spacing is
blind to the origin**: a run beginning at 250 s is perfectly spaced, monotonic
and jitter-free. Worse, the drop counter *did* fire — it just blamed BLE, which
was innocent. When adding timing coverage, ask what an assertion cannot see; when
reading a diagnostic, ask whether it can distinguish the thing it names from the
thing upstream of it. The protocol-side view is in
[`docs/testing/tindeq-api-audit.md`](docs/testing/tindeq-api-audit.md) §8.

### Decisions waiting on the maintainer

These are behaviour changes with real tradeoffs, deliberately **not** made unasked.
The sleep entry below still applies to **production** builds; test mode no longer
sleeps on an idle timeout at all.

- **System OFF arms no GPIO wake source**, so reset, SWD, or a power cycle is
  required. Defensible on the shipped product, which has a physical switch, but
  bench testing without an SWD probe requires touching the board. See audit §2b.
  Reachable only through the idle timeout on a production build: a client's
  `Shutdown` now idles (ISSUES.md §1), and a connected client holds the timer off.
- **An idle-connection disconnect** would answer "how do I stop one app hogging the
  device". BLE has no way for a second central to steal a link, and single-client
  is the right model here (measurement state, tare and RFD are global), so the only
  lever is the peripheral dropping a client that has sent nothing for N minutes.
  The supervision timeout (4 s) already covers a *crashed* app; it cannot help
  against a live-but-idle one, which is what a browser tab holding a Web Bluetooth
  handle looks like.

### Verified on hardware, and what could not be

On the nRF52840, BLE, the protocol and the resample chain are verified in test
mode (25 of 25 HIL tests at 80 Hz, see above), and both RGB LEDs are verified.
Battery scaling, System OFF, calibration *writes* (only reads have been seen
working), USB power switching, and each physical ADC path still need bench
validation.

The inherited application/protocol behavior was confirmed on a XIAO ESP32-C3 in test mode, including through the real
[app.crimpdeq.com](https://app.crimpdeq.com/) client over Web Bluetooth: reported
battery 4100 mV, firmware version, 81.0 Hz observed, 5 samples/packet, live plotting.

Since then, across the rate ladder:

- **80 → 80 (`default`).** The full HIL suite, 25 of 25 — the shipped shape, and
  the one third-party apps are written against.
- **320 → 160 (`decimate-2`) and 1000 → 250 (`decimate-4`).** 25 of 25 each. These
  are the first configurations with a ratio above 1 to run since the pacer change,
  so they are what actually exercises the decimator's averaging path rather than
  passing samples straight through.
- **320 → 320 (native).** 320.00 Hz observed, spacing 3125.0 µs with a 3125..3125 µs
  range, zero jitter, zero gaps, zero malformed packets, and a 3 Hz tone recovered
  at 3.001 Hz / 20.000 kg.
- **1000 → 1000 (`fast`).** The full HIL suite, 25 of 25, at 22 samples/packet and
  ~45 notifications a second — the deepest queue and the most likely config to drop
  packets. Also driven through **app.crimpdeq.com and the Frez app**, both working.

Still unverifiable here, and worth saying plainly rather than assuming:

- **The low-battery warning path.** Needs a real pack discharging below 3.3 V; the
  bench board reads a floating ~1400 mV.
- **Whether the `0x02` peak-RFD payload matches a real Progressor.** The layout is
  inferred — the published API names the response code but not its contents.
- **Absolute force accuracy.** The load cell is mocked by design; the resample
  chain and protocol are what these tests cover.
- **The HX711 conversion path.** The driver moved into `crimpdeq-core` and has
  ~23 host tests against mock pins, and the `sensor-hx711` image boots,
  initialises and advertises on hardware. But the bench board runs test mode
  with a mocked cell, so a green HIL run does not exercise this driver at all.
  The polled readiness wait, the gain pulses and the 24-bit read against a real
  part need an HX711 wired to D2/D3.

**Now verified, and it was not working:** both status LEDs. See ISSUES.md §6 —
every PWM sequence word had the polarity bit clear, so the external WS2812's
data line sat high and never latched, and the onboard RGB drove every channel
to its complement. The external LED now cycles correctly under `led-self-test`
and the onboard channels light the colour they are asked for.

### The bench work this branch now needs

All of steps 8, 9 and 10 are host-verified only. In the order that unblocks the most:

0. **A calibration round trip, and the battery draw.** Connect, add two
   calibration points, disconnect, power-cycle, and confirm `GetCalibration`
   returns the new factor and the boot log has no `UNCALIBRATED`. Then, on
   battery with USB unplugged, measure idle current with `usb-diag` in the build
   and compare against the same build without it; they should match.

1. **The battery arithmetic, against a known voltage.** No LiPo required and a
   bench supply is *better*: unplug USB, feed the BAT pads 4.20 / 3.70 / 3.20 V,
   and compare a meter against `SAADC battery raw: N` (`DEFMT_LOG=debug`, or the
   USB console) and what `cargo run -p crimpdeq-hil -- info` reports. 3.20 V also
   exercises the low-battery warning, which a real pack cannot reach without
   hours of discharging. Build **without** `test-mode`, or stay above 2000 mV —
   below that a bench build substitutes 4100 mV and you are measuring the
   substitution. Agreement within ~1% closes it out; a consistent offset means
   the acquisition time is still short or the fitted resistors differ from the
   published pair.
2. **The ADS1220 at 350 SPS turbo**, following
   [`docs/hardware/ads1220.md`](docs/hardware/ads1220.md). Bring up at
   `ads-rate-90` first. `measure --seconds 10 --settle-ms 0` should report
   350.00 Hz, 21 samples/packet and a first timestamp of 1428 µs.
   Then the resting bridge: connect, wait 30 s, and E+ to E− should drop from
   ~3.3 V to ~0 V and come back when a run starts. Compare the zero just before a
   rest and just after waking: a shift is the cell warming up, and says whether
   30 s is the right wait. Measure battery current in both states.
3. **Both lights, on the four feature combinations**, with `led-self-test` and
   then an onboard-only firmware image. Check that the onboard light is fully dark
   between flashes: it is active low, and the pins are plain GPIO at that point.
4. **That the battery read still does not disturb BLE.** It does not today —
   `Saadc::sample()` suspends on the END interrupt and the SAADC IRQ sits below
   MPSL's — but the LED busy-wait fix changes the only real spin in that path, so
   it is worth one `fast` run (1000 → 1000 Hz, ~45 notifications/s, the least
   tolerant configuration) before and after. Shorten
   `app::battery::SAMPLE_INTERVAL_MS` to 2000 for the run and any perturbation
   shows up on a 2 s period.

### Deferred, and why — pick these up next

These are *unrun checks and one open question*, not known failures. None is
blocking, and none should be written up as passing until someone runs it.

- **`decimate-25` (1000 → 40) has now been run, and it fails 2 of 25** — see
  [`ISSUES.md`](ISSUES.md) §5. The resampler is *not* the problem, which is what
  this configuration existed to test: 40.00 Hz exactly, 25000 µs spacing, zero
  jitter, and a first timestamp of 12500 µs, which is the contract exactly. What
  fails is delivery — the device produces 20 packets/s and sheds ~15% of them,
  and its own counter says the queue filled faster than it drained. Not
  root-caused: the obvious per-connection-event explanation does not survive
  `fast` sustaining ~45 notifications/s at 25 of 25.
- **Test mode refusing the idle deep sleep.** Circumstantially confirmed — a
  test-mode board sat over twenty minutes idle on USB where the old build
  stranded itself twice in one session — but the `TEST MODE: idle for … staying
  awake` warning itself has still not been *seen*. Catching it needs the board
  genuinely untouched for over four minutes with RTT attached. Connecting from an
  app does not test it: a connection is activity, activity resets the timer, and
  the old behaviour would look identical.
- **The one-packet delivery race is not root-caused.** Roughly one run in four
  loses its opening notification, with no drop counted on the device. Whether
  that is the peripheral's stack, Windows, or `btleplug` is unknown; it is
  tolerated by the test, not explained. A capture on a second host — or a Linux
  BlueZ run — would say which side owns it.

### Working with the hardware

- **No SWD probe is attached to the nRF52840 board, and the chip has no USB
  Serial/JTAG peripheral** — the free `esp-println` channel the ESP32-C3 build
  relied on does not exist here. The replacement is the firmware's own USB CDC
  console (`crates/boards/nrf52840-xiao/src/usb_diag.rs`, feature `usb-diag`), read from the
  host with `cargo run -p crimpdeq-hil --bin monitor`. It comes up *before* the
  SoftDevice, retains panics across a reset, and reports a hang through a
  watchdog armed before `embassy_nrf::init`. Never diagnose this board by LED
  colour: an LED cannot separate a hang from a panic, and that mistake has
  already cost this port a session.
- **Flashing needs no button press.** `cargo run -p crimpdeq-hil --bin flash`
  touches the console at 1200 baud, the firmware resets itself into the factory
  bootloader, and the upload goes to whichever port appears — never a hardcoded
  COM number. A board that panicked, hung, or lost USB parks itself in the
  bootloader, so the tool can still reach it.
- `probe-rs` on this Windows box is flaky: it has crashed silently and segfaulted
  outright mid-flash. **A silent flash is not evidence of a firmware hang** — retry
  before diagnosing. Build commands here retry past a recurring rustc
  `STATUS_ACCESS_VIOLATION` ICE for the same reason.
- A board that answers neither `probe-rs list` nor a BLE scan is almost certainly
  deep-asleep, not broken. The reset button brings it back.
- A board that is awake but not advertising has a **client still connected** —
  often a browser tab. Navigate it away to release the Web Bluetooth handle.
- Web Bluetooth's device chooser is native browser UI outside the page DOM, so an
  agent driving a browser cannot complete pairing; a human has to pick the device.

## Conventions

- Keep imports grouped Std/External/Crate (`rustfmt.toml`); `taplo` formats TOML.
- Clippy runs with `-D warnings`.
- Do not commit build artifacts (`crimpdeq*.bin`, `target/`).
- **Commit each goal as it lands** — don't accumulate a session's work into one
  uncommitted pile. A goal is something that stands on its own: a build that now
  compiles, a defect fixed, a probe that answered its question, a document
  brought up to date. Commit it then, with a message saying what changed and
  why, rather than at the end when the reasoning has to be reconstructed. This
  branch spent a long session entirely uncommitted, which meant no way to bisect
  a regression and no way to abandon one experiment without risking another.
  Pushing is still a separate, explicitly-requested step.
