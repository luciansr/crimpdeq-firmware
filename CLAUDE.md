# Crimpdeq Firmware — Contributor & Agent Guide

Firmware for **Crimpdeq**, a portable digital force sensor for climbers, running on
an **ESP32-C3** and written in Rust (`no_std`, `embassy` async runtime). It reads a
load cell through a 24-bit ADC and streams calibrated weight measurements over BLE
using the [Tindeq Progressor API].

> `AGENTS.md` is a symlink to this file — keep guidance here.

[Tindeq Progressor API]: https://tindeq.com/progressor_api/

## Workspace layout

This is a two-crate Cargo workspace:

- **`crimpdeq`** (root) — the firmware binary. `no_std`/`no_main`, built for
  `riscv32imc-unknown-none-elf`. Depends on `esp-hal`, `trouble-host`, `embassy`.
- **`crimpdeq-core`** — hardware-agnostic logic, unit-tested on the host. No
  `esp-hal`/`trouble-host`/`embassy`/`defmt` deps — only `embedded-hal(-async)` and
  `embedded-storage` traits. The firmware plugs concrete hardware types in; tests
  plug mocks in. Modules: `protocol` (Progressor opcodes/serialization), `state`
  (`DeviceState`, time injected), `ble` (advertising data), `battery`, `calibration`
  (fit + flash blob, generic over storage), `sensor` (`LoadCell` trait + drivers).

## Toolchain, build, test

- CI builds/lints with **nightly**; formatting needs **nightly** `rustfmt` (unstable
  options in `rustfmt.toml`). Release binaries build on **stable**.
- The firmware target and embedded link flags live in `.cargo/config.toml`; the link
  flags are scoped to the riscv target so they don't leak into host test builds.
- Logging is `defmt`/RTT; enable via `DEFMT_LOG` in `.cargo/config.toml`.

```bash
# Firmware (default target = ESP32-C3)
cargo +nightly build --release
cargo +nightly run --release            # flash + RTT logs via probe-rs

# Host unit tests for the core logic
cargo +nightly test -p crimpdeq-core --target x86_64-unknown-linux-gnu

# Format check (as CI runs it)
cargo +nightly fmt --all -- --check
```

The core tests run on the host because the firmware crate can't (`no_main`,
cross-target). `.cargo/config.toml` no longer forces `build-std`, so host tests use
the precompiled host std; the firmware still builds against the precompiled riscv std
(the stable release build already did — shipped binaries are unaffected).

## Hardware / wiring

Per-ADC connection manuals (LiPo + switch + ESP32-C3 + ADC + load cell + battery
divider), for the XIAO ESP32-C3 and the ESP32-C3 DevKit, live in
[`docs/hardware/`](docs/hardware/README.md).

## Roadmap (multi-sensor support)

Delivered as a stack of small branches off `main`, **tests first**:

1. **`feat/core-tests`** (this branch) — add `crimpdeq-core` mirroring the firmware's
   pure logic (protocol, state, advertising, battery, calibration, HX711 driver) with
   host unit + mock-GPIO tests. **Firmware is untouched** (behaviorally unchanged).
2. **`feat/adopt-core-hx711`** — refactor the firmware to use `crimpdeq-core`:
   introduce the `LoadCell` trait + `sensor` module, delegate calibration to core,
   wrap core codecs in the `trouble-host` glue. Behavior identical; core tests green.
3. **`feat/board-features`** — board selection via features:
   `board-esp32c3-devkit` (default, = original wiring: battery `GPIO1`, HX711 clock
   `GPIO5`/data `GPIO4`) and `board-xiao-esp32c3` (battery `A1`/`GPIO3`). A `board`
   module is the single place GPIOs are named.
4. **`feat/sensor-nau7802`** — NAU7802 (I2C) driver + mock-I2C tests. Compile-time
   sample rate: `nau-rate-80` (default) / `nau-rate-320`.
5. **`feat/sensor-ads1220`** — ADS1220 (SPI) driver, **ratiometric reference**, +
   mock-SPI tests. Compile-time sample rate: `ads-rate-90` (default) / `ads-rate-1000`.

Each sensor is selected at compile time by a mutually-exclusive `sensor-*` feature,
and each board by a `board-*` feature; default build = DevKit + HX711 (upstream
behavior). Adding a sensor: implement `LoadCell` in `crimpdeq-core/src/sensor/`
(generic over the bus traits), add the feature and board pins, add mock-bus tests.

## Conventions

- Keep imports grouped Std/External/Crate (`rustfmt.toml`); `taplo` formats TOML.
- Clippy runs with `-D warnings`.
- Do not commit build artifacts (`crimpdeq*.bin`, `target/`).

### Known issue

`crimpdeq-core::ble::advertising_data` guards `name.len() > 24`, but only 22 bytes fit
the 27-byte advertising payload; 23–24 char names overflow and return `Err`. Mirrored
from the original firmware and characterized in a test; the bound should be 22 (fix in
a later branch). The shipped name (`Progressor_7125`) is well within range.
