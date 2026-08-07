# XIAO nRF52840 port handoff

Last updated: 2026-08-07

## Goal

Port the Crimpdeq firmware from the Seeed XIAO ESP32-C3 to the Seeed Studio
XIAO nRF52840 / XIAO nRF52840 Sense, preserving the Progressor BLE protocol,
sensor support, calibration storage, test-mode waveform, and status indication
on both RGB LEDs.

Branch `controller/nrf52840`. Uncommitted and unpushed.

## Decision: TrouBLE, not the factory SoftDevice

**Settled 2026-08-07.** Two probes, built from the same tree with the same
linker layout and the same flashing path, differing only in the BLE stack:

| Probe | Binary | Result |
| ----- | ------ | ------ |
| Factory S140 via `nrf-softdevice` | `sd-probe` | never advertised, never returned |
| TrouBLE over MPSL + `nrf-sdc` | `trouble-probe` | advertised as `ProbeTrouble` at `C0:1E:E1:0B:DE:C0`, first attempt |

```bash
cargo run -p crimpdeq-hil --bin flash -- --bin trouble-probe
cargo run -p crimpdeq-hil --bin crimpdeq-hil -- --scan-timeout 30 scan
```

Both probes are kept. They are cheap to re-run, they self-recover to the
bootloader, and they are the only reason this question got a real answer instead
of another hypothesis.

### Why the SoftDevice path failed

Every failure in this port lived in the S140/MBR seam:

- interrupts do not reach the application until `sd_softdevice_enable` forwards
  them, so **before that call nothing interrupt-driven works** — USB never
  enumerates, the RTC1 time driver never ticks, and every `Timer` (so every
  `await` in the firmware) blocks forever;
- `POWER` and `NVMC` become SoftDevice-owned once enabled, so direct reads and
  writes silently stop working;
- LFCLK ownership: `embassy_nrf::init` starts LFCLK from the internal RC, and
  `LFCLKSRC` cannot change while it runs, so asking S140 for the crystal means
  asking it to select a source it cannot — and `sd_softdevice_enable` never
  returns;
- the vector table needs `cortex-m-rt`'s `set-vtor`, because the factory
  bootloader jumps to the application without pointing VTOR at it.

`nrf-sdc` links Nordic's controller as an ordinary static library. The
application owns the chip and that seam does not exist. The S140 image stays on
flash, untouched and simply unused; the factory bootloader still launches the
application from `0x27000`, so USB DFU flashing is unaffected.

### The toolchain friction is fixed

This approach was abandoned early in the port over "controller binding/toolchain
friction". The actual problem: `nrf-mpsl-sys` and `nrf-sdc-sys` run bindgen,
which needs libclang **and** the freestanding C headers clang normally ships in
its resource directory. The vendored libclang under `target/tools/libclang` is
the pip wheel — DLL only, no headers — so every build died on nrfxlib's first
`#include <stdint.h>`.

`tools/clang-freestanding/` supplies the handful of headers nrfxlib needs
(`stdint.h`, `stddef.h`, `stdbool.h`, `stdarg.h`, `string.h`), correct for the
ARM 32-bit EABI. `crates/firmware/.cargo/config.toml` points `CPATH` and
`LIBCLANG_PATH` at them, so it is now a plain `cargo build` with no environment
setup. There is no system clang on this machine and none is needed.

## Observing and flashing the board

The nRF52840 has **no USB Serial/JTAG peripheral** — unlike the ESP32-C3, where
`esp-println` came out over USB for free — and **no SWD probe is attached**
(`probe-rs list` finds nothing; `DEFMT_LOG` is `off`). For most of this port the
only instrument was a three-colour LED, which cannot tell "hung in
`Softdevice::enable`" from "panicked two lines earlier". Do not go back to that.

```bash
cargo run -p crimpdeq-hil --bin flash        # build, upload, then stream the console
cargo run -p crimpdeq-hil --bin monitor      # stream the console
cargo run -p crimpdeq-hil --bin journal      # read the boot journal out of flash
cargo run -p crimpdeq-hil --bin flash -- --bin trouble-probe   # or led-self-test, sd-probe
cargo run -p crimpdeq-hil --bin flash -- --wait 300            # wait for a reset, then upload
```

`flash` needs no button press in the normal case: it finds the running
firmware's console by USB VID/PID (`1209:0001`), opens it at 1200 baud, and the
firmware sets `POWER.GPREGRET = 0x57` and resets itself into the factory
bootloader. The bootloader is then located as *whichever port appeared*, never
by number — it does not keep the application's COM number on Windows.

Two details that were learned the hard way. `flash` **packages before touching
the board**, because a bootloader entered by `GPREGRET` rather than a double-tap
can hand back to the application within a couple of seconds — less time than
objcopy and genpkg take. And `--wait` polls at 100 ms so a reset press is caught
whenever it happens, rather than inside a window you have to hit.

`flash` refuses to package an image outside `0x27000..0xF2FFF`. The factory MBR,
S140 and bootloader cannot be restored over USB, so that check is the difference
between a bad build and a board that needs an SWD probe.

### Diagnostics that survive the firmware being broken

Four layers, each covering what the others cannot:

| Failure | Mechanism | How you read it |
| ------- | --------- | --------------- |
| Panic | Message retained in `.uninit` RAM, board resets, next boot enters **safe mode** | `monitor` prints `PANIC: …` |
| CPU fault | `HardFault`/`DefaultHandler` retain PC/LR and reset, instead of cortex-m-rt's infinite loop | as above |
| Boot never completes | Marker in retained RAM survives the reset | safe mode reports a hang |
| Execution stops entirely | 30 s watchdog armed before `embassy_nrf::init` | safe mode names the last of eight `usb_diag::Stage`s |
| **USB itself is broken** | Previous boot's outcome written to a reserved flash page; the bootloader publishes it as `CURRENT.UF2` | `--bin journal` |

The journal is the one that matters when everything else is dark: writing flash
needs only NVMC and a busy-wait, and the page (`0xE9000`, reserved in
`memory.x`) is the last one `CURRENT.UF2` covers. No probe, no USB, no
interrupts, no working application.

**The watchdog only works if LFCLK is running**, and it is not at reset — that
is why `usb_diag::arm_boot_watchdog` starts it from the RC first, without
waiting. An earlier version armed the watchdog with no clock and was decorative.

**And it stops being a rescue once MPSL is up.** `trouble-probe` arms a 90 s
watchdog and never feeds it, yet was still advertising many minutes later; the
board never returned to the bootloader. Whatever the mechanism — MPSL owns
LFCLK and the CLOCK peripheral from initialization — the watchdog is only
trustworthy in the window *before* the BLE stack starts. That window is exactly
where the S140 hangs were, so it still earns its place, but do not treat it as a
guarantee that a running board can always be recovered. After MPSL is up, the
recovery path is the USB console's `dfu` command, and the fallback is a
double-tap. Both probes should be given a plain time-based reset instead of
relying on the watchdog.

## Hardware and flash map

- Seeed Studio XIAO nRF52840 Sense, USB-C to the development PC.
- External addressable RGB LED: GND to GND, supply to 3V3, data to D6 (P1.11).
- No load cell or ADC attached, so every check uses the `test-mode` build.

Both Seeed variant headers define `USE_LFXO`, so the 32.768 kHz crystal is
fitted. It is deliberately **not** used: `embassy_nrf::init` starts LFCLK from
the internal RC and the source cannot be changed afterwards, so MPSL is
configured for `MPSL_CLOCK_LF_SRC_RC` with `rc_ctiv: 16, rc_temp_ctiv: 2`.
500 ppm is well inside the BLE specification.

Do not mass-erase the controller and do not flash a full-chip image.

| Flash range | Owner |
| --- | --- |
| `0x00000..0x26FFF` | Factory MBR and S140 7.3.0 (present, unused) |
| `0x27000..0xE8FFF` | Crimpdeq application |
| `0xE9000..0xE9FFF` | Boot journal (last page `CURRENT.UF2` exposes) |
| `0xF3000..0xF3FFF` | Calibration page |
| `0xF4000..0xFFFFF` | Factory bootloader and settings |

Factory SoftDevice firmware ID `0x0123`; Seeed/Adafruit device type `0x0052`.
Every package produced is application-only. USB VID/PIDs seen on this board:
`2886:0045` factory bootloader, `2886:8044`/`8045` Seeed Arduino application,
`1209:0001` Crimpdeq console.

## Current state

**The firmware did not compile at all when this session started.** `main.rs` and
`bin/led_self_test.rs` both had `use panic_probe as _;` while `panic-probe` was
absent from `Cargo.toml` and `Cargo.lock` — a half-finished refactor toward
`usb_diag`'s own retained-panic handler, interrupted when the previous session
hit its usage limit. **Every conclusion drawn from LED colours before that point
describes a binary built from source no longer in the tree**, and none of it is
evidence.

Now:

- `crates/core`: 138 host tests pass. Untouched by the BLE change — it has no
  BLE dependency.
- `crates/hil`: 23 host tests pass, 25 hardware tests ignored.
- `trouble-probe` builds, flashes and advertises on hardware.
- The main firmware still targets `nrf-softdevice` and does **not** work.

### In progress: porting the firmware to TrouBLE

Three files, and nothing below them:

- `ble.rs` — Progressor GATT service and advertising, from
  `nrf_softdevice::gatt_service` to `trouble_host`'s `#[gatt_server]`.
- `main.rs` — MPSL + SDC + TrouBLE stack in place of `Softdevice::enable`; the
  connection loop becomes `advertise` → `accept` → attribute server.
- `storage.rs` — this one gets *simpler*. It currently keeps a RAM shadow and an
  async task purely because S140 arbitrates NVMC. With no SoftDevice,
  `embassy_nrf::nvmc::Nvmc` is usable directly and the shadow can go.

## Working with this board

- `probe-rs` is flaky on this box and there is no probe attached anyway. A
  silent flash is not evidence of a firmware hang — retry.
- Build commands retry past a recurring rustc `STATUS_HEAP_CORRUPTION` ICE.
  It is not deterministic and not ours.
- The release profile uses **thin** LTO: fat LTO crashes the Windows linker.
- A board answering neither a port scan nor a BLE scan is hung, not broken.
  Double-tap reset exposes the bootloader; the UF2 volume mounts as
  `XIAO-SENSE`.
- Only one crate may provide the `critical-section` implementation per image,
  which is why `trouble-probe` is built with `--bin trouble-probe` rather than
  alongside the `nrf-softdevice`-based firmware.

## What is still unverified

- Everything above the BLE link on nRF52840: the Progressor protocol, the
  resample chain, calibration flash, both RGB LEDs, battery scaling, system-off.
- The `usb-diag` console under TrouBLE. Its failures were SoftDevice-specific
  and may simply disappear, but that has not been observed.
- Every physical ADC path. No load cell or converter is attached.
