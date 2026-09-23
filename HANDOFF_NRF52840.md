# XIAO nRF52840 port handoff

Last updated: 2026-08-07 (second session)

## Goal

Port the Crimpdeq firmware from the Seeed XIAO ESP32-C3 to the Seeed Studio
XIAO nRF52840 / XIAO nRF52840 Sense, preserving the Progressor BLE protocol,
sensor support, calibration storage, test-mode waveform, and status indication
on both RGB LEDs.

Branch `controller/nrf52840`, committed and pushed to `origin`.

## The port works

**25 of 25 HIL tests pass on nRF52840** in the default 80 Hz configuration
(209.9 s). The firmware advertises, connects, answers the Progressor protocol and
streams measurements:

```
app version        2.0.4          calibration factor 0.08
progressor id      566a6bed9f10   battery            4017 mV

samples 640 · packets 128 (16.0/s, 5.0 each) · 80.00 Hz (+0.00%)
spacing 12500.0 us mean, 12500..12500 range · jitter 0.00 us stdev
gaps 0 · malformed 0 · load -0.05 .. 46.72 kg
```

Those match the ESP32-C3 reference numbers exactly, and the calibration factor
shows the flash-backed calibration path reads correctly.

## Where to start

1. **Teach the HIL harness which controller it is driving.** This is the next
   real task. `crates/hil/src/board.rs` is ESP32-era: `provision()` shells out to
   `probe-rs run` and reads the boot log over RTT. The nRF52840 board has **no
   SWD probe**, and the chip has no USB Serial/JTAG, so that path cannot work
   here — the run above only happened because `CRIMPDEQ_HIL_NO_FLASH=1` skipped
   it against an already-flashed board:

   ```bash
   CRIMPDEQ_HIL_NO_FLASH=1 cargo test -p crimpdeq-hil -- --ignored --test-threads=1
   ```

   `BuildConfig` should carry the controller, and `provision()` should dispatch
   on it: probe-rs + RTT for ESP32-C3, and for nRF52840 the DFU path that
   `--bin flash` already implements plus the USB console that `--bin monitor`
   already reads. Both halves exist; nothing is joined up. Until then
   `--bin sweep` cannot run on this board either, because it reflashes per
   configuration.

2. **Boot #1 after a flash lands in safe mode, so every flash costs a `clear`.**
   The retained record survives DFU with `BOOT_IN_PROGRESS` still set, so the
   first boot of a freshly flashed image is classified as a hang that never
   happened. Not root-caused. Reset the record when the image changes, or have
   the bootloader hand-off clear it. This is the single most misleading behaviour
   left: it is what disguised a working firmware as a hang for most of a session.

   ```bash
   cargo run -p crimpdeq-hil --bin monitor -- --send clear --seconds 60
   ```

3. **Then the rest of the rate ladder** — `decimate-2`, `decimate-4`, `fast`, and
   the still-unrun `decimate-25` — which needs (1) first, since the sweep
   reflashes for each.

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

**Re-confirmed on the shipping dependency set.** That first result was against
`trouble-host` 0.2.4 / `embassy-nrf` 0.6, and probes rot: after the version bump
below, `trouble-probe` no longer even compiled, so its green tick had quietly
stopped meaning anything. It has been rebuilt against `trouble-host` 0.7 /
`embassy-nrf` 0.11 / `nrf-sdc` 0.4 and **advertises as `ProbeTrouble` at
`C0:1E:E1:0B:DE:C0`**, with MPSL, the HFCLK handover, the SDC build, the host
build and `advertise()` all reported individually over its own console.

If you change a dependency, re-run the probe. A stale probe is worse than none:
it answers a question nobody asked any more.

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
ARM 32-bit EABI. `crates/firmware/.cargo/config.toml` points `CPATH` at them.
`LIBCLANG_PATH` used to be set there too, to a vendored copy under `target/` that
existed only on one Windows machine, which broke the build everywhere else. It
is now left to the environment: a system libclang is found automatically on
Linux and macOS, and on Windows set `LIBCLANG_PATH` in your shell.

## The dependency set, and three traps in it

Versions come from TrouBLE's own
[`examples/nrf52/Cargo.toml`](https://github.com/embassy-rs/trouble/blob/main/examples/nrf52/Cargo.toml):
`trouble-host` 0.7, `bt-hci` 0.9, `embassy-nrf` 0.11, `embassy-executor` 0.10,
`embassy-time` 0.5, `embassy-sync` 0.8, with `nrf-mpsl` 0.3 / `nrf-sdc` 0.4
declared as crates.io versions and redirected by `[patch.crates-io]` in the
workspace root to `alexmoon/nrf-sdc` rev `abe49d22`. Do not bump one alone:
`trouble-host` and `nrf-sdc` must agree on `bt-hci`, and both must agree with
`embassy-nrf` on `embassy-sync`.

**1. A Windows-only symlink, which cost most of a session.**
`nrf-sdc-sys/third_party` is a *symlink* to `../nrf-mpsl-sys/third_party` — the
latter is where Nordic's headers and `libsoftdevice_controller_*.a` actually
live. Git on Windows checks symlinks out as ordinary 27-byte text files unless
Developer Mode is on and `core.symlinks=true` (neither is, on this box), so
bindgen reports `NotExist(".../sdc_soc.h")` while the payload sits intact one
directory over. This reads exactly like "the git dependency does not package
Nordic's binaries", which is what it was mistaken for. It is not. Replace the
file with a junction, which needs no privileges:

```
cd %USERPROFILE%\.cargo\git\checkouts\nrf-sdc-*\abe49d2\nrf-sdc-sys
del third_party
mklink /J third_party ..\nrf-mpsl-sys\third_party
```

Linux and macOS check the symlink out correctly and need nothing. WSL would also
fix it, and is still the wrong trade: WSL2 has no Bluetooth stack, so the HIL
suite cannot run there at all, and USB needs `usbipd-win` re-attaching on every
DFU re-enumeration — which is exactly the button-free flow this port exists to
keep.

**2. `nrf-sdc` needs `multirole`, not `peripheral`.** Crimpdeq is only ever a
peripheral, but `trouble-host`'s control runner calls `LeCreateConnCancel`,
`LeSetScanEnable` and `LeSetExtAdvEnable` unconditionally, and only
`libsoftdevice_controller_multirole.a` defines all three. `peripheral` compiles
cleanly and then fails at link with three undefined symbols. Upstream spells the
same thing `["peripheral", "central"]`. It costs ~25 KB of image and changes no
behaviour — roles are chosen at runtime by the `Builder` in `src/ble.rs`.

**3. One embassy, or the board panics at boot.** Keeping `embassy-nrf` 0.6
alongside the rest dragged in a second `embassy-executor` (0.8) and
`embassy-time` (0.4). The image built, flashed, and then panicked with `Found
waker not created by the Embassy executor`. After any dependency change, check:

```bash
cargo tree --target thumbv7em-none-eabihf -e normal | grep -E "embassy-|heapless|bt-hci"
```

Exactly one version of each, or fix it before flashing.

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

**Order the console before the thing you are diagnosing.** The firmware starts
USB *after* MPSL, because MPSL stops HFXO whenever the radio is idle. That is
right for the firmware and wrong for a probe: a failure inside MPSL init resets,
fails identically on the next boot, and never reaches a console at all.
`trouble_probe.rs` therefore calls `usb_diag::start_hfxo()` to run the crystal by
hand, brings the console up first, and only then hands the clock request over
with `hold_hfclk_for_usb(mpsl)`.

**`clear` could not clear a hang, and that was a trap with no exit.** It called
`clear_crash()`, which drops only the *panic* flag. `begin_boot` sets
`BOOT_IN_PROGRESS` on every boot and nothing but `boot_completed()` clears it —
and safe mode never completes a boot, by design. So a board that *hung* entered
safe mode, and `clear` reset it straight back into safe mode, forever; the only
escape was a reflash. `clear` now calls `boot_completed()` too. If you see a
board stuck in safe mode across repeated `clear`s, this is the shape of it.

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
- `crates/hil`: 25 hardware tests ignored, host tests and clippy clean.
- The firmware is ported to TrouBLE, builds, links (203,820 bytes, 26% of the
  application region), flashes, boots through all twelve stages, advertises and
  serves the Progressor protocol.
- `trouble-probe` **advertises on the shipping dependency set** — see above.
- **25 of 25 HIL tests pass** in the default 80 Hz configuration.

### The "hang" that never was, and what it cost

For most of a session the firmware looked like it hung at `Stage::UsbStarted`.
It did not. **Nothing in the boot sequence was ever broken** — the instrument
reporting on it was, in three compounding ways, and each one is worth knowing
because none of them announces itself:

- **`Stage`'s values stopped following the boot order.** USB moved after
  controller init but kept its old number, so the sequence ran 1, 2, **4, 5, 3**,
  6, 7, 8 and `describe()` explained stage 3 as *"before enabling the
  SoftDevice"* when the controller was already up. An enum whose ordering is the
  whole meaning of the value must be reordered whenever the boot is. Fixed, with
  the S140-era names replaced by what they now bracket.
- **`GattRegistered` was recorded two hundred lines after the GATT server was
  created**, so a stall in the USB block was reported as a stall in GATT
  registration. Moved to the line it describes.
- **`clear` could not clear a hang** (see above), so a board that had not
  completed one boot re-entered safe mode indefinitely — and safe mode parks
  *before* the checkpoint that would have revealed it. That is what made a
  working firmware look permanently stuck.

**Reading the journal after a hang needs care.** A watchdog reset lands in the
bootloader because `GPREGRET` is already set, so the *application never runs to
record the boot that failed* and the journal is one cycle stale. That misled this
session once too. Prefer the console on the following boot.

The transferable lesson, and the reason this is written up at length: every
wrong turn here came from trusting a diagnostic string instead of checking it
against the code that emitted it. When a symptom points somewhere surprising,
verify the instrument before investigating the destination.

### Connectable advertisements must put Flags first

`Advertisement::is_valid` rejects a connectable advertisement whose first AD
structure is not `Flags` with `BR_EDR_NOT_SUPPORTED` set, and `advertise()` then
returns `BleHost(InvalidValue)`. Upstream's `ble_advertise` example puts the name
first — legal only because that example is *non-connectable*, which `is_valid`
waves through. Copying its order into a connectable advertisement is what made
the rebuilt probe fail on its last step. `ble.rs::advertising_data` already has
the correct order; the firmware was never affected.

A related trap when scanning: `Advertisement::NonconnectableScannableUndirected`
with `AdvertisementParameters` goes out as **extended** advertising, which a
Windows host does not reliably report. A silent scan there says nothing about
whether the stack works. Keep probes connectable and legacy.

## Working with this board

- `probe-rs` is flaky on this box and there is no probe attached anyway. A
  silent flash is not evidence of a firmware hang — retry.
- Build commands retry past a recurring rustc `STATUS_HEAP_CORRUPTION` ICE.
  It is not deterministic and not ours.
- The release profile uses **thin** LTO: fat LTO crashes the Windows linker.
- A board answering neither a port scan nor a BLE scan is hung, not broken.
  Double-tap reset exposes the bootloader; the UF2 volume mounts as
  `XIAO-SENSE`.
- Only one crate may provide the `critical-section` implementation per image.
  `nrf-mpsl` supplies it for the firmware and for `trouble-probe`; `sd-probe`
  pulls `nrf-softdevice`, which supplies its own, so **`sd-probe` must be built
  alone**.
- **`nrfutil` exits 0 after a Python traceback.** Reproduced directly: a
  `PermissionError` on the output path, then `EXIT=0`, and the tool went on to
  "upload" a package that was never written. `flash` now judges both steps by
  evidence — the package must exist, and the upload transcript must not contain a
  traceback — rather than by exit code. If you add another `nrfutil` call, do the
  same. Capturing output rather than inheriting stdio also fixed a repeatable
  `0xc0000005` in `genpkg` that only happened when its stdout was a pipe.
- Build the probe with its console, or it cannot tell you anything:

```bash
cargo run -p crimpdeq-hil --bin flash -- --bin trouble-probe \
    --features board-xiao-nrf52840,trouble-probe,usb-diag
cargo run -p crimpdeq-hil --bin monitor -- --send clear --seconds 90
```

## What is still unverified

- **Every rate configuration except the default 80 Hz.** `decimate-2`,
  `decimate-4`, `fast` and `decimate-25` have not run on nRF52840, and cannot
  until the harness can flash this board (item 1 above).
- Both RGB LEDs, on a board with none wired.
- The low-battery warning path. It needs a real pack discharging below 3.3 V.
- System OFF and the deep-sleep paths.
- Every physical ADC path. No load cell or converter is attached, by design.

Verified on nRF52840 hardware, so do not re-litigate:

- The Progressor protocol, the resample chain, timestamping, the packet queue,
  the test-mode waveforms and the flash-backed calibration read — all covered by
  the 25 passing HIL tests and the `info`/`measure` output above.
- The `usb-diag` console works under TrouBLE — live lines, retained panics with
  file and line, safe mode, and `dfu`/`clear`/`reset`. It is the instrument that
  found everything above.
- MPSL, the HFCLK handover, the SDC build, the TrouBLE host build and
  `advertise()` all succeed on `trouble-host` 0.7 / `embassy-nrf` 0.11 /
  `nrf-sdc` 0.4, confirmed both by the probe's own step-by-step console output
  and by a BLE scan seeing `C0:1E:E1:0B:DE:C0=ProbeTrouble`.
