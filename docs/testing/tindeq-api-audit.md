# Tindeq Progressor API — conformance audit

Checked against the [published API](https://tindeq.com/progressor_api/) and
Tindeq's reference Python client. Sources:
[`crates/core/src/progressor.rs`](../../crates/core/src/progressor.rs) and
[`crates/boards/nrf52840-xiao/src/ble.rs`](../../crates/boards/nrf52840-xiao/src/ble.rs).

## Conforms

| Item | Status |
| ---- | ------ |
| Service UUID `7e4e1701-1ea6-40c9-9dcc-13d34ffead57` | matches |
| Data Point `…1702…`, notify | matches |
| Control Point `…1703…`, write + write-without-response | matches |
| Opcodes `0x64`–`0x70` (100–112) | all present, values match |
| Response codes `0x00`–`0x04` | match |
| TLV framing `[code][length][payload]` | matches |
| Little-endian throughout | matches |
| Weight sample: `f32` kg + `u32` µs, 8 bytes | matches |
| Battery: `u32` millivolts at payload offset 0 | matches |
| App version: UTF-8 string | matches |
| Shared response code `0x00` for battery / version / ID | matches — the client disambiguates by which command it sent |

## Deviations

### 1. Low-power warning — *implemented*

The spec says the Progressor emits response `0x04` and then powers itself off
when the battery is empty. It was defined but never emitted, so a dying battery
produced no warning and the device simply stopped.

The battery task now warns below **3300 mV** and requests shutdown half a second
later, giving the notification time to leave. `crimpdeq_core::battery::LowBatteryMonitor`
holds the decision, host-tested:

- **Once per discharge.** The pack has to recover 150 mV past the threshold — a
  charge, in practice — before another warning can fire. Without that, a pack
  sagging under the radio's transmit bursts and springing back between them warns
  on every cycle, which an app would show constantly.
- **Never below 2000 mV.** An unpopulated divider floats near zero, which is most
  bench boards. Warning there would make the feature noise.
- **Never on one reading.** Three consecutive low readings are required, ~2 minutes
  at the task's 45 s cadence. What sits behind the warning is nRF System OFF
  without a GPIO wake source (§2b), so a false positive is not a spurious notification.
  A
  floating input drifts, and drifting *through* the plausible band is not evidence
  of a battery; a discharging cell stays low, a floating pin does not.
- **No shutdown in `test-mode` builds.** A simulated load cell means a bench board,
  where powering down costs a physical unplug and proves nothing. The warning is
  still emitted, so the notification path stays exercised.

### 1b. Test-mode builds report a nominal battery — *new*

A board with no pack has a floating divider input. This one read **1492 mV**, and
that is what went to the app, which showed a dead battery — an app that gates
"start measurement" on battery level then refuses to measure, and the device looks
broken for a reason unrelated to anything under test.

`test-mode` builds substitute **4100 mV** for any reading below 2000 mV. A
test-mode board with a real pack still reports the real pack.
`the_reported_battery_does_not_look_flat_to_an_app` asserts it from the BLE side,
against an app's threshold rather than the firmware's constant.

The gate is a runtime `Policy` field (`app::battery::Policy::BENCH` versus
`PRODUCTION`), selected by `cfg!(feature = "test-mode")` in
`crates/firmware/src/main.rs` — an *expression*, so the branch is compiled and
const-folded rather than `#[cfg]`-ed away. That is deliberate, and the comment
above the constant says why: `#[cfg]` blocks inside the loops were the one place
no host test could reach.

An earlier version of this section claimed the substitution was "logged at `warn`
level" and that production builds were "byte-identical — the substitution is
behind `cfg`". Neither was true: there is no `warn!` anywhere in that path, and
the gate is a value, not a `#[cfg]`.

### 1c. `Shutdown` (`0x6E`) does not power the device off — *deliberate deviation*

The spec defines `0x6E` as a shutdown command and a client is entitled to send
it. app.crimpdeq.com sends it as **disconnect cleanup**, so obeying it literally
means closing a browser tab powers the device down — and since System OFF here
arms no wake source, it stays down until a power cycle.

By default this firmware treats `0x6E` as "stop measuring and go idle". The idle
timeout can still reach System OFF, so a device genuinely left alone still sleeps;
what no longer happens is a device sleeping because its client went away.

`ON_SHUTDOWN` in the firmware (`progressor::state::OnShutdown`) restores the
literal behaviour for a build with no physical power switch. Full reasoning in
[`ISSUES.md`](../../ISSUES.md) §1.

An app that sends `0x6E` and expects the device to disappear will instead find it
still advertising. No app is known to depend on that.

### 2. Idle timeout is 4 minutes, not 10 — *behavioural*

The spec documents a 10-minute auto-shutdown. `IDLE_TIMEOUT_MS` is 4 minutes. An
app that expects the device to stay awake for up to 10 idle minutes will see it
disappear early. Deliberate (battery life), but it is a difference apps can notice.

### 2b. Deep sleep has no wake source — *gap*

`deep_sleep_task` enters nRF System OFF without a GPIO wake input, so the device
wakes only from reset, SWD, or a power cycle. BLE stops, but an external SWD
probe remains available to reset and reflash the target.

On the shipped product this is defensible: there is a physical switch, and
flipping it is the power cycle. On a bench board it is painful, and it is the
single most disruptive thing about running without a probe — leave a board idle
for four minutes and it requires reset or power cycling.
rather than reporting "no debug probes were found".

Predates the current work (`52ca39e`). A timer wake source, or simply not
sleeping while USB is attached, would remove the trap.

### 3. Battery sampling does not reset the idle timer — *behavioural*

`counts_as_activity()` excludes `SampleBattery`, so an app that polls only the
battery in the background will let the device sleep after 4 minutes. Deliberate —
otherwise background polling would keep it awake forever — but an app relying on
battery polls as a keep-alive will be surprised.

### 4. Peak RFD — *implemented, with an inferred payload*

`0x67` and `0x68` were decoded, acknowledged at the ATT layer, then discarded. An
app that sent `0x67` and waited for a `0x02` notification waited forever, with no
error to show the user — the most likely source of an app appearing to hang.

Both now measure. `crimpdeq_core::rfd::PeakTracker` rides on the ordinary
measurement path, differencing each reported sample against the oldest one inside
a ~20 ms window; `0x67` reports one peak and stops, `0x68` reports one per
attempt until measurement is stopped.

**The payload is an inference, and this matters.** The published API names the
commands and the response codes but does not document what `0x02` and `0x03`
carry, and there is no real Progressor here to compare against. The firmware sends
`f32` kilograms per second plus `u32` microseconds — the same `(value, when)`
shape every other measurement in the protocol uses — but an app written against a
real device may parse it differently. Answering in a plausible layout can be
misread; answering nothing at all can only hang, which is why this is still an
improvement.

Two details worth knowing, because both were bugs before they were tests: a fast
*release* is a steep negative slope and must not count as force development, and
a fixed ~20 ms baseline is essential — differencing adjacent samples at 1000 Hz
turns a fraction of a kilogram of ADC noise into thousands of kg/s.

### 4b. Three commands are still accepted and do nothing — *low risk*

`0x6A` save calibration, `0x6C` get error information and `0x6D` clear error
information remain no-ops. `0x6A` is genuinely redundant here — calibration points
are persisted when they are applied — and there is no error store for the other
two to read or clear. Neither is likely to hang an app the way `0x67` did, because
neither has a response an app would block on.

### 5. Crimpdeq extensions beyond the published API — *additive*

| Code | Direction | Purpose |
| ---- | --------- | ------- |
| `0x02` | response | Peak RFD (`f32` kg/s, `u32` µs) — payload inferred, see §4 |
| `0x03` | response | Peak RFD series entry — payload inferred, see §4 |
| `0x72` | command | Get calibration factor and points |
| `0x74` | command | Restore default calibration |
| `0x05` | response | Calibration factor (`f32`) |
| `0x06` | response | Calibration point (`f32` raw, `f32` kg) |
| `0x7F` | command | Test-mode configuration — **test-mode builds only** |
| `0x7F` | response | Test-mode configuration report |

`0x02` and `0x03` are published codes whose payloads are not; the rest below are
Crimpdeq's own. The real Progressor defines response codes `0x00`–`0x04` only, so
`0x05`, `0x06` and `0x7F` are inventions. They sit above the published range, so they cannot
collide with a command a real device would understand. `0x7F` does not exist at
all unless the `test-mode` feature is on.

### 6. Device identity is derived from the chip — *changed*

`DEVICE_ID` shipped as `AAAAAAAAAAAA`: twelve identical nibbles, the same on every
unconfigured board, and not a serial anyone could have been issued. Worse, it
contradicted the advertised name — `Progressor_7125` alongside an all-A ID — so a
client cross-checking the two saw an inconsistent device. That is the most likely
reason a phone app rejects one.

The firmware now falls back to the chip's own FICR device ID whenever `DEVICE_ID` is
left at the placeholder or is malformed, and formats the advertised name from the
same value. Name, ID and BLE address are three views of one identity, unique per
board, and cannot drift apart.

If an app validates serials against a vendor's own database, no locally-chosen ID
will satisfy it — that is a question for the vendor, not a firmware bug.

The six ID bytes are still sent least-significant-first. Whether that matches a
real Progressor cannot be confirmed without one to compare against.

### 7. Timestamps mark the centre of the averaging window — *new, documented*

When the report rate is below the ADC rate, each reported sample is the mean of
several conversions. Its timestamp marks the **centre** of that window, so at
80 Hz the first stamp is 6250 µs rather than 0. The spec says only "microseconds
since the measurement was started" and does not pin the convention. The offset is
constant, so rates and derivatives are unaffected; absolute stamps are shifted by
half a report period versus a start-of-window convention.

At ratio 1 — which is every default build — this is the only visible change, and
it is half a sample period.

### 8. A run's timestamps did not start at zero — *fixed, test-mode only*

The API says timestamps are "microseconds since the measurement was started". For
a while they were not. A controlled run — stop, wait 300 ms, start, keep the very
first packet — reported a first timestamp of **6 756 250 µs** where the contract
says 6250 µs (the centre of the first averaging window at 80 Hz), so an app
plotted each run at an arbitrary offset along its time axis.

The resampler was not at fault. The **mock's pacer** was: it used an embassy
`Ticker`, which advances its deadline by one period per tick and never skips a
missed one. The measurement loop polls the pacer only while a run is active, so
every second spent stopped left a second's worth of ticks already due, and the
next run consumed them back to back at CPU speed. The counter advanced honestly
through all of them, so the first *delivered* packet was already thousands of
samples in.

This could only ever affect **test-mode builds**. Every real driver waits on a
hardware ready signal (DOUT, the NAU7802's `CR` bit, the ADS1220's DRDY) and none
of the supported converters has a conversion FIFO, so an idle stretch leaves at
most one conversion waiting and nothing accumulates.

Spacing, monotonicity and jitter were unaffected throughout and remained exact,
which is precisely why it survived: **every existing timing test measures spacing,
and spacing is blind to the origin.** A run beginning at 250 s is perfectly
spaced, perfectly monotonic and perfectly jitter-free.

`a_run_starts_its_clock_from_zero` in `crates/hil` asserts the origin and now
passes. It tolerates exactly one packet, because a separate and much smaller
issue remains: roughly one run in four never delivers its opening notification,
with no drop counted on the device and no gap in the capture. Measured at
1000 Hz with `--settle-ms 0`, four consecutive runs opened at 22500, **500**,
22500 and 22500 µs — the 500 µs run being the contract exactly, which is what
shows the device's own origin is right. That delivery race lives in the
subscription path (peripheral stack, Windows, or `btleplug`) and is not
root-caused. Full account in [`ISSUES.md`](../../ISSUES.md) §3.

## Not audited

The Nordic DFU service the real Progressor exposes for firmware updates is not
implemented. Apps that offer a firmware-update button will not find it.
