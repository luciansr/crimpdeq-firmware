# Tindeq Progressor API — conformance audit

Checked against the [published API](https://tindeq.com/progressor_api/) and
Tindeq's reference Python client. Sources:
[`crates/core/src/progressor.rs`](../../crates/core/src/progressor.rs) and
[`crates/firmware/src/ble.rs`](../../crates/firmware/src/ble.rs).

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

### 1. Low-power warning is never sent — *gap*

The spec says the Progressor emits response `0x04` and then powers itself off
when the battery is empty. `Response::LowPowerWarning` is defined and encodes
correctly, but **no firmware path ever emits it**. A dying battery produces no
warning; the device simply stops.

This predates the current work — the variant was already unused. Worth wiring to
the battery task, which already reads the voltage.

### 2. Idle timeout is 4 minutes, not 10 — *behavioural*

The spec documents a 10-minute auto-shutdown. `IDLE_TIMEOUT_MS` is 4 minutes. An
app that expects the device to stay awake for up to 10 idle minutes will see it
disappear early. Deliberate (battery life), but it is a difference apps can notice.

### 2b. Deep sleep has no wake source — *gap*

`deep_sleep_task` calls `rtc.sleep_deep(&[])` with an **empty wake-source list**,
so once the device sleeps it cannot wake itself. Only a reset or a power cycle
brings it back. Deep sleep also powers down the ESP32-C3's USB Serial/JTAG
peripheral, so a USB-attached board disappears from the bus as well as from the
air — no probe, no advertising, nothing to reconnect to.

On the shipped product this is defensible: there is a physical switch, and
flipping it is the power cycle. On a bench board it is painful, and it is the
single most disruptive thing about running the hardware suite — leave a board
idle for four minutes between runs and the next one starts against a board that
is no longer there. `crates/hil` detects the symptom and says so explicitly
rather than reporting "no debug probes were found".

Predates the current work (`52ca39e`). A timer wake source, or simply not
sleeping while USB is attached, would remove the trap.

### 3. Battery sampling does not reset the idle timer — *behavioural*

`counts_as_activity()` excludes `SampleBattery`, so an app that polls only the
battery in the background will let the device sleep after 4 minutes. Deliberate —
otherwise background polling would keep it awake forever — but an app relying on
battery polls as a keep-alive will be surprised.

### 4. Five commands are accepted and silently do nothing — *compatibility risk*

`0x67` start peak RFD, `0x68` peak RFD series, `0x6A` save calibration, `0x6C` get
error information, `0x6D` clear error information are decoded, acknowledged at the
ATT layer, and then discarded with no response.

This is the most likely source of an app appearing to hang: an app that sends
`0x67` and waits for a `0x02` RFD notification waits forever, with no error to
show the user. Rejecting them outright would at least be a visible failure, but
the ATT layer has no natural "unsupported command" reply here and the API defines
no error response, so silence is arguably the best of bad options. Worth knowing
when a phone app stalls.

### 5. Crimpdeq extensions beyond the published API — *additive*

| Code | Direction | Purpose |
| ---- | --------- | ------- |
| `0x72` | command | Get calibration factor and points |
| `0x74` | command | Restore default calibration |
| `0x05` | response | Calibration factor (`f32`) |
| `0x06` | response | Calibration point (`f32` raw, `f32` kg) |
| `0x7F` | command | Test-mode configuration — **test-mode builds only** |
| `0x7F` | response | Test-mode configuration report |

The real Progressor defines response codes `0x00`–`0x04` only, so `0x05`, `0x06`
and `0x7F` are inventions. They sit above the published range, so they cannot
collide with a command a real device would understand. `0x7F` does not exist at
all unless the `test-mode` feature is on.

### 6. Progressor ID byte order is unverified — *unknown*

The firmware reverses the six ID bytes before sending. Whether that matches a real
Progressor cannot be confirmed without one to compare against. No app is known to
depend on it.

### 7. Timestamps mark the centre of the averaging window — *new, documented*

When the report rate is below the ADC rate, each reported sample is the mean of
several conversions. Its timestamp marks the **centre** of that window, so at
80 Hz the first stamp is 6250 µs rather than 0. The spec says only "microseconds
since the measurement was started" and does not pin the convention. The offset is
constant, so rates and derivatives are unaffected; absolute stamps are shifted by
half a report period versus a start-of-window convention.

At ratio 1 — which is every default build — this is the only visible change, and
it is half a sample period.

## Not audited

The Nordic DFU service the real Progressor exposes for firmware updates is not
implemented. Apps that offer a firmware-update button will not find it.
