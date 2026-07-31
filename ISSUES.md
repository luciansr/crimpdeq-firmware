# Known issues

Defects found while validating the firmware against real clients, written up so
each can be raised upstream on its own. Every claim below is backed by a capture
or a failing test, and where a cause is not yet established this file says so
rather than guessing.

Reproduction throughout is a XIAO ESP32-C3 in test mode:

```bash
cd crates/firmware
DEFMT_LOG=info cargo +nightly build --release --no-default-features \
  --features board-xiao-esp32c3,test-mode,status-led
probe-rs run --chip esp32c3 --no-location \
  ../../target/riscv32imc-unknown-none-elf/release/crimpdeq
```

---

## 1. A client's Shutdown command strands the device — *confirmed, high impact*

**Symptom.** Disconnecting from an app makes the device vanish: no BLE
advertising, and on a USB-attached board no debug probe either. Only unplugging
it brings it back.

**Cause.** [app.crimpdeq.com](https://app.crimpdeq.com/) sends Shutdown (`0x6E`)
as disconnect cleanup, and the firmware obeys by entering deep sleep. Captured
verbatim:

```
[INFO ] Control Point Received: "SampleBattery"
[INFO ] Control Point Received: "Shutdown"
[INFO ] Shutdown command received
[INFO ] Powering down sensor before deep sleep: ShutdownCommand
[INFO ] BLE connection closed, inactivity timer restarted
[INFO ] Entering deep sleep: ShutdownCommand
```

Neither half is wrong on its own. `0x6E` is a documented Tindeq command, and the
app is entitled to send it. The damage comes from what the firmware's sleep
*means*: `deep_sleep_task` calls `rtc.sleep_deep(&[])` with an **empty wake-source
list**, so the device cannot wake itself, and deep sleep also powers down the
ESP32-C3's USB Serial/JTAG peripheral — the board leaves the air *and* the bus.

On the shipped product this is survivable: there is a physical switch, and
flipping it is the power cycle. It is still surprising that a routine app
disconnect requires physically touching the hardware before the device can be
used again.

**Suggested fixes**, in increasing order of behaviour change:

1. Arm a timer wake source so the device can return on its own.
2. Do not deep-sleep while USB is attached — the bench case, where the cost is
   highest and the battery saving is zero.
3. Treat `0x6E` as "stop measuring and idle" rather than "power off", and let only
   the idle timeout reach deep sleep.

**Related:** [`docs/testing/tindeq-api-audit.md`](docs/testing/tindeq-api-audit.md) §2b.
Predates the current work (`52ca39e`).

---

## 2. Every StartMeasurement is immediately followed by StopMeasurement — *confirmed*

**Symptom.** Clicking "Measure" in an app appears to do nothing, and it takes
several attempts before a measurement runs.

**Cause.** The commands arrive fine and the link is healthy. The client sends
`StopMeasurement` straight after `StartMeasurement`, so the run is cancelled
before it can report anything. Captured with the link stable throughout:

```
[INFO ] Control Point Received: "StartMeasurement"
[INFO ] Control Point Received: "StopMeasurement"
[INFO ] Control Point Received: "StartMeasurement"
[INFO ] Control Point Received: "StopMeasurement"
...
```

Ten such pairs in one session. The status LED corroborates it independently: it
stays green (connected) and never moves into the load-mapped green→yellow→red of
an active measurement, because no measurement survives long enough to produce load.

**Whose bug this is, is not yet established.** Either the client's Measure control
is a toggle being driven twice per click, or it issues a defensive `StopMeasurement`
before each start and the two race. Worth capturing the client's GATT writes to
tell those apart before raising anything upstream.

**Superseded hypothesis, recorded so it is not re-investigated.** This was
originally written up as the BLE link re-establishing repeatedly, on the strength
of a 75 s capture showing six `BLE connection established` and zero
`Control Point Received`. The suspected mechanism was that `select` over
`gatt_events_task` and `data_processing_task` completes on *either* future, so an
early return in the notification path would tear down a healthy link. Logging
which arm returned **disproved it**: across a full session of clicking, no arm ever
returned and the link never dropped. The original capture is still unexplained —
most likely a client reconnecting during setup — but it is not what makes Measure
appear to fail.

## 2b. Historical: the BLE link re-establishing — *not reproduced*

**Symptom.** Commands appear to be ignored: the first "Measure" click in an app
does nothing, and it takes several attempts to start a measurement.

**Evidence.** A 75 s capture with a client connected recorded **six
`BLE connection established` and zero `Control Point Received`**. A later capture
recorded two `BLE connection established` before any close. The commands are not
being lost by the board — there is no live connection for them to land on.

**Hypothesis, not yet confirmed.** The connection is serviced by

```rust
select(
    gatt_events_task(&server, &conn, channels),
    data_processing_task(&server, &conn, channels),
).await;
```

`select` completes when **either** future returns, and the loop then falls
straight back to `advertise()`, dropping the connection. A single early return or
error in the notification path would therefore tear down a healthy link, and the
central would reconnect — producing exactly this signature.

**To confirm:** log which arm of the `select` completed and what it returned. If
it is `data_processing_task`, the error it returns names the cause.

**Note.** Nothing in the recent resampler, queue or test-mode work touches the
connection loop, so this is very likely pre-existing.

**Diagnosing it is now much easier**, from two changes made while finding it:

- `BLE connection closed` was logged at `debug` while `BLE connection established`
  was at `info`, so an `info` capture showed six connections and no
  disconnections — which reads as six clients rather than one flapping link. Both
  halves are now at `info`.
- In test mode the status LED forced every non-measuring state to solid magenta,
  which erased the difference between *advertising* and *connected* — the two
  states you most need to tell apart when a link is flapping. Test mode is now an
  overlay: one magenta frame in eight, the rest showing the real state. Churn now
  reads as green flicking to blue.

---

## 3. A run's timestamps do not start at zero — *confirmed defect, cause not established*

**Symptom.** An app plots each run at an arbitrary offset along its time axis.

**Evidence.** The Tindeq API defines the timestamp as "microseconds since the
measurement was started". A controlled run — stop, wait 300 ms, start, keep the
very first packet — reports a first timestamp of **6 756 250 µs** where the
contract says **6250 µs** (the centre of the first averaging window at 80 Hz).
That is output index 540, so the resampler's counter is free-running across runs
rather than restarting. The shared HIL session independently showed 7 756 250 µs.

**Why it went unnoticed.** Every other timing assertion measures *spacing*, and
spacing is blind to the origin: a run beginning at 250 s is perfectly spaced,
perfectly monotonic and perfectly jitter-free. It passed 24 green tests.
`a_run_starts_its_clock_from_zero` in `crates/hil` now asserts the origin and
**fails on purpose** — a red test for red behaviour, not a flake.

**Not yet bisected.** `0x65` does reach `DeviceState::start_measurement`, which
does bump `measurement_epoch`, and the measurement loop does call
`Decimator::reset()` when it observes a change — so one of those three is not
doing what it reads as doing. Log `last_epoch → epoch` in the reset branch and the
first `Output.index` after a start.

**One alternative worth ruling out first.** The failing test passes
`settle = Duration::ZERO` to `Device::record`, and the normal 400 ms settle exists
to drain notifications `btleplug` buffered *before* the stop. Stale buffered
packets would carry old timestamps and produce this reading without any firmware
fault. What that does **not** explain is the shared session's 7 756 250 µs, which
used the full 400 ms settle with `record` as the first action after connect.

**Related:** [`docs/testing/tindeq-api-audit.md`](docs/testing/tindeq-api-audit.md) §8.

---

## 4. The idle timeout runs while a client is connected — *behavioural*

`deep_sleep_task` checks only that no measurement is running, so the 4-minute
timer keeps counting with a client attached (`Device idle for … (connected: true)`).
Connect from an app, spend four minutes in its UI without issuing a command, and
the device sleeps mid-session — with the same no-wake-source consequence as
issue 1.

Making an active connection count as activity is a one-line change. It is left
open deliberately: it costs battery life on a device left connected, and that is a
product decision.

**Related:** [`docs/testing/tindeq-api-audit.md`](docs/testing/tindeq-api-audit.md) §2 and §3.
