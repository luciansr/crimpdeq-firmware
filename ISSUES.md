# Known issues

> These captures and commands describe the original XIAO ESP32-C3 target. The
> `controller/nrf52840` port keeps the protocol behavior, and its System OFF
> behaviour has since been **checked against the code and carries over
> unchanged** — see §1. External-SWD behaviour still differs: this board has no
> probe attached, so the recovery route is the factory bootloader over USB
> (`cargo run -p crimpdeq-hil --bin flash`), not SWD.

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

## 1. A client's Shutdown command strands the device — *fixed, and configurable*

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

**Fixed, by option 3 below.** `progressor::state::OnShutdown` decides what `0x6E`
means, and it defaults to `GoIdle`: the command stops any measurement and leaves
the device idle, and only the idle timeout can still reach System OFF.

It is a **parameter threaded from the binary** — `ON_SHUTDOWN` in `main.rs`, down
through `board::ble::serve` (which forwards it without interpreting it) to
`control::serve` and `state::process`. It was briefly a field on `DeviceState`,
which was wrong twice over: it is not state, since it never changes after boot,
and putting it there made every consumer of the device state carry a decision
none of them make.

The reasoning is that **a disconnect is not a user asking to power down.** On a
device with a physical switch — which is the intended build — the user already
has an unambiguous power-off affordance, and one that gives genuinely zero draw
rather than System OFF's residual microamps. Letting a closing browser tab reach
System OFF buys nothing and costs a device that appears broken.

This is a deliberate deviation from the published protocol, so the literal
behaviour is still available: set `ON_SHUTDOWN` to `OnShutdown::PowerOff`, for a
build with no physical switch where `0x6E` is the user's only way to power down.

**The options considered**, in increasing order of behaviour change:

1. Arm a timer or GPIO wake source so the device can return on its own. Still
   worth doing on its own merits — it would make the idle timeout recoverable
   too, which nothing here addresses.
2. Do not deep-sleep while USB is attached — the bench case, where the cost is
   highest and the battery saving is zero.
3. Treat `0x6E` as "stop measuring and idle" rather than "power off", and let only
   the idle timeout reach deep sleep. **This is what shipped.**

**Confirmed present on nRF52840**, by reading the port rather than by capture.
`BoardPower::power_off` (`crates/boards/nrf52840-xiao/src/ports.rs`) writes
`POWER.SYSTEMOFF` and then parks in `wfe` forever. **No wake source is armed
anywhere in the tree** — no GPIO `SENSE`, no `DETECT`, no LPCOMP, no NFC field
wake; grepping the board crate for any of them finds nothing. So the ESP32-C3
conclusion carries over exactly, and this board is *worse* off in one respect:
there is no SWD probe attached, so the only recovery is the reset button or the
factory bootloader over USB.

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

## 3. A run's timestamps did not start at zero — *fixed, test-mode only*

**Symptom.** An app plotted each run at an arbitrary offset along its time axis.

**Evidence.** The Tindeq API defines the timestamp as "microseconds since the
measurement was started". A controlled run — stop, wait 300 ms, start, keep the
very first packet — reported a first timestamp of **6 756 250 µs** where the
contract says **6250 µs** (the centre of the first averaging window at 80 Hz).
The shared HIL session independently showed 7 756 250 µs, and a later capture at
320 Hz showed 6 439 062 µs against a contract of 1562 µs.

**Cause: the mock's pacer replayed every tick it missed while stopped.** Not the
resampler, which was the obvious suspect and was innocent — `0x65` reaches
`DeviceState::start_measurement`, the epoch bump happens, and `Decimator::reset()`
runs. All three were correct.

The mock was paced by an embassy `Ticker`, whose `next()` advances its deadline by
one period per tick and **never skips a missed one**. The measurement loop polls
the pacer only while a run is active, so every second spent stopped left
`ADC_RATE_HZ` ticks already due. The next run consumed them back to back, as fast
as the CPU could synthesise samples, with nothing ever suspending because every
deadline was already in the past. The resampler's counter advanced honestly
through all of them, so the run's first *delivered* packet was already thousands
of samples in.

Measured at 320 Hz: a 30 s pause made the following run produce ~9600 samples in
under a second, overrun the packet queue, and log **2928 dropped packets blamed on
BLE** — a diagnostic naming the wrong culprit, since the link was fine.

**Scope: test-mode builds only.** Real drivers wait on a hardware ready signal —
HX711 on DOUT, NAU7802 on the `CR` bit, ADS1220 on DRDY — and none of the
supported converters has a conversion FIFO, so an idle stretch leaves at most one
conversion waiting. Nothing accumulates. A production build never had this defect,
which is also why it took a mock to find it.

**Fix.** `LoadCell::start_run()` makes the run boundary part of the sensor
interface (no-op by default, called for every sensor on the epoch change);
`Pacer::reset()` is required rather than defaulted; and `paced::Schedule` in
`crates/core` holds the deadline arithmetic, host-tested, dropping missed ticks
instead of replaying them.

**Verified.** At 320 Hz, a 10 s run after a 30 s idle went from 2960 samples to
3180, back-to-back runs deliver a full 3200, and no drop warning appears at any
run boundary. The full HIL suite at 1000 → 1000 passes 25 of 25.

**What remains, and it is not this defect.** With `--settle-ms 0`, four
consecutive 1000 Hz runs reported first timestamps of 22500, **500**, 22500,
22500 µs. The 500 µs run is the contract exactly, so the device's origin is right;
what varies is whether the *opening packet is delivered*. When it is not, exactly
one packet is missing, with no drop counted on the device and no gap in the
capture. That race is in the subscription path — peripheral stack, Windows, or
`btleplug` — and is **not** root-caused, so
`a_run_starts_its_clock_from_zero` tolerates one packet and says why. A capture on
a second host, or a Linux BlueZ run, would say which side owns it.

**Why it went unnoticed for so long.** Every other timing assertion measures
*spacing*, and spacing is blind to the origin: a run beginning at 250 s is
perfectly spaced, perfectly monotonic and perfectly jitter-free. It passed 24
green tests. The transferable lesson is two-part — ask what an assertion cannot
see, and ask whether a diagnostic can distinguish the thing it names from the
thing upstream of it.

**Related:** [`docs/testing/tindeq-api-audit.md`](docs/testing/tindeq-api-audit.md) §8.

---

## 4. The idle timeout ran while a client was connected — *fixed*

`deep_sleep_task` checked only that no measurement was running, so the 4-minute
timer kept counting with a client attached (`Device idle for … (connected: true)`).
Connect from an app, spend four minutes in its UI without issuing a command, and
the device slept mid-session — with the same no-wake-source consequence as
issue 1.

**Fixed.** `app::sleep` now treats a connected client as activity, exactly as it
treats a measurement in progress, and the timer restarts from the disconnect
(`DeviceState::on_ble_disconnected` records activity). The cost is battery life
on a device left connected with nothing happening; that is the trade chosen,
because a device that switches itself off under a user who is still using it,
and cannot switch itself back on, is worse. Covered by
`a_connected_client_holds_off_the_idle_timeout` and
`the_idle_timeout_starts_over_when_the_client_disconnects`.

**Related:** [`docs/testing/tindeq-api-audit.md`](docs/testing/tindeq-api-audit.md) §2 and §3.

---

## 5. `decimate-25` (1000 → 40 Hz) drops ~15% of its packets on the device — *confirmed*

The last unrun rate configuration, run for the first time on the nRF52840. It
fails 2 of 25 HIL tests: `an_idle_link_drops_nothing` and
`notification_rate_is_close_to_target`.

**The resampler is not at fault, which is what this configuration was meant to
test.** Averaging 25 input samples per reported sample is where an accumulator
overflow or a rounding bias would surface first, and neither does. The reported
stream is exactly right:

```
observed report rate 40.00 Hz  (configured 40 Hz, error +0.00%)
first timestamp      12500 us  (expected 12500 us, the centre of the first window)
timestamp spacing    25000.0 us mean, 25000..25000 us range
timestamp jitter     0.00 us stdev
monotonicity         0 backwards, 0 duplicate stamps
malformed packets    0
```

What is wrong is that packets go missing. Across four runs the device delivered
**16.8–17.0 notifications/s against the 20/s it produces** — a shortfall too
consistent to be noise, and just over the test's 15% tolerance.

**The device is discarding them itself**, not losing them in transit. The
firmware's own counter says so:

```
measurement: the previous run discarded 16 packet(s) — the queue filled faster
than it drained at 40 Hz
```

That distinction matters, and it was not available until this run: the
controller/application refactor (`c3646bd`) dropped the warning on the floor —
`Measurement::run` discarded every `Step`, including the one carrying the count
— so a device shedding 15% of its output reported nothing at all. Restored via
`run_with`, and worded as a queue overflow rather than as "BLE could not keep
up", which is what it used to say and which was wrong the one time it fired
loudly (issue 3: the radio was innocent).

**Not root-caused.** The obvious reading is that ~16.9/s is one notification per
connection event at roughly a 59 ms interval, and 20 packets/s cannot fit
through that. Against it: `fast` (1000 → 1000 Hz) sustains ~45 notifications/s
and passes 25 of 25, so there is no hard per-second ceiling — which means the
explanation is about how the queue drains rather than how fast it can. The
connection parameters this configuration negotiates have not been captured.

Worth noting that `SAMPLES_PER_PACKET` targets ~16 packets/s and this
configuration is the one that lands furthest above it while still using small
packets: 40 Hz → 2 samples → 20 packets/s. Whether the fix is packet sizing,
connection-parameter negotiation, or drain policy is exactly what is not yet
established.

**Reproduce** (nRF52840, no probe needed):

```bash
cargo run -p crimpdeq-hil --bin flash -- --no-monitor \
  --features board-xiao-nrf52840,test-mode,mock-rate-1000,report-rate-40,status-led,usb-diag
cargo run -p crimpdeq-hil --bin monitor -- --send clear
CRIMPDEQ_HIL_NO_FLASH=1 CRIMPDEQ_HIL_CONFIG=decimate-25 \
  cargo test -p crimpdeq-hil -- --ignored --test-threads=1
```

Every other configuration — `default`, `decimate-2`, `decimate-4`, native 320,
and `fast` — is 25 of 25.

---

## 6. Both status LEDs had inverted PWM polarity — *fixed, root cause below*

The external WS2812 on D6 had never been seen working, and CLAUDE.md carried it
for months as "unverified — on a board with none wired". With one actually
wired it lit **steady white and ignored every frame**, which reads exactly like
a wiring fault. It was not: the firmware had never been able to drive it.

nRF PWM puts the waveform polarity in the **most significant bit** of each
sequence sample, and `embassy_nrf::pwm::DutyCycle` names the two cases from the
*counter's* point of view rather than the waveform's:

- `normal` (bit clear) — high while the counter is **at or above** the value
- `inverted` (bit set) — high while the counter is **below** the value

Every frame word was written as a bare tick count, so every one of them was
`normal`. The consequences:

| Word | Intended | Actual |
| ---- | -------- | ------ |
| `ZERO_HIGH_TICKS = 6` | 375 ns high, 875 ns low | 375 ns **low**, 875 ns **high** |
| `ONE_HIGH_TICKS = 13` | 812 ns high, 437 ns low | 812 ns **low**, 437 ns **high** |
| `RESET_WORD = 0` | line low for 80 us (latch) | line **high** for 80 us |

So the data line sat high most of the time and never presented a valid reset.
The part never latched a frame and stayed in its power-on state — which on this
LED is white. Setting the polarity bit on all three words fixes it; the external
LED now cycles red/green/blue/white correctly under `led-self-test`.

**The same convention had the onboard RGB backwards too**, and this is the part
worth remembering, because it presented completely differently. `write_onboard`
pre-inverted for the active-low channels (`255 - colour`) and then passed that
to `normal`, which inverts again. Net effect: full red drove the red channel
*off*, and black drove all three channels fully on. Nobody caught it because
"the colours are wrong" reads as a colour-model problem, and the colour model in
`crimpdeq_core::status` is heavily unit-tested — so the tested component was
innocent and the untested one three layers down was at fault. The fix is to drop
the pre-inversion: `normal(v)` is low for exactly `v` of 255 ticks, which is
already the active-low brightness.

**Why neither showed up in any test.** Both are one bit in a value that stays
legal either way, so nothing errors, nothing warns, and every host test passes —
the colour model is host-tested, but what the PWM peripheral does with a
`DutyCycle` is not reachable from a laptop. The HIL suite is 25 of 25 with the
LED completely broken, because no test looks at it. And the one diagnostic that
existed, `led-self-test`, **drove only the onboard LED and could not even
compile** (no `embassy-executor` architecture selected, and `memory.x` lived in
the binary crate so nothing in the board crate could link).

**How to avoid repeating it.** The guard added here is
`crates/boards/nrf52840-xiao/src/ws2812.rs`'s block of `const` assertions: the
polarity bit must be set on every word, and the tick counts underneath it must
still be the datasheet's. That is not a substitute for looking at the LED, which
is why `led-self-test` now drives both indicators and its module docs carry the
diagnosis order. The general lesson is the one this repo keeps relearning: when
a symptom points at hardware you cannot see, check that the diagnostic aimed at
that hardware actually runs before believing what it implies.

---

## 7. Calibration writes erased flash underneath the radio — *fixed, not yet run on a board*

`storage::FlashStorage::write` erased and wrote the calibration page directly
through `NVMC`. A page erase stalls the CPU for up to ~85 ms, and the stall
includes every interrupt handler, because they execute from the flash that is
busy — so MPSL's radio and timer handlers froze too. Calibration commands only
arrive over a live connection, so the likely outcome was an MPSL assert and a
reset *between* the erase and the write: the old factor gone, the new one never
written. The comment claiming "the radio is unaffected" was wrong.

**Fixed** by writing through `nrf_mpsl::Flash`, which does the erase and write
inside an MPSL timeslot the radio is not using. MPSL is now initialised with one
timeslot session. The storage port stays synchronous for `crimpdeq-core`: a write
is staged in RAM and made durable by `storage::storage_task`; reads see the staged
blob until it lands, and `flush_pending` (called before System OFF) waits for it.

**To verify on hardware:** connect, add two calibration points, disconnect,
power-cycle, and confirm `GetCalibration` returns the new factor and the boot log
has no `UNCALIBRATED` line.

---

## 8. One panic left the device dead until all power was removed — *fixed*

A panic or fault retains a crash record and resets; the next boot saw it and
entered safe mode, which runs the USB console and never starts BLE. That held in
**every** build, including one without `usb-diag`, where nothing could ever send
the `clear` that leaves safe mode. The record survives a pin reset, so pressing
reset put the board straight back into safe mode.

**Fixed.** Safe mode is entered only when `usb-diag` is compiled in **and** USB
power is present — i.e. when a host could actually use it. Otherwise the boot is
`BootDecision::Recovered`: it logs that the previous boot failed and boots
normally. The record is kept for this boot's journal and cleared by
`boot_completed`.
