# Driving Crimpdeq by hand with nRF Connect

nRF Connect for Mobile (Nordic Semiconductor, iOS/Android) is a generic BLE
client. It can do everything the Tindeq app does, but manually — which makes it
the right tool for checking whether the *firmware* is correct, independently of
whether any particular app likes it.

Everything here is derived from [`crates/firmware/src/ble.rs`](../../crates/firmware/src/ble.rs)
and [`crates/core/src/progressor.rs`](../../crates/core/src/progressor.rs).

---

## 1. Find the device

**Scanner tab → pull down to refresh.**

The device advertises with a **complete local name** taken from the `DEVICE_NAME`
build variable — `Progressor_7125` by default. Tindeq's own apps scan for the
`Progressor_` prefix, so the prefix must stay even in test-mode builds.

To cut through a noisy room, tap the filter bar:

- **Name filter:** type `Progressor`
- **RSSI filter:** drag to about −70 dBm if the board is on the desk in front of you
- **UUID filter:** `7e4e1701-1ea6-40c9-9dcc-13d34ffead57`

### What a correct advertising packet looks like

Tap **RAW** under the device entry to see the bytes. `advertising_data()` builds
the advertising PDU and `SCAN_RESPONSE_DATA` the scan response:

| Where | Bytes | Meaning |
| ----- | ----- | ------- |
| ADV | `02 01 06` | length 2, type `0x01` Flags, `0x06` = LE General Discoverable + BR/EDR Not Supported |
| ADV | `10 09 50 72 6F 67 72 65 73 73 6F 72 5F 37 31 32 35` | length 16, type `0x09` Complete Local Name, `"Progressor_7125"` |
| SCAN RSP | `11 07` + 16 bytes | length 17, type `0x07` Complete List of 128-bit Service UUIDs |

The service UUID appears **byte-reversed** in the packet, because BLE sends
128-bit UUIDs little-endian. So `7e4e1701-1ea6-40c9-9dcc-13d34ffead57` goes out
as `57 AD FE 4F D3 13 CC 9D C9 40 A6 1E 01 17 4E 7E`. If you see that sequence,
the scan response is correct.

The name AD is capped at 22 bytes of name (31-byte PDU − 3 for flags − 2 for the
name header − 4 reserved by the buffer). A longer `DEVICE_NAME` is rejected at
build time rather than truncating the packet.

---

## 2. Connect and find the characteristics

Tap **CONNECT**. Under **Client** you will see the Progressor service. nRF Connect
shows unknown 128-bit UUIDs as "Unknown Service" — that is expected, Nordic has
no entry for Tindeq's vendor UUIDs.

| Item | UUID | Properties |
| ---- | ---- | ---------- |
| **Progressor service** | `7e4e1701-1ea6-40c9-9dcc-13d34ffead57` | — |
| **Data Point** | `7e4e1702-1ea6-40c9-9dcc-13d34ffead57` | Notify |
| **Control Point** | `7e4e1703-1ea6-40c9-9dcc-13d34ffead57` | Write, Write Without Response |

You will also see the standard Generic Access / Generic Attribute services. Ignore
them.

### Subscribe to Data Point notifications

Next to **Data Point**, tap the **three downward arrows** icon (⤓⤓⤓). It turns
solid once the subscription is active, and nRF Connect writes `01 00` to that
characteristic's Client Characteristic Configuration Descriptor for you.

**Do this before starting a measurement**, or the first packets go nowhere.

---

## 3. Writing commands

Next to **Control Point**, tap the **upward arrow** (↑). Set the format selector
to **BYTE ARRAY** and type the hex with no `0x` and no spaces.

The characteristic supports both Write and Write Without Response. nRF Connect
lets you pick; **use Write (with response)** — you get an acknowledgement, which
tells you the write was accepted rather than silently dropped. Write Without
Response is only worth using when you are hammering commands and do not care.

### Command table

| Command | Hex to write | Reply | Notes |
| ------- | ------------ | ----- | ----- |
| Tare scale | `64` | none | Zeroes at the current load |
| Start measurement | `65` | stream of `01` notifications | Subscribe first |
| Stop measurement | `66` | final partial packet | Do this before reading the battery |
| Start peak RFD | `67` | none | Accepted but not implemented |
| Start peak RFD series | `68` | none | Accepted but not implemented |
| Add calibration point | `69` + f32 kg | `05` then `06` notifications | See below |
| Save calibration | `6A` | none | Accepted but not implemented |
| Get app version | `6B` | `00` + ASCII | e.g. `2.0.4` |
| Get error information | `6C` | none | Accepted but not implemented |
| Clear error information | `6D` | none | Accepted but not implemented |
| Shutdown | `6E` | none | Enters deep sleep — you will have to reset the board |
| Sample battery | `6F` | `00` + u32 mV | Does **not** reset the idle timer |
| Get Progressor ID | `70` | `00` + 6 bytes | |
| Get calibration | `72` | `05` + `06`×n | Crimpdeq extension, not Tindeq |
| Default calibration | `74` | `05` notification | Crimpdeq extension, not Tindeq |
| Test-mode config | `7F` + sub + arg | varies | **Test-mode builds only**, see below |

Anything not in this table is logged as an unsupported opcode and ignored.

### Add calibration point (`69`)

The payload is opcode + a little-endian `f32` of the known weight in kilograms.

| Weight | Hex to write |
| ------ | ------------ |
| 0 kg | `6900000000` |
| 10 kg | `6900002041` |
| 12.5 kg | `6900004841` |
| 20 kg | `690000A041` |
| 25 kg | `690000C841` |

To get the bytes for any other weight, in Python:

```python
import struct; print(("69" + struct.pack("<f", 12.5).hex()).upper())
```

Two points at different weights are needed before a factor is fitted.

### Test-mode commands (`7F`)

These exist **only** in a build with the `test-mode` feature. In any other build
`7F` is an unknown opcode and is ignored — the variant does not exist in the
firmware at all. Layout is `7F` + sub-command + little-endian `f32`.

| Action | Hex | Argument |
| ------ | --- | -------- |
| Waveform → constant | `7F0100` | — |
| Waveform → sine | `7F0101` | — |
| Waveform → ramp | `7F0102` | — |
| Waveform → step | `7F0103` | — |
| Waveform → chirp | `7F0104` | — |
| Waveform → hangboard | `7F0105` | — |
| Waveform → table replay | `7F0106` | — |
| Waveform → critical force | `7F0107` | — |
| Amplitude 20 kg | `7F020000A041` | f32 kg |
| Amplitude 45 kg | `7F0200003442` | f32 kg |
| Offset 0 kg | `7F0300000000` | f32 kg |
| Frequency 1 Hz | `7F040000803F` | f32 Hz |
| Frequency 3 Hz | `7F0400004040` | f32 Hz |
| Chirp end 20 Hz | `7F050000A041` | f32 Hz |
| Period 10 s | `7F0600002041` | f32 s |
| Noise 0.05 kg | `7F07CDCC4C3D` | f32 kg |
| Restart phase | `7F08` | — |
| Query configuration | `7F09` | replies with a `7F` notification |

Changing any parameter restarts the waveform phase, so the new shape begins
cleanly instead of jumping mid-cycle.

---

## 4. Reading notifications by hand

Every Data Point notification is **`[response code] [payload length] [payload…]`**,
and every multi-byte field inside is **little-endian**.

| Code | Meaning | Payload |
| ---- | ------- | ------- |
| `00` | Command response | battery `u32` mV, or ASCII version, or 6-byte ID |
| `01` | Weight measurement | n × (`f32` kg, `u32` µs) |
| `02` | RFD peak | not implemented |
| `03` | RFD peak series | not implemented |
| `04` | Low power warning | empty |
| `05` | Calibration factor | `f32` |
| `06` | Calibration point | `f32` raw, `f32` kg |
| `7F` | Test-mode config | see the client source |

### Worked example

A measurement notification at the default 80 Hz report rate, 5 samples per packet:

```
01 28 00 00 A0 41 6A 18 00 00 33 33 A3 41 3E 49 00 00 ...
```

- `01` — weight measurement
- `28` — 0x28 = 40 payload bytes = 5 samples × 8

First sample, bytes `00 00 A0 41 6A 18 00 00`:

- Weight `00 00 A0 41`. Reverse for little-endian → `41 A0 00 00` → IEEE-754 →
  **20.0 kg**
- Timestamp `6A 18 00 00`. Reverse → `0x0000186A` = **6250 µs**

Second sample, bytes `33 33 A3 41 3E 49 00 00`:

- `41 A3 33 33` → **20.4 kg**
- `0x0000493E` = **18750 µs**

The timestamps step by exactly 12500 µs, which is 1/80 s — the report period. The
first stamp is 6250 µs, half a period, because **the timestamp marks the centre
of the averaging window**, not its start. That offset is intentional and constant;
it does not affect rate or derivative calculations.

### Decoding without doing it in your head

```python
import struct
raw = bytes.fromhex("010028 0000A041 6A180000".replace(" ", ""))
code, length, body = raw[0], raw[1], raw[2:]
for i in range(0, len(body), 8):
    weight, micros = struct.unpack_from("<fI", body, i)
    print(f"{weight:8.3f} kg  @ {micros:>10} us")
```

### Sanity checks

- **Timestamps must increase, always.** A backwards step is a firmware bug.
- **Spacing must be constant.** At 80 Hz it is 12500 µs; at 250 Hz, 4000 µs; at
  320 Hz, 3125 µs. A single larger step means a packet was dropped under BLE
  backpressure — the firmware drops rather than stalls, deliberately, so the gap
  is visible here.
- **Payload length must be a multiple of 8.** Anything else is malformed.
- **A 90 Hz report rate will not be evenly spaced.** 1 000 000 / 90 is 11111.1 µs,
  so stamps alternate between 11111 and 11112 µs. This is expected and does not
  drift; the firmware logs a warning about it at startup.

---

## 5. Connection parameters — MTU, interval, PHY, RSSI

These matter as soon as you go above the default 80 Hz report rate.

- **MTU** — tap the **⋮ menu (top right) → Request MTU**. The current value is
  shown in the log as `MTU changed to N`. A packet of 22 samples is 178 bytes, so
  it needs an ATT MTU of at least 181. iOS negotiates 185 and Android usually 517,
  so a full packet fits without L2CAP fragmentation. **If the MTU comes back below
  181 the high-rate builds will fragment** and throughput will suffer.
- **Connection interval** — shown in the log line
  `Connection parameters updated (interval: N ms, latency: 0, timeout: 4000 ms)`.
  The firmware requests 15–45 ms. At 15 ms and roughly 4 packets per interval, the
  ceiling is about 260 notifications/s.
- **PHY** — **⋮ menu → Set preferred PHY**. The ESP32-C3 supports 1M and 2M (BLE
  5.0). 2M roughly doubles throughput headroom, which matters at 250 Hz and above.
- **RSSI** — shown live on the Scanner tab and next to the connected device.
  Below about −85 dBm you should expect retransmissions and dropped packets, which
  will show as timestamp gaps.

**Rule of thumb for the high-rate builds:** `packets/s = report_rate ÷
samples_per_packet`. At 250 Hz with 15 samples per packet that is ~16.7
notifications/s, which is comfortable. Trouble starts well above 50/s.

---

## 6. Logging and exporting a session

nRF Connect keeps a full log per connection.

1. Open the device's **Log** tab (bottom of the connection screen).
2. Tap the **share icon** (top right).
3. Choose **Export as TXT** (or **Save**). You get every write, notification and
   connection event with timestamps.

Notification payloads are logged in hex, so an exported log can be re-decoded with
the Python snippet above.

For long captures the host client is better suited — it decodes and analyses as it
goes, rather than leaving you a wall of hex:

```bash
python tools/ble_test_client/crimpdeq_client.py measure --seconds 30 --csv run.csv
```

---

## 7. A first end-to-end run

1. Flash a test-mode build (see [`docs/flashing-xiao.md`](../flashing-xiao.md)):
   ```bash
   cargo +nightly run --release --no-default-features --features board-xiao-esp32c3,test-mode,status-led
   ```
2. Scan, filter on `Progressor`, connect.
3. Subscribe to **Data Point**.
4. Write `7F09` to Control Point → a `7F` notification comes back describing the
   waveform and both rates. If nothing comes back, this is not a test-mode build.
5. Write `7F0101` (sine), then `7F0400004040` (3 Hz), then `7F0200003442` (45 kg).
6. Write `65` to start. Notifications should arrive at ~16/s with 5 samples each.
7. Decode one packet by hand using §4 and confirm the weight oscillates and the
   timestamps step by 12500 µs.
8. Write `66` to stop, then `6F` and confirm a plausible battery voltage.
