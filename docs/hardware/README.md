# Crimpdeq hardware connection manuals

Wiring guides for building a Crimpdeq force sensor around an **ESP32-C3** and one
of the supported 24-bit load-cell ADCs. Pick the guide for your ADC:

| ADC     | Interface | Guide                    | Firmware feature |
|---------|-----------|--------------------------|------------------|
| HX711   | 2-wire    | [hx711.md](hx711.md)     | `sensor-hx711`   |
| NAU7802 | I2C       | [nau7802.md](nau7802.md) | `sensor-nau7802` |
| ADS1220 | SPI       | [ads1220.md](ads1220.md) | `sensor-ads1220` |

All three builds share the same power section (LiPo + switch + charging) and the
same battery-sense divider; only the ADC wiring differs.

## Bill of materials (common)

- **LiPo battery** — single cell, 3.7 V nominal (e.g. 500–1000 mAh).
- **ESP32-C3 board** — Seeed **XIAO ESP32-C3** (has an on-board LiPo charger and
  `BAT+`/`BAT-` pads) or an **ESP32-C3-DevKit**.
- **Load cell** — a Wheatstone-bridge cell, e.g. a WH-C100 crane scale (4 wires:
  `E+`, `E-`, `S+`, `S-`; commonly red/black/green/white).
- **Load-cell ADC breakout** — HX711, NAU7802 (e.g. SparkFun Qwiic Scale) or
  ADS1220 (e.g. a CJMCU-1220 board).
- **Power switch** — SPST slide/toggle switch, in series with the battery `+` line.
- **Battery-sense divider** — `R1 = 33 kΩ` (top) and `R2 = 10 kΩ` (bottom).
- USB-C cable for charging/flashing.

## Power and charging (all ADCs)

```mermaid
flowchart LR
    USB[USB-C] -->|charge| CHG[LiPo charger<br/>on XIAO]
    LIPO[LiPo 3.7V +] --> SW[Power switch]
    SW --> BAT[ESP32-C3 BAT+ / VBAT]
    LIPO_N[LiPo -] --> GND[GND]
    CHG --- LIPO
```

- Put the **power switch in series with the LiPo `+`** wire, between the battery
  and the board's battery input (`BAT+` on the XIAO). This cuts power to the whole
  device; the USB-C charger still works when plugged in.
- On the **XIAO ESP32-C3**, solder the LiPo (through the switch) to the bottom
  `BAT+`/`BAT-` pads. On a **DevKit**, feed the switched battery into the board's
  battery/5V input per its documentation.
- Power the ADC breakout from the board's **3V3** and **GND**.

## Battery sense divider (all ADCs)

The firmware reads the battery through a divider and applies `V_batt = V_adc *
(33k + 10k) / 10k`.

```
LiPo+  ──[ R1 = 33k ]──┬──►  ADC sense pin
                       │
                     [ R2 = 10k ]
                       │
                      GND
```

| Board            | Battery sense pin        |
|------------------|--------------------------|
| XIAO ESP32-C3    | `A1` = `GPIO3` (ADC1)    |
| ESP32-C3 DevKit  | `GPIO1` (ADC1)           |

> The XIAO does not expose `GPIO1`; it uses `A1`/`GPIO3` instead. Both are ADC1
> channels, so the firmware's battery task works unchanged.

## Safety

- Never charge a LiPo unattended; use a board/charger with proper protection.
- Double-check battery polarity before connecting — reversed polarity destroys
  boards instantly.
- The load cell is rated ~150 kg full scale; do not overload it.
