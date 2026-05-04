# Multi-Sensor Smart Sanitation Monitor

A multi-node ESP32 system for continuous, **objective** monitoring of restroom air quality in commercial / institutional buildings. Each restroom gets a sensor node; a central panel aggregates all of them and raises audible alarms when a restroom needs attention.

---

## Table of Contents

1. [Problem Statement](#problem-statement)
2. [Operating Principle](#operating-principle)
3. [System Architecture](#system-architecture)
4. [Hardware](#hardware)
5. [Pin Configuration](#pin-configuration)
6. [Wiring Diagram](#wiring-diagram)
7. [How the Algorithm Works](#how-the-algorithm-works)
8. [LED Indicator Legend](#led-indicator-legend)
9. [Calibration Procedure](#calibration-procedure)
10. [Network Protocol (UDP JSON)](#network-protocol-udp-json)
11. [Remote Control Commands](#remote-control-commands)
12. [Build & Flash](#build--flash)
13. [Deployment Guide](#deployment-guide)
14. [Troubleshooting](#troubleshooting)
15. [Repository Layout](#repository-layout)

---

## Problem Statement

Cleaning schedules in busy public restrooms are usually time-based: *"clean every 2 hours."* The reality is that some restrooms get heavy use right after a meeting, while others sit clean for half a day. Time-based scheduling means either:

- **Over-cleaning** (waste of staff hours and chemicals), or
- **Under-cleaning** (complaints from occupants).

There is no industry-standard "smell sensor", and most off-the-shelf air-quality devices either:

- Output a single proprietary AQI number with no insight into *why* it changed, or
- React to cleaning chemicals (alcohol, bleach, phenyl) the same way they react to body odors and ammonia — so the system alarms loudest *right after* a clean.

This project solves both problems with a **two-sensor fusion** model that distinguishes "needs cleaning" from "was just cleaned", reports a 0–500 IAQ score, and persistently learns each restroom's normal baseline.

---

## Operating Principle

Each sensor node continuously measures:

| Quantity | Sensor | Purpose |
|---|---|---|
| Ammonia (NH₃) | DFRobot SEN0567 (analog) | Direct urine / fecal odor marker |
| VOC / gas resistance | Bosch BME688 | Broad organic-compound proxy (sweat, food, cleaner) |
| Temperature, humidity, pressure | BME688 | Compensation + RH-stuck and pressure-event detection |

These are fused into a single **IAQ index 0–500** that maps to four levels:

| IAQ | Level | Meaning |
|---|---|---|
| 0 – 35 | **OK** | Normal background |
| 35 – 90 | **INFO** | Slight odor, monitor |
| 90 – 150 | **WARN** | Cleaning recommended |
| ≥ 150 | **ALARM** | Cleaning required (alarm panel beeps) |

Every restroom node broadcasts its state once per second over Wi-Fi UDP. A separate **alarm panel** node listens to all of them and drives a 7-segment WS2812 status bar plus a buzzer.

---

## System Architecture

```
   ┌────────────────────┐    UDP :4210    ┌────────────────────┐
   │  Restroom Node 1   │ ──────────────▶ │                    │
   │  (toilet_sensor2)  │                  │                    │
   └────────────────────┘                  │                    │
   ┌────────────────────┐                  │   Alarm Panel      │
   │  Restroom Node 2   │ ──────────────▶ │   (toilet_alarm    │
   └────────────────────┘                  │    _module)        │
            ...                            │                    │
   ┌────────────────────┐                  │   - 8 status LEDs  │
   │  Restroom Node 7   │ ──────────────▶ │   - Buzzer         │
   └────────────────────┘                  │   - Silence button │
                                           └─────────┬──────────┘
                                                     │
                            UDP :4211 (CLEAN cmd)    │
            ◀────────────────────────────────────────┘
```

- Up to 7 sensor nodes per panel (NODE_ID 1..7).
- All traffic is UDP broadcast — no MQTT broker, no cloud, no internet required.
- Same Wi-Fi SSID / subnet for every node.

---

## Hardware

### Sensor Node — Bill of Materials

| Item | Notes |
|---|---|
| ESP32 DevKit v1 (or any ESP32 with ADC1) | WROOM-32 module is fine |
| Bosch BME688 breakout (I²C 0x76) | Gas + T/RH/P |
| DFRobot SEN0567 NH₃ sensor (3-pin analog OUT) | Needs ~24 h burn-in for stable readings |
| WS2812B LED strip, 8 pixels | Status + odor bar |
| 5 V → 3.3 V buck or USB-powered | NH₃ sensor wants 5 V; ESP32 logic 3.3 V |
| 1000 µF capacitor across LED-strip 5 V | Standard WS2812 hygiene |
| 330 Ω resistor in series with LED data | Optional but recommended |
| Enclosure with vented section for sensors | Avoid direct splash |

### Alarm Panel — Bill of Materials

| Item | Notes |
|---|---|
| ESP32 DevKit | |
| WS2812B strip, 8 pixels | LED0 = panel status, LED1..7 = restrooms 1..7 |
| Active-LOW buzzer | LOW = beep |
| Momentary push-button | Silence / self-test trigger |

---

## Pin Configuration

### Sensor Node (`toilet_sensor2`)

| Pin | Function | Notes |
|---|---|---|
| **GPIO 21** | I²C SDA | BME688 |
| **GPIO 22** | I²C SCL | BME688 |
| **GPIO 34** | NH₃ analog in (ADC1_CH6) | Input-only pin, no pull-ups needed |
| **GPIO 16** | WS2812 data out | 8 pixels |
| **GPIO 0** | Calibration button (BOOT) | Active LOW, internal pull-up |
| **3V3 / GND** | Power for BME688, LEDs (logic) | |
| **5V / GND** | Power for SEN0567 NH₃ sensor | Required by sensor |

### Alarm Panel (`toilet_alarm_module`)

| Pin | Function |
|---|---|
| **GPIO 5** | WS2812 data out (8 pixels) |
| **GPIO 18** | Buzzer (active-LOW) |
| **GPIO 19** | Silence / self-test button (to GND) |

---

## Wiring Diagram

### Sensor Node

```
                          ESP32 DevKit
                       ┌─────────────────┐
              5V ──────┤ VIN         3V3 ├────┬─── BME688 VCC
             GND ──────┤ GND         GND ├────┴─── BME688 GND
                       │                 │
   BME688 SDA ─────────┤ GPIO 21         │
   BME688 SCL ─────────┤ GPIO 22         │
                       │                 │
   SEN0567 OUT ────────┤ GPIO 34         │
   SEN0567 VCC ─── 5V  │                 │
   SEN0567 GND ─── GND │                 │
                       │                 │
   WS2812 DIN ─[330Ω]──┤ GPIO 16         │
   WS2812 5V  ─── 5V   │                 │
   WS2812 GND ─── GND  │                 │
                       │                 │
   (BOOT button —      │ GPIO 0          │
    already on board)  │                 │
                       └─────────────────┘
```

Place a 1000 µF cap from 5 V to GND near the LED strip.

### Alarm Panel

```
                          ESP32 DevKit
                       ┌─────────────────┐
   WS2812 DIN ─[330Ω]──┤ GPIO 5          │
   Buzzer (-)─────────┤ GPIO 18 (LOW=ON)│
   Buzzer (+)─── 5V    │                 │
                       │                 │
   Button leg 1 ──────┤ GPIO 19         │
   Button leg 2 ─── GND│                 │
                       └─────────────────┘
```

---

## How the Algorithm Works

### 1. NH₃ index (0..500)

The SEN0567 outputs a slowly-drifting voltage. We learn a per-node baseline `Vb` and compute:

```
delta = V - Vb
norm  = clamp( delta / NH3_DELTA_FULLSCALE_V , 0..1 )
NH3_index = norm * 500
```

The baseline adapts with three different rates:

- During warmup (first 10 min): fast (α = 0.02)
- Idle / clean conditions: slow (α = 0.002)
- Dirty conditions (rising voltage): very slow (α = 0.0002)

This means a fresh-air baseline learns quickly on first install but never normalizes a dirty restroom.

### 2. Gas score from BME688

Gas resistance falls when air gets dirtier. We track a slowly-adapting baseline `Rb` and compute:

```
ratio = Rb / Rnow      # > 1 = worse
x     = clamp( (ratio - 1) / 3 , 0..1 )
gas_score = (x * x) * 500
```

If no NVS-stored baseline exists, the node seeds it from the **median** of the first 60 s of valid readings (more robust than first-sample seeding).

### 3. Fused IAQ

```
IAQ = 0.7 * NH3_index + 0.3 * gas_score + RH_penalty
```

`RH_penalty` adds up to 60 points when humidity is above 75 %. Sustained > 96 % RH for 20 min triggers an independent "RH stuck high" alarm (probably a wet floor or no exhaust fan).

### 4. Cleaning suppression

Restroom chemicals look identical to a strong odor on a VOC sensor. We suppress alarms when **either**:

- **Auto detect** — a sudden RH spike (≥ 8 %) **and** NH₃ index stays low (≤ 40). This is the signature of mopping with disinfectant.
- **Manual command** — a `CLEAN:<minutes>` UDP packet is received (see below).

While suppressed, IAQ is multiplied by 0.30 and the ALARM threshold cannot trip.

### 5. Baseline lock (anti-poisoning)

A naïve adaptive baseline has a critical flaw: **if power is restored while the restroom is dirty, the dirty air becomes the new "normal" within minutes.** This system prevents that with two layers:

- For the first **30 min** after boot, baseline learning is locked upward (it can fall but cannot rise).
- After 30 min, the lock only releases after **5 min of sustained clean air** (NH₃ index ≤ 25 and gas resistance within 10 % of baseline).
- A user-initiated calibration (long-press BOOT) immediately overrides the lock for the rest of the session.

### 6. Flatline / maintenance detection

A failed sensor often produces a *constant* reading instead of an obvious error. The node tracks two timescales:

- **Stage A** — NH₃ unchanged > 2 mV for 15 min, **or** gas resistance unchanged > 1 % for 30 min → that sensor's weight in the IAQ fusion drops to 25 %. No external alarm.
- **Stage B** — NH₃ flat for 12 h, **or** gas flat for 24 h → `maint_required = true` is broadcast in the JSON. The alarm panel surfaces this as a slow magenta tick on that restroom's LED.

### 7. Watchdog

Every loop iteration calls `esp_task_wdt_reset()`. If anything (I²C bus wedged, network stack hang) blocks the loop for > 30 s, the chip resets cleanly.

---

## LED Indicator Legend

### Sensor Node (8 pixels)

| LED | Meaning |
|---|---|
| LED 0 | Wi-Fi status. White = connected, blinking orange = disconnected. |
| LED 1..7 | Odor bar. Green → yellow → red as IAQ rises. Full bar = at or above ALARM threshold. |

Special animations override the bar:

- **Chase pattern** — Wi-Fi connecting
- **Fast white/orange alternating** — calibration sampling in progress
- **3 quick white pulses** — calibration succeeded
- **3 quick orange pulses** — calibration failed (not enough samples)

### Alarm Panel (8 pixels)

| LED | Meaning |
|---|---|
| LED 0 | Panel status (green = all OK, red = at least one ALARM, etc.) |
| LED 1..7 | Per-restroom level. Green=OK, blue=INFO, yellow=WARN, red=ALARM, gray=offline, magenta tick = maintenance. |

---

## Calibration Procedure

The first thing every new install needs is a clean-air calibration:

1. Wait at least **1 minute** after boot (warmup gate).
2. Make sure the restroom is **freshly cleaned and well-ventilated**.
3. Hold the **BOOT button** on the ESP32 for **5 seconds**.
4. The LED strip switches to a fast white/orange alternating animation. Sampling lasts **2 minutes**.
5. Result:
   - **3 white pulses** = success. New baselines saved to NVS.
   - **3 orange pulses** = failed (not enough valid samples). Try again.

Calibration immediately clears the boot-window baseline lock, so newly installed nodes can be commissioned even within the first 30 minutes.

---

## Network Protocol (UDP JSON)

Each sensor node broadcasts a JSON packet to **255.255.255.255:4210** every 1 s.

```json
{
  "node_id": 1,
  "type": "bathroom",
  "uptime_s": 12345,
  "env":  { "t_c": 24.31, "rh": 52.7 },
  "nh3":  { "raw": 1820, "mV": 1453.2, "ppm": -1,
            "baseline": 0.823, "index": 47 },
  "bme":  { "p_hpa": 1011.8, "p_dpa_5s": -3,
            "gas_ohms": 142500, "gas_base": 168000 },
  "iaq":  { "index": 78, "level": 1 },
  "odor": { "level": 1, "state": "INFO", "score": 78 },
  "flags": {
    "warmup": false, "cleaning": false, "manual_clean": false,
    "suppressed": false, "base_locked": false, "user_cal": true
  },
  "maint": {
    "required": false, "since_ms": 0,
    "nh3_flatA": false, "gas_flatA": false,
    "nh3_flat":  false, "gas_flat":  false
  },
  "health": { "sensor_ok": true, "bme_ok": true,
              "nh3_ok": true, "calibrated": true },
  "ts_ms": 12345678
}
```

The `odor` block mirrors `iaq` and is kept as a stable, simple subset for any third-party alarm panel that just needs `level` and `score`.

---

## Remote Control Commands

Send a UTF-8 UDP packet to **255.255.255.255:4211** (or directly to the node's IP):

| Command | Effect |
|---|---|
| `CLEAN:15` | Suppress alarms for 15 minutes (cleaning in progress). Capped at 240. |
| `CLEAN:0` | Same as `CLEAN:15` (default). |
| `NORMAL` | Clear any active manual-clean window. |

Example from a Linux/Mac shell:

```bash
echo -n "CLEAN:20" | nc -u -w1 -b 255.255.255.255 4211
```

The active manual-clean window is reflected in `flags.manual_clean` in the next broadcast.

---

## Build & Flash

### Required Arduino libraries

Install via Library Manager:

- **Adafruit BME680 Library** (used for BME688 too)
- **Adafruit Unified Sensor**
- **Adafruit NeoPixel**
- **ArduinoJson** (v6 or newer)
- **FastLED** (alarm panel only)

Built-in to the ESP32 core (Espressif Arduino):

- `WiFi`, `WiFiUdp`, `Preferences`, `Wire`, `esp_task_wdt`

### Configuration

Edit the `// EDIT HERE` block at the top of `toilet_sensor2.ino`:

```cpp
#define WIFI_SSID  "YourSSID"
#define WIFI_PASS  "YourPassword"
static const uint8_t NODE_ID = 1;   // unique 1..7 per restroom
```

Same for `toilet_alarm_module.ino` (Wi-Fi only — node IDs are received over UDP).

### Board settings (Arduino IDE)

- Board: **ESP32 Dev Module**
- Upload Speed: 921600
- Flash Size: 4 MB
- Partition Scheme: Default 4MB with spiffs
- Core Debug Level: None

---

## Deployment Guide

1. **Burn-in** every NH₃ sensor in clean air, powered, for at least **24 hours** before installation. Skipping this gives wildly drifting baselines for the first day.
2. **Mount the node** in the restroom about **1.5 – 1.8 m above the floor**, away from direct splash but not in the exhaust airflow path. Avoid being directly above a urinal — too saturated.
3. **Power**: 5 V via USB. The NH₃ sensor needs the full 5 V rail; ESP32 regulates to 3.3 V on its own.
4. **First boot**: let the node run for 30 minutes in clean air. The baseline lock will release automatically. Optionally run a manual calibration to skip the wait.
5. **Verify** on the alarm panel that the restroom's LED is green and the JSON shows `"calibrated": true`.
6. **Repeat** for each restroom (NODE_ID 1..7).
7. **Mount the alarm panel** at the cleaning desk / housekeeping station with a clear view of all 7 LEDs.

### Per-restroom tuning

If a restroom alarms too often or too rarely, adjust these constants in `toilet_sensor2.ino` for that node:

```cpp
#define IAQ_INFO_TH   35.0f
#define IAQ_WARN_TH   90.0f
#define IAQ_ALARM_TH  150.0f
```

Lower values = more sensitive.

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `nh3_ok: false` | Sensor not getting 5 V, or burn-in not complete | Check VCC; let it run 24 h |
| `bme_ok: false` | Wrong I²C address or bad wiring | Try 0x77, swap SDA/SCL, check pull-ups (BME688 boards usually have them) |
| Node alarms right after every cleaning | Cleaning chemicals trigger gas sensor | Send `CLEAN:20` from the cleaning cart, **or** rely on the auto RH-spike detector |
| All LEDs full red even in clean air | Old saturating LED bar bug | Update to the latest firmware (this fix is in current `toilet_sensor2.ino`) |
| Node "freezes" after a power glitch | Pre-WDT firmware | Update — the watchdog resets the chip in ≤ 30 s now |
| Baseline drifted up after the chip lost power during dirty conditions | Working as designed | Wait for the 5-min clean-stable window, or run a manual calibration |
| `maint.required: true` | One sensor hasn't moved in 12+ h | Tap / clean the sensor; if persistent, replace it |

Serial monitor at **115200 baud** prints one diagnostic line per second.

---

## Repository Layout

```
toilet_sensor/
├── README.md                                  this file
├── toilet_sensor2.ino/
│   └── toilet_sensor2.ino.ino                 sensor node firmware (per restroom)
└── toilet_alarm_module.ino/
    └── toilet_alarm_module.ino.ino            central panel firmware
```

Two Arduino sketches: flash **`toilet_sensor2.ino.ino`** to each restroom node (one per bathroom, with a unique `NODE_ID`), and **`toilet_alarm_module.ino.ino`** to the panel ESP32.

---

## License

(Add your license of choice — MIT, Apache 2.0, or proprietary.)
