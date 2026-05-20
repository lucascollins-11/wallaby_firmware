# Wallaby Clarity — Wrist ROM Monitor Firmware

**Capstone Project | University of San Diego | Class of 2026**
**Sponsor: Tom Lupfer, Clarity Design**

---

## A Note to the Next Team

If you are a USD engineering senior picking this project up for the first time, this README is written for you. You are probably in a similar position to where I was at the start of this year, excited, a little uncertain about the scope, and wondering how much of what came before you can actually use.

The short answer: a lot. The building blocks are here. The firmware compiles, flashes, runs, and communicates over Bluetooth. The calibration system works. The web monitor works. There is real, measurable data coming out of this device. It is not perfect, the angle estimation carries an average deviation of roughly ±14°, and there is meaningful work still ahead to close that gap, but the foundation took months of iteration to build and it is a solid one.

Please reach out if you have questions. I mean that genuinely. My contact information is at the bottom of this file.

— **Lucas Collins**, Firmware Lead, 2025–2026

---

## Project Overview

The Wallaby Clarity device is a wrist-worn post-surgical range-of-motion monitor. Its purpose is to track wrist flexion and extension angles in real time and alert a patient when they exceed doctor-prescribed movement limits during recovery.

The device uses two Time-of-Flight sensors to observe the geometry of the wrist from both the dorsal and palmar sides simultaneously. As the wrist bends, the sensor pixel distance patterns change in characteristic ways. A K-Nearest Neighbor algorithm compares live sensor readings against a calibrated database of known-angle patterns to estimate the current wrist angle.

---

## The Team

| Role | Person |
|------|--------|
| Firmware (this repo) | Lucas Collins |
| Mechanical / Enclosure | Kai Marshall |
| PCB / Power | Duncan Geremia |
| Sensor Analysis | Koa Cruz |
| iOS Companion App | Parisa Hariri |
| Test Planning | Andrew Hahne |
| Sponsor | Tom Lupfer, Clarity Design |

---

## Hardware

| Component | Details |
|-----------|---------|
| MCU | Adafruit Feather nRF52832 (PCB-0814 Wallaby) |
| Top sensor | VL53L5CX 8×8 ToF — dorsal side — TWIM0 (SDA=25, SCL=26) |
| Bottom sensor | VL53L5CX 8×8 ToF — palmar side — TWIM1 (SDA=27, SCL=30) |
| LED | RGB status indicator (advertising / connected / alert) |
| Battery | LiPo with ADC voltage monitoring and charging detection |
| Button | Physical pushbutton (PIN_SW1) — advances calibration steps |

**Sensor roles:**
- **Top sensor** measures **extension** — hand moves toward it — reports **positive** angles
- **Bottom sensor** measures **flexion** — hand moves toward it — reports **negative** angles

---

## Firmware Architecture

The codebase was refactored from a single monolithic Arduino `.ino` file into a modular multi-header structure. Each subsystem lives in its own header under `include/`.

```
wallaby_firmware/
├── src/
│   └── main_lucas_collins.cpp   — setup(), loop(), BLE callbacks
├── include/
│   ├── config.h                 — ALL tunable settings and pin assignments
│   ├── calibration_v11.h        — shared types + live calibration routine
│   ├── knn.h                    — calculateAngle() KNN implementation
│   ├── ble_handler.h            — BLE objects, setupBLE(), sendBLE()
│   ├── sensor_setup.h           — I2C buses, sensor init, watchdog recovery
│   ├── led_handler.h            — RGB LED state machine
│   ├── battery.h                — battery ADC, percent, charging status
│   ├── serial_dump.h            — raw pixel dump (Serial trigger)
│   ├── flash_cal.h              — LittleFS save/load calibration to flash
│   ├── saved_cal.h              — paste-in fallback calibration arrays
│   └── t3_database.h            — legacy hardcoded t3 pattern database
├── CLAUDE.md                    — AI assistant context document
├── platformio.ini
├── web_monitor.py               — local web server for live data display
└── monitor.html                 — web UI (calibration + live angle readout)
```

**If you only edit one file for day-to-day tuning, edit `config.h`.** Every meaningful constant lives there — sensor mode, KNN error thresholds, EMA smoothing factor, pin assignments.

---

## Algorithm — Background-Filtered Variance-Weighted Manhattan KNN

### How it works

At calibration time, the user holds the device at a series of known angles (0° to 80° in 10° steps for both extension and flexion — 18 steps total). At each position, 30 sensor frames are captured and averaged into a calibration pattern. Per-pixel standard deviation is also computed from those 30 frames.

At runtime, each new sensor frame is compared against the calibration database using a modified Manhattan distance. Pixels with high variance during calibration (noisy, unreliable) are downweighted by `1/(std+1)`. The three closest matching patterns are blended using inverse-distance weighting to produce a raw angle estimate. An exponential moving average then smooths the output.

Both sensors run independent KNN. The final angle is a confidence-weighted blend, where confidence scales with `validPixels² / (avgError + 1)` — so the sensor with more valid pixels and lower error dominates strongly.

### Key constants (all in config.h)

| Constant | Value | Purpose |
|----------|-------|---------|
| `SENSOR_MODE` | 2 | 0=top only, 1=bottom only, 2=dual |
| `MIN_VALID_PIXELS` | 4 | below this → hold last reading |
| `MAX_KNN_ERROR` | 10.0f | above this → hold last reading |
| `EMA_ALPHA` | 0.70f | smoothing (0=none, 1=frozen) |
| `K_NEIGHBORS` | 3 | number of nearest patterns to blend |
| `NUM_CAL_PATTERNS` | 9 | patterns per sensor (0°–80° at 10° steps) |

### Current accuracy

Average deviation of approximately **±14°** across the calibrated range. Accuracy is best in the 20–50° zone and degrades toward the extremes. The most significant remaining opportunity is refining the threshold derivation at high angles and improving calibration consistency at 0° neutral.

---

## BLE Design

**Service UUID:** `f3b2a1c4-e5d6-47a8-92b1-0f9e8d7c6b5a`

| Characteristic | UUID | Format |
|---------------|------|--------|
| ANGLE | 0x0001 | smoothed×10 int16 LE \| raw×10 int16 LE |
| STATUS | 0x0002 | top_px \| bot_px \| flags \| dominant |
| CMD | write | 0x01 = trigger calibration, 0x02 = advance step |
| CAL | notify | calibration progress updates to web UI |

Notify rate: 10 Hz. The CMD characteristic allows the iOS app or web monitor to trigger and step through calibration over BLE — no USB connection required.

---

## Calibration System

Calibration runs on boot (or can be triggered via BLE CMD 0x01). The device guides the user through 18 hold positions via Serial, the physical button, or the web UI.

**On completion:**
- Calibration data is saved to LittleFS internal flash
- Survives power cycles — the device loads saved calibration automatically on next boot
- A `saved_cal.h` paste-in fallback is also generated via Serial for manual recovery

**To recalibrate:**
- Send `0x01` via BLE CMD characteristic, or
- Press and hold the physical button at boot, or
- Trigger from the web monitor UI

---

## Web Monitor

Run `web_monitor.py` to start a local server, then open `monitor.html` in a browser. The web UI provides:

- Live angle readout with visual gauge
- Real-time BLE status and pixel counts
- Full calibration wizard — step through all 18 positions from the browser
- No USB connection required once the Feather is powered

---

## Development Environment

This project uses **VS Code with PlatformIO** (not Arduino IDE).

```ini
[env:adafruit_feather_nrf52832]
platform  = nordicnrf52
board     = adafruit_feather_nrf52832
framework = arduino
monitor_speed = 115200
lib_deps  = sparkfun/SparkFun VL53L5CX Arduino Library
```

| Action | How |
|--------|-----|
| Build | Checkmark button in bottom toolbar, or `pio run` |
| Flash | Right arrow button in bottom toolbar, or `pio run --target upload` |
| Serial Monitor | Plug icon in bottom toolbar, 115200 baud |
| Raw pixel dump | Send any character in Serial Monitor while running |

---

## Where Things Stand and Where to Go Next

This project started in Arduino IDE with a single `.ino` file, a hardcoded calibration database collected by hand, and a basic KNN with no weighting. Over the course of the year it evolved into a modular PlatformIO codebase with live calibration, BLE-triggered recalibration, flash persistence, sensor watchdog recovery, variance-weighted KNN, a web monitor, battery monitoring, and an RGB LED state machine.

That is a lot of ground covered. The algorithm went through 11 major calibration versions and 9 major firmware versions before reaching the current state.

**The clearest paths forward for the next team:**

The ±14° average deviation is the biggest open problem. The most promising avenues are improving how the threshold is derived at the 0° neutral position (where the hand/background boundary is most sensitive), experimenting with increasing `CAL_FRAMES_PER_STEP` beyond 30 for cleaner calibration averages, and potentially adding a second calibration pass that refines the neutral anchor after the full range is captured.

The iOS app (Parisa's side) has BLE decoding working. Tighter integration between the app's angle display and the firmware's confidence score could give the end user better feedback about when readings are reliable.

Finally, if the hardware team produces a v2 PCB, verifying the TWIM0/TWIM1 pin assignments in `config.h` is the first thing to check. The current pin mapping reflects PCB-0814.

---

## Contact

**Lucas Collins**
Firmware Lead — Wallaby Clarity, USD Class of 2026

- GitHub: [github.com/lucascollins-11](https://github.com/lucascollins-11)
- LinkedIn: [linkedin.com/in/lucas-collins-1133abc](https://www.linkedin.com/in/lucas-collins-1133abc/)

If you are the next team and you have questions — about the algorithm, the calibration system, the BLE architecture, the hardware quirks, or anything else — you're welcome to reach out and I'm happy to help. This project deserves to keep moving forward.

Good luck. This project can be hell, but I promise you, you've got this.
