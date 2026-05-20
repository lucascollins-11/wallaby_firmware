# Wallaby Clarity Project — Firmware Context

## Project Overview
Wrist-worn post-surgical range-of-motion monitor. Device tracks wrist angle in real time and alerts patient when exceeding doctor-prescribed limits. This is a senior capstone project at the University of San Diego, sponsored by Tom Lupfer at Clarity Design.

**Firmware lead:** Lucas (primary developer of all firmware in this repo)

**Teammates:**
- Andrew Hahne — test planning
- Kai Marshall — mechanical/enclosure
- Koa Cruz — sensor data collection
- Duncan Geremia — PCB/power
- Parisa Hariri — iOS companion app + BLE decode

---

## Hardware

| Component | Details |
|-----------|---------|
| MCU | Adafruit Feather nRF52832 |
| Top sensor | VL53L5CX 8x8 ToF (dorsal side) — TWIM0, SDA=27, SCL=30 |
| Bottom sensor | VL53L5CX 8x8 ToF (palmar side) — TWIM1, SDA=25, SCL=26 |

**Sensor roles:**
- **Top sensor** → measures **extension** (hand moves toward it), reports **positive** angles, uses E patterns
- **Bottom sensor** → measures **flexion** (hand moves toward it), reports **negative** angles, uses F patterns

The device uses a **model hand** with sensors in fixed positions. Angles are set mechanically and do not move during calibration captures.

---

## Algorithm — Background-Filtered Variance-Weighted Manhattan KNN

### Core concept
Each sensor runs an independent KNN against its own pattern database. The final angle is a confidence-weighted blend of both sensor outputs.

### KNN details
- **K_NEIGHBORS = 3**, inverse-distance weighted blend
- **Distance metric:** Variance-weighted Manhattan distance
  - Each pixel's contribution is weighted by `1/(std+1)` where `std` is the per-pixel standard deviation computed during calibration
  - Stable pixels (low std) dominate the score; noisy boundary pixels contribute almost nothing
- **Threshold:** Per-pattern threshold derived from calibration data. Pixels above threshold are excluded (background). At high angles where hand fills full FOV, uses `maxPixelValue + 20mm` as threshold instead of gap detection.
- **Validity gate:** If `validPixels < MIN_VALID_PIXELS`, hold last reading (confidence = 0)
- **Max error gate:** If `bestMatch.avgError > MAX_KNN_ERROR`, hold last reading (confidence = 0)
- **EMA smoothing:** `smoothedAngle = (prev * EMA_ALPHA) + (raw * (1 - EMA_ALPHA))`
- **holdReading flag:** When both sensors are gated out simultaneously, EMA update is skipped entirely to prevent drift toward zero

### Confidence scoring
`confidence = validPixels² / (avgError + 1)`

Squaring pixel count makes dual-sensor blend strongly favor whichever sensor has more valid pixels — naturally handles high-angle single-sensor dominance.

### Dual-sensor blend (SENSOR_MODE 2)
```
finalAngle = (topAngle * topConf + botAngle * botConf) / (topConf + botConf)
```
If totalConf == 0 (both gated), hold last reading.

---

## BLE Design

**Service UUID:** `f3b2a1c4-e5d6-47a8-92b1-0f9e8d7c6b5a`

| Characteristic | UUID | Size | Format |
|---------------|------|------|--------|
| ANGLE | 0x0001 | 4 bytes | smoothed×100 int16 LE \| raw×100 int16 LE |
| STATUS | 0x0002 | 4 bytes | top_valid_px \| bot_valid_px \| flags \| dominant |

- **Notify rate:** 10Hz (NOTIFY_INTERVAL_MS = 100)
- **Dominant byte:** 0=balanced, 1=top, 2=bottom

---

## Calibration System (Live Calibration)

### Architecture
The device runs an interactive calibration sequence on every boot before starting live estimation. No pre-baked calibration data is used at runtime — the t3 hardcoded database exists as a legacy fallback only (`USE_LIVE_CAL 0`).

### Calibration sequence
Currently configured for **10 steps** (5 extension + 5 flexion):
- Extension: 20°, 30°, 40°, 50°, 60°
- Flexion: -20°, -30°, -40°, -50°, -60°

At each step:
1. Serial prompt asks user to hold the hand at the indicated angle
2. User sends any character to trigger capture
3. 30 frames captured and averaged (mean + per-pixel std dev)
4. Threshold derived from averaged data via gap detection
5. Mask built from threshold
6. Pattern assembled and stored

### Key calibration functions
- `captureStep()` — captures 30 frames from active sensor, drains inactive sensor to prevent I2C buffer overflow, computes mean AND std dev per pixel
- `deriveThreshold()` — finds largest gap between wrist cluster and background, uses `maxVal + 20mm` fallback for high angles where no gap exists
- `buildMask()` — marks pixels below threshold as valid wrist pixels
- `runCalibration()` — orchestrates the full 10-step sequence via Serial prompts

### Pattern struct
```cpp
struct Pattern {
  float          angle;
  const int*     data;    // averaged pixel distances
  const uint8_t* mask;    // 8-byte packed bitmask
  int            thresh;  // per-pattern threshold
  const float*   stdDev;  // per-pixel std deviation (nullptr = unweighted)
};
```

---

## File Structure

```
wallaby_firmware/
├── include/
│   └── calibration_v11.h    — calibration state machine, shared type definitions
├── src/
│   └── main_lucas_collins.cpp  — main firmware, KNN, BLE, loop
├── platformio.ini
└── CLAUDE.md
```

### calibration_v11.h
- Defines ALL shared structs: `KNNResult`, `Pattern`, `SortEntry`, `maskBit`
- **Must be included first** in the .cpp file before all other includes
- Contains: `runCalibration()`, `captureStep()`, `deriveThreshold()`, `buildMask()`, calibration storage arrays

### main_lucas_collins.cpp
- Main entry point (`setup()`, `loop()`)
- BLE setup and notify
- Sensor initialization (dual TWIM)
- `calculateAngle()` — variance-weighted KNN implementation
- `checkSerialDump()` — triggered by any Serial character, prints raw 8x8 pixel grids for both sensors
- `sendBLE()` — encodes and notifies angle + status characteristics
- Feature flags at top: `SENSOR_MODE`, `USE_LIVE_CAL`, `MIN_VALID_PIXELS`, `MAX_KNN_ERROR`, `EMA_ALPHA`

---

## Key Constants (main_lucas_collins.cpp)

| Constant | Value | Purpose |
|----------|-------|---------|
| SENSOR_MODE | 2 | 0=top only, 1=bot only, 2=dual |
| USE_LIVE_CAL | 1 | 1=live cal, 0=legacy t3 data |
| WRIST_THRESH_MM | 100 | fallback threshold (overridden by calWristThresh) |
| MIN_VALID_PIXELS | 4 | below this → hold last reading |
| MAX_KNN_ERROR | 25.0f | above this → hold last reading |
| EMA_ALPHA | 0.80f | smoothing factor |
| K_NEIGHBORS | 3 | KNN neighbors |
| VECTOR_SIZE | 64 | 8x8 sensor pixels |
| NOTIFY_INTERVAL_MS | 100 | 10Hz BLE notify rate |

---

## Known Issues and Current State

### Accuracy
- Algorithm is most accurate between ~25-55° in both directions
- Readings tend to bias toward lower end of calibrated range — root cause is that without patterns below 20°, KNN has no anchor to pull estimates upward from the 20° floor, causing systematic downward bias
- The output clamp (`CAL_ANGLE_MIN=20`, `CAL_ANGLE_MAX=60`) was added to constrain output to calibrated range but may be worsening low-end bias by snapping borderline readings to 20°
- **Recommended next investigation:** Add 0° and 10° anchor patterns back into the calibration database to give KNN a reference below the target range, while keeping the output clamp

### Hardware
- Bottom sensor (TWIM1) previously caused freeze in SENSOR_MODE 2 due to improper fresh-flag clearing in loop — fixed in current version with `botEverReady` latch
- I2C frame rate during calibration is slow (~2-3s per frame instead of ~67ms) — addressed by removing `delay(5)` from captureStep loop and increasing timeout to 120s
- Both sensors must always be drained in captureStep even when only one is storing data — otherwise the inactive sensor's buffer fills and returns corrupt frames

### Calibration
- Variance weighting (`1/(std+1)`) helps at high angles but may hurt at low angles (20-30°) where boundary pixels are most informative
- `deriveThreshold()` returns 300mm if no gap found — fixed by using `maxVal + 20mm` fallback instead
- Per-pattern thresholds work correctly for high angles; all patterns use threshold derived from their own captured data

---

## Version History (summarized)

| Version | Key changes |
|---------|-------------|
| v1-v3 | Initial BLE setup, t3 hardcoded calibration, basic KNN |
| v4-v5 | Live calibration system, dual-sensor buffer drain fix, I2C delay fix |
| v6-v7 | Per-pattern thresholds, holdReading flag, drop-to-zero fix |
| v8 | Variance weighting added, virtual intermediate patterns added (later removed) |
| v9 | Virtual patterns removed (caused bias), 7 non-uniform positions |
| v10 | Switched to uniform spacing (more accurate than non-uniform) |
| v11 | Narrowed to 20-60° range, 5 positions at 10° increments, output clamp |

**Why virtual patterns were removed (v8→v9):** Linear pixel interpolation between calibration patterns introduced systematic bias because sensor distance is a nonlinear function of wrist angle. Real captured data at each position is always more accurate than synthetic interpolated data.

**Why non-uniform spacing was removed (v9→v10):** Non-uniform spacing (dense in 20-50° zone) caused asymmetric KNN blending regions that pulled estimates toward the denser cluster rather than improving accuracy there. Uniform spacing gives symmetric IDW blend behavior.

---

## Development Environment

- **IDE:** VS Code with PlatformIO extension
- **Board:** adafruit_feather_nrf52832 (nordicnrf52 platform)
- **Framework:** Arduino
- **Library:** sparkfun/SparkFun VL53L5CX Arduino Library
- **Serial monitor:** 115200 baud
- **Flash:** PlatformIO upload button (right arrow in bottom toolbar)
- **Raw dump trigger:** Send any character in Serial Monitor to print live 8x8 pixel grids

## iOS App
Parisa Hariri is developing the companion iOS app. It decodes the BLE ANGLE and STATUS characteristics. The app handles the clinical range display — firmware does not need to enforce clinical limits, only report accurate angles.

---

## Debugging Tips

### Raw pixel dump
Send any character in Serial Monitor to trigger a raw dump. This prints the live 8x8 distance grid for both sensors. Compare against calibration data to diagnose threshold and geometry issues.

### What to look for in a dump
- **Background pixels** should be >300mm (1800-2000mm typical)
- **Wrist pixels** at neutral should be ~20-60mm depending on sensor
- **Pixel count under threshold** should match `ValidPx` in status line
- If wrist pixels are much closer than calibration data → sensor geometry has changed
- If ValidPx is very low (<8) → threshold too tight or sensor occluded

### Serial output format
```
Smoothed: XX.X° Raw: XX.X° TopPx: XX BotPx: XX Dom: [TOP/BOT/BAL] BLE: [advertising/connected]
```
