#pragma once
// ═════════════════════════════════════════════════════════════════════════════
//  config.h — All tunable settings for the Wallaby Clarity firmware.
//  This is the only file you should need to edit for day-to-day tuning.
// ═════════════════════════════════════════════════════════════════════════════

// ── FEATURE FLAGS ─────────────────────────────────────────────────────────────
// SENSOR_MODE: 0 = TOP only (extension, positive angles)
//              1 = BOTTOM only (flexion, negative angles)
//              2 = DUAL (both sensors, confidence-weighted blend)
#define SENSOR_MODE         2
#define NOTIFY_INTERVAL_MS  100   // BLE notify rate — 100ms = 10 Hz

// USE_LIVE_CAL: 1 = run calibration on boot, use live captured patterns
//               0 = use hardcoded t3 database (legacy fallback)
#define USE_LIVE_CAL        1

// USE_SAVED_CAL: 1 = offer 5s prompt at boot to load previously saved data
//                0 = always run live calibration
#define USE_SAVED_CAL       1

// ── SENSOR SETTINGS ───────────────────────────────────────────────────────────
// Ranging frequency (Hz). Valid range for 8×8 resolution: 1–15 Hz.
#define TOP_RANGING_HZ      15
#define BOT_RANGING_HZ      15

// Integration time (ms). Must be < ranging period (66ms at 15 Hz).
#define TOP_INTEGRATION_MS  12
#define BOT_INTEGRATION_MS  12

// ── FILTER / ALGORITHM SETTINGS ───────────────────────────────────────────────
#define WRIST_THRESH_MM     100   // fallback threshold (USE_LIVE_CAL=0 only)
#define MIN_VALID_PIXELS      4   // below this → hold last reading
#define MAX_KNN_ERROR       10.0f // above this → hold last reading
#define EMA_ALPHA           0.70f // smoothing: 0=no smoothing, 1=never update

// ── KNN SETTINGS ──────────────────────────────────────────────────────────────
#define VECTOR_SIZE          64   // 8×8 sensor pixels
#define K_NEIGHBORS           3   // number of nearest neighbors to blend

// ── I2C PIN DEFINITIONS (PCB-0814) ────────────────────────────────────────────
// Wire  (TWIM0): default Feather SDA/SCL = P0.25/P0.26 → J4 connector
// Wire1 (TWIM1): custom pins           = P0.27/P0.30 → J3 connector
#define SDA_TOP 25   // P0.25 = SDA1 → J4
#define SCL_TOP 26   // P0.26 = SCL1 → J4
#define SDA_BOT 27   // P0.27 = SDA2 → J3
#define SCL_BOT 30   // P0.30 = SCL2 → J3

// ── HARDWARE PIN DEFINITIONS ──────────────────────────────────────────────────
#define PIN_I2C_RST     18   // P0.18 — ToF sensor reset (active LOW → J4 only)
#define PIN_LED_RED     19   // P0.19 — RGB LED red   (active LOW) ****
#define PIN_LED_GRN     13   // P0.13 — RGB LED green (active LOW)
#define PIN_LED_BLU     20   // P0.20 — RGB LED blue  (active LOW)
#define PIN_BATT_ADC     4   // P0.04/AIN2 — V_BATT÷2 voltage divider output
#define PIN_BATT_ENA     6   // P0.06 — HIGH enables battery voltage divider MOSFET
#define PIN_SW1          1   // P0.01 — pushbutton (active LOW, MCU pull-up)
#define PIN_CHARGINGn   15   // P0.15 — battery charging indicator (active LOW, MCU pull-up)
#define NRF_TX_PIN      12   // P0.12 — UART TX to debug header
#define NRF_RX_PIN      11   // P0.11 — UART RX from debug header

// ── BATTERY THRESHOLDS ────────────────────────────────────────────────────────
#define BATT_LOW_MV    3400  // report low-battery below this (mV)
#define BATT_FULL_MV   4200  // LiPo fully charged (mV)
