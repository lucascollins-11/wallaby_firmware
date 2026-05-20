#pragma once
// ── BATTERY MONITORING ────────────────────────────────────────────────────────
// Reads battery voltage through the PCB-0814 voltage divider (V_BATT ÷ 2)
// on PIN_BATT_ADC (P0.04/AIN2).  A MOSFET switch on PIN_BATT_ENA (P0.06)
// disconnects the divider between readings to minimize quiescent current.
//
// Conversion assumes:
//   - Divider ratio: V_ADC = V_BATT / 2  (R_top = R_bot, verify on hardware)
//   - ADC reference: VDD ≈ 3300 mV, 10-bit (1024 counts full scale)
//   - V_BATT = 2 × (raw / 1023.0) × 3300 mV
//
// CHARGINGn (PIN_CHARGINGn, P0.15) is active-LOW: LOW = charging in progress.

#include <Arduino.h>
#include "config.h"

static void batteryInit() {
  pinMode(PIN_BATT_ENA,   OUTPUT);
  digitalWrite(PIN_BATT_ENA, LOW);   // divider off by default
  pinMode(PIN_CHARGINGn,  INPUT_PULLUP);
}

// Returns battery terminal voltage in millivolts.
// Enables the divider, waits for the RC filter to settle, reads, then disables.
static uint16_t readBatteryMV() {
  digitalWrite(PIN_BATT_ENA, HIGH);
  delay(10);  // allow MOSFET + RC filter to settle (3600 mV full-scale internal ref)
  uint16_t raw = (uint16_t)analogRead(PIN_BATT_ADC);  // 0–1023
  digitalWrite(PIN_BATT_ENA, LOW);
  // nRF52 SAADC: internal 0.6 V ref + 1/6 gain → full-scale = 3600 mV at pin
  // V_ADC_mV = raw × 3600 / 1023;  V_BATT = V_ADC × 2
  return (uint16_t)(((uint32_t)raw * 3600 * 2) / 1023);
}

// Returns 0–100 % charge estimate (linear, not true SoC curve).
static uint8_t batteryPercent(uint16_t mv) {
  if (mv >= BATT_FULL_MV) return 100;
  if (mv <= BATT_LOW_MV)  return 0;
  return (uint8_t)((uint32_t)(mv - BATT_LOW_MV) * 100 /
                   (BATT_FULL_MV - BATT_LOW_MV));
}

// Returns true when the charger IC is actively charging.
static bool isCharging() {
  return digitalRead(PIN_CHARGINGn) == LOW;
}
