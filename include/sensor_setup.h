#pragma once
// ── SENSOR OBJECTS, SCAN BUFFERS, AND HARDWARE INIT ──────────────────────────
// Defines the I2C buses, VL53L5CX sensor objects, and the raw pixel scan
// buffers that loop() fills each frame.  Also provides setupSensors().
// Include once from the main .cpp before ble_handler.h and knn.h.

#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "config.h"

// ── I2C BUS OBJECTS ───────────────────────────────────────────────────────────
// SENSOR_MODE 2: sensors on separate buses — no address conflict.
//   Top sensor:    Wire    (TWIM0 | SDA=25, SCL=26) at 0x29
//   Bottom sensor: BotWire (TWIM1 | SDA=27, SCL=30) at 0x29
// SENSOR_MODE 0: top only on TWIM0 (default Wire, SDA=25, SCL=26).
// SENSOR_MODE 1: bottom only on TWIM1.
#if SENSOR_MODE == 1 || SENSOR_MODE == 2
static TwoWire BotWire(NRF_TWIM1, NRF_TWIS1,
                       SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn,
                       SDA_BOT, SCL_BOT);
#endif

// ── SENSOR OBJECTS ────────────────────────────────────────────────────────────
#if SENSOR_MODE == 0 || SENSOR_MODE == 2
static SparkFun_VL53L5CX sensorTop;
#endif
#if SENSOR_MODE == 1 || SENSOR_MODE == 2
static SparkFun_VL53L5CX sensorBot;
#endif

// ── LIVE PIXEL SCAN BUFFERS ───────────────────────────────────────────────────
#if SENSOR_MODE == 0 || SENSOR_MODE == 2
static int topScan[VECTOR_SIZE];
#endif
#if SENSOR_MODE == 1 || SENSOR_MODE == 2
static int botScan[VECTOR_SIZE];
#endif

// ── I2C BUS RECOVERY ─────────────────────────────────────────────────────────
// Unsticks a slave that held SDA or SCL low after a mid-transaction reset.
// Bit-bangs 9 SCL pulses (enough to clock out any partial byte) then generates
// a STOP condition so the bus returns to idle before TWIM hardware is started.
static void recoverI2CBus(uint8_t sdaPin, uint8_t sclPin) {
  pinMode(sclPin, OUTPUT);
  pinMode(sdaPin, INPUT_PULLUP);  // let slave release SDA; pull it high
  for (int i = 0; i < 9; i++) {
    digitalWrite(sclPin, HIGH); delayMicroseconds(10);
    digitalWrite(sclPin, LOW);  delayMicroseconds(10);
  }
  // STOP: SDA LOW → SCL HIGH → SDA HIGH
  pinMode(sdaPin, OUTPUT);
  digitalWrite(sdaPin, LOW);  delayMicroseconds(10);
  digitalWrite(sclPin, HIGH); delayMicroseconds(10);
  digitalWrite(sdaPin, HIGH); delayMicroseconds(10);
  // Return pins to INPUT so TWIM hardware can take them over
  pinMode(sdaPin, INPUT);
  pinMode(sclPin, INPUT);
}

// ── SENSOR INITIALIZATION ─────────────────────────────────────────────────────
static void setupSensors() {
  // PIN_I2C_RST does not gate either sensor's XSHUT on this PCB — drive LOW
  // to match the reference test firmware behavior.
  pinMode(PIN_I2C_RST, OUTPUT);
  digitalWrite(PIN_I2C_RST, LOW);

#if SENSOR_MODE == 2
  // Top sensor on Wire (TWIM0 | SDA=25, SCL=26), bottom on BotWire (TWIM1 | SDA=27, SCL=30).
  // Separate buses — both stay at default 0x29, no address reassignment needed.

  recoverI2CBus(SDA_TOP, SCL_TOP);
  Serial.print("Starting Wire   (TWIM0 | SDA=25, SCL=26)... ");
  Wire.begin();
  Wire.setClock(400000);
  Serial.println("OK");

  recoverI2CBus(SDA_BOT, SCL_BOT);
  Serial.print("Starting BotWire (TWIM1 | SDA=27, SCL=30)... ");
  BotWire.begin();
  BotWire.setClock(400000);
  Serial.println("OK");

  Serial.println("Booting BOTTOM sensor (~85KB upload, wait 5-10s)...");
  if (!sensorBot.begin(0x29, BotWire)) {
    // Address may be stuck from a prior run that changed it
    Serial.println("Not at 0x29, trying 0x2A...");
    if (sensorBot.begin(0x2A, BotWire)) {
      Serial.println("Found at 0x2A — resetting to 0x29...");
      sensorBot.setAddress(0x29);
      delay(10);
      sensorBot.begin(0x29, BotWire);
    } else if (sensorBot.begin(0x54, BotWire)) {
      Serial.println("Found at 0x54 — resetting to 0x29...");
      sensorBot.setAddress(0x29);
      delay(10);
      sensorBot.begin(0x29, BotWire);
    } else {
      Serial.println("FATAL: Bottom sensor not found. Check wiring.");
      while (1) delay(100);
    }
  }
  sensorBot.setResolution(8 * 8);
  sensorBot.setRangingFrequency(BOT_RANGING_HZ);
  sensorBot.setIntegrationTime(BOT_INTEGRATION_MS);
  sensorBot.startRanging();
  Serial.println("Bottom sensor ready.\n");

  Serial.println("Booting TOP sensor (~85KB upload, wait 5-10s)...");
  {
    bool ok = false;
    for (int attempt = 1; attempt <= 3 && !ok; attempt++) {
      if (attempt > 1) {
        Serial.print("  Retry "); Serial.print(attempt); Serial.println("/3 (waiting 3s)...");
        delay(3000);
      }
      ok = sensorTop.begin(0x29, Wire);
    }
    if (!ok) {
      Serial.println("FATAL: Top sensor not found after 3 attempts. Check wiring.");
      while (1) delay(100);
    }
  }
  sensorTop.setResolution(8 * 8);
  sensorTop.setRangingFrequency(TOP_RANGING_HZ);
  sensorTop.setIntegrationTime(TOP_INTEGRATION_MS);
  sensorTop.startRanging();
  Serial.println("Top sensor ready.\n");

#elif SENSOR_MODE == 0
  recoverI2CBus(SDA_TOP, SCL_TOP);
  Serial.print("Starting top I2C bus  (TWIM0 | SDA=25, SCL=26)... ");
  Wire.begin();
  Wire.setClock(400000);
  Serial.println("OK");

  Serial.println("Booting TOP sensor (~85KB upload, wait 5-10s)...");
  {
    bool ok = false;
    for (int attempt = 1; attempt <= 3 && !ok; attempt++) {
      if (attempt > 1) {
        Serial.print("  Retry "); Serial.print(attempt); Serial.println("/3 (waiting 3s)...");
        delay(3000);
      }
      ok = sensorTop.begin(0x29, Wire);
    }
    if (!ok) {
      Serial.println("FATAL: Top sensor not found after 3 attempts. Check wiring.");
      while (1) delay(100);
    }
  }
  sensorTop.setResolution(8 * 8);
  sensorTop.setRangingFrequency(TOP_RANGING_HZ);
  sensorTop.setIntegrationTime(TOP_INTEGRATION_MS);
  sensorTop.startRanging();
  Serial.println("Top sensor ready.\n");

#else  // SENSOR_MODE == 1
  digitalWrite(PIN_I2C_RST, HIGH);
  delay(10);

  recoverI2CBus(SDA_BOT, SCL_BOT);
  Serial.print("Starting bot I2C bus  (TWIM1 | SDA=27, SCL=30)... ");
  BotWire.begin();
  BotWire.setClock(400000);
  Serial.println("OK");

  Serial.println("Booting BOTTOM sensor (~85KB upload, wait 5-10s)...");
  if (!sensorBot.begin(0x29, BotWire)) {
    Serial.println("FATAL: Bottom sensor not found. Check wiring.");
    while (1) delay(100);
  }
  sensorBot.setResolution(8 * 8);
  sensorBot.setRangingFrequency(BOT_RANGING_HZ);
  sensorBot.setIntegrationTime(BOT_INTEGRATION_MS);
  sensorBot.startRanging();
  Serial.println("Bottom sensor ready.\n");
#endif

  Serial.println("Sensors streaming. Entering loop.\n");
}

// ── SENSOR RECOVERY HELPERS ───────────────────────────────────────────────────
// Called from the main loop watchdog if a sensor goes silent.
// Returns true if the sensor came back online.
#if SENSOR_MODE == 0 || SENSOR_MODE == 2
static bool reinitTopSensor() {
  if (!sensorTop.begin(0x29, Wire)) return false;
  sensorTop.setResolution(8 * 8);
  sensorTop.setRangingFrequency(TOP_RANGING_HZ);
  sensorTop.setIntegrationTime(TOP_INTEGRATION_MS);
  sensorTop.startRanging();
  return true;
}
#endif

#if SENSOR_MODE == 1 || SENSOR_MODE == 2
static bool reinitBotSensor() {
  if (!sensorBot.begin(0x29, BotWire)) return false;
  sensorBot.setResolution(8 * 8);
  sensorBot.setRangingFrequency(BOT_RANGING_HZ);
  sensorBot.setIntegrationTime(BOT_INTEGRATION_MS);
  sensorBot.startRanging();
  return true;
}
#endif
