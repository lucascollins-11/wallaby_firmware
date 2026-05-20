/*
 * ═══════════════════════════════════════════════════════════════════════════
 *  WRIST ANGLE ESTIMATOR — DUAL SENSOR
 *  Hardware: PCB-0814 Wallaby (Adafruit Feather nRF52832)
 *            VL53L5CX TOP sensor    (TWIM0 | SDA=25, SCL=26) — extension (+)
 *            VL53L5CX BOTTOM sensor (TWIM1 | SDA=27, SCL=30) — flexion   (-)
 *
 *  File layout:
 *    config.h          — all tunable settings (#defines) and pin assignments
 *    calibration_v11.h — types + live calibration routine
 *    led_handler.h     — RGB LED state machine (advertising/connected/alert)
 *    battery.h         — battery ADC read, percent, charging status
 *    t3_database.h     — legacy hardcoded pattern database (USE_LIVE_CAL=0)
 *    sensor_setup.h    — I2C buses, sensor objects, scan buffers, setupSensors()
 *    ble_handler.h     — BLE objects, setupBLE(), sendBLE()
 *    knn.h             — calculateAngle() KNN implementation
 *    saved_cal.h       — saved cal arrays (paste here) + loadSavedCalibration()
 *    serial_dump.h     — checkSerialDump() raw pixel printer
 *
 *  BLE:  Service f3b2a1c4-e5d6-47a8-92b1-0f9e8d7c6b5a
 *    ANGLE  (0x0001) — smoothed×10 int16 LE | raw×10 int16 LE
 *    STATUS (0x0002) — top_px | bot_px | flags | dominant
 * ═══════════════════════════════════════════════════════════════════════════
 */

// calibration_v11.h MUST be first — defines KNNResult, Pattern, SortEntry, maskBit
#include "calibration_v11.h"
#include "config.h"
#include "led_handler.h"
#include "battery.h"
#include "sensor_setup.h"
#include "t3_database.h"
#include "ble_handler.h"
#include "knn.h"
#include "saved_cal.h"
#include "serial_dump.h"


// ── ALGORITHM STATE ───────────────────────────────────────────────────────────
float smoothedAngle = 0.0f;
bool  firstReading  = true;
int   settleFrames  = 0;

// ── CACHED BLE PAYLOAD (module-scope so sendAngleKeepalive can access them) ───
float   cachedSmoothed = 0.0f;
float   cachedRaw      = 0.0f;
int     cachedTopPx    = 0;
int     cachedBotPx    = 0;
uint8_t cachedDominant = 0;

// ── BLE CALIBRATION FLAGS ────────────────────────────────────────────────────
volatile bool bleCalRequested  = false;  // set by CMD write 0x01 → triggers runCalibration
volatile bool bleCaptureReady  = false;  // set by CMD write 0x02 → advances waitForUser
volatile bool bleJustConnected = false;  // set by connect_callback → waitForUser resends status

// ── SENSOR WATCHDOG TIMESTAMPS (global so cal trigger can reset them) ─────────
uint32_t lastTopMs = 0;
uint32_t lastBotMs = 0;


// ═════════════════════════════════════════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════════════════════════════════════════
void setup() {
  Serial.setPins(NRF_RX_PIN, NRF_TX_PIN);
  Serial.begin(115200);
  delay(2000);

  Serial.println("\n=======================================================");
  Serial.println("  WRIST ANGLE ESTIMATOR — DUAL SENSOR");
  Serial.println("  TOP=extension(+)  BOTTOM=flexion(-)");
  Serial.println("=======================================================\n");

  // Diagnose reset cause — 0x02=watchdog, 0x08=lockup, 0x01=pin, 0x04=software
  uint32_t resetReason = readResetReason();
  Serial.print("  Last reset: 0x"); Serial.print(resetReason, HEX);
  if (resetReason & 0x02) Serial.print(" [WATCHDOG]");
  if (resetReason & 0x08) Serial.print(" [LOCKUP]");
  if (resetReason & 0x01) Serial.print(" [RESETPIN]");
  if (resetReason & 0x04) Serial.print(" [SOFTRESET]");
  Serial.println();
  Serial.print("  WDT running: "); Serial.println(NRF_WDT->RUNSTATUS ? "YES" : "no");

  pinMode(PIN_SW1, INPUT_PULLUP);
  ledInit();
  batteryInit();
  setLedState(LED_ADVERTISING);

  setupBLE();
  setupSensors();

#if USE_LIVE_CAL
  SparkFun_VL53L5CX* topPtr = nullptr;
  SparkFun_VL53L5CX* botPtr = nullptr;
  #if SENSOR_MODE == 0 || SENSOR_MODE == 2
  topPtr = &sensorTop;
  #endif
  #if SENSOR_MODE == 1 || SENSOR_MODE == 2
  botPtr = &sensorBot;
  #endif

  // Flash takes priority; saved_cal.h arrays are the fallback.
  if (!loadCalibrationFromFlash()) {
    #if USE_SAVED_CAL
    if (!loadSavedCalibration()) {
      Serial.println("  No calibration found — use the web interface to calibrate.");
    }
    #else
    Serial.println("  No calibration found — use the web interface to calibrate.");
    #endif
  }

#else
  Serial.println("Using hardcoded t3 calibration data.");
#endif

  Serial.println("System ready.");
  Serial.println("  ANGLE  (0x0001): smoothed x10 | raw x10        [4 bytes signed]");
  Serial.println("  STATUS (0x0002): top_px | bot_px | flags | dom  [4 bytes]");
  Serial.println("-------------------------------------------------------");
}


// ═════════════════════════════════════════════════════════════════════════════
//  MAIN LOOP
// ═════════════════════════════════════════════════════════════════════════════
void loop() {
  static uint32_t lastNotify  = 0;
  static uint32_t lastBattRead = 0;
  static uint16_t battMV      = 3700;
  static uint8_t  battPct     = 50;

  // ── BLE-triggered recalibration ──────────────────────────────────────────
  if (bleCalRequested) {
    bleCalRequested  = false;
    calibrationDone  = false;
    firstReading     = true;
    settleFrames     = 0;
    SparkFun_VL53L5CX* topPtr = nullptr;
    SparkFun_VL53L5CX* botPtr = nullptr;
    #if SENSOR_MODE == 0 || SENSOR_MODE == 2
    topPtr = &sensorTop;
    #endif
    #if SENSOR_MODE == 1 || SENSOR_MODE == 2
    botPtr = &sensorBot;
    #endif
    runCalibration(topPtr, botPtr);
    lastTopMs = millis();  // prevent watchdog false-alarm after long cal
    lastBotMs = millis();
  }

  updateLED();
  checkSerialDump();

  // When the web monitor connects to an already-calibrated device, send the
  // "done" state so the UI skips the calibration wizard immediately.
  if (bleJustConnected) {
    bleJustConnected = false;
    if (calibrationDone && Bluefruit.connected()) {
      uint8_t total = (uint8_t)(NUM_CAL_PATTERNS * 2);
      sendCalStatus(3, total, total, 0);
    }
  }

  // Read each sensor independently — never wait for both simultaneously.
  // The VL53L5CX has a small internal buffer (~10 frames); if one sensor's
  // frames go unread the buffer fills and isDataReady stops signalling.
  static bool topFresh = false;
  static bool botFresh = false;

#if SENSOR_MODE == 0 || SENSOR_MODE == 2
  {
    static uint32_t topRecoveryMs = 0;
    if (sensorTop.isDataReady()) {
      VL53L5CX_ResultsData d;
      sensorTop.getRangingData(&d);
      for (int i = 0; i < 64; i++) topScan[i] = d.distance_mm[i];
      topFresh  = true;
      lastTopMs = millis();
    } else if (lastTopMs > 0 &&
               millis() - lastTopMs     > 1000 &&
               millis() - topRecoveryMs > 30000) {
      topRecoveryMs = millis();
      Serial.println("Top sensor lost — reinitializing...");
      if (reinitTopSensor()) { lastTopMs = millis(); Serial.println("Top sensor recovered."); }
      else                   {                       Serial.println("Top sensor recovery failed."); }
    }
  }
#endif
#if SENSOR_MODE == 1 || SENSOR_MODE == 2
  {
    static uint32_t botRecoveryMs = 0;
    if (sensorBot.isDataReady()) {
      VL53L5CX_ResultsData d;
      sensorBot.getRangingData(&d);
      for (int i = 0; i < 64; i++) botScan[i] = d.distance_mm[i];
      botFresh  = true;
      lastBotMs = millis();
    } else if (lastBotMs > 0 &&
               millis() - lastBotMs     > 1000 &&
               millis() - botRecoveryMs > 30000) {
      botRecoveryMs = millis();
      Serial.println("Bot sensor lost — reinitializing...");
      if (reinitBotSensor()) { lastBotMs = millis(); Serial.println("Bot sensor recovered."); }
      else                   {                       Serial.println("Bot sensor recovery failed."); }
    }
  }
#endif

  // SENSOR_MODE 2: top drives the update rate; reuse last bot scan if it
  // hasn't fired yet this iteration.
#if SENSOR_MODE == 2
  static bool botEverReady = false;
  if (botFresh) botEverReady = true;
  bool dataReady = topFresh && botEverReady;
  if (dataReady) { topFresh = false; botFresh = false; }
#elif SENSOR_MODE == 0
  bool dataReady = topFresh;
  topFresh = false;
#else
  bool dataReady = botFresh;
  botFresh = false;
#endif

  if (dataReady) {
    // Select database — live cal if available, else hardcoded t3
#if USE_LIVE_CAL
    Pattern* topDB   = calibrationDone ? calTopDB         : topDatabase;
    Pattern* botDB   = calibrationDone ? calBotDB         : botDatabase;
    int      topPats = calibrationDone ? NUM_CAL_PATTERNS : NUM_TOP_PATTERNS;
    int      botPats = calibrationDone ? NUM_CAL_PATTERNS : NUM_BOT_PATTERNS;
    int      thresh  = calibrationDone ? calWristThresh   : WRIST_THRESH_MM;
#else
    Pattern* topDB   = topDatabase;
    Pattern* botDB   = botDatabase;
    int      topPats = NUM_TOP_PATTERNS;
    int      botPats = NUM_BOT_PATTERNS;
    int      thresh  = WRIST_THRESH_MM;
#endif

    // --- Run KNN ---
#if SENSOR_MODE == 0
    KNNResult topResult = calculateAngle(topScan, topDB, topPats, thresh, cachedRaw);
    KNNResult botResult = { 0.0f, 0, 0, 0.0f };
    cachedRaw = topResult.rawAngle;  cachedDominant = 1;
    cachedTopPx = topResult.validPixels;  cachedBotPx = 0;
#elif SENSOR_MODE == 1
    KNNResult topResult = { 0.0f, 0, 0, 0.0f };
    KNNResult botResult = calculateAngle(botScan, botDB, botPats, thresh, cachedRaw);
    cachedRaw = botResult.rawAngle;  cachedDominant = 2;
    cachedTopPx = 0;  cachedBotPx = botResult.validPixels;
#else
    KNNResult topResult = calculateAngle(topScan, topDB, topPats, thresh, cachedRaw);
    KNNResult botResult = calculateAngle(botScan, botDB, botPats, thresh, cachedRaw);
    float topConf = topResult.confidence, botConf = botResult.confidence;
    float totalConf = topConf + botConf;
    cachedRaw = (totalConf > 0.0f)
                  ? (topResult.rawAngle * topConf + botResult.rawAngle * botConf) / totalConf
                  : cachedRaw;
    cachedDominant = (topConf > totalConf * 0.65f) ? 1
                   : (botConf > totalConf * 0.65f) ? 2 : 0;
    cachedTopPx = topResult.validPixels;
    cachedBotPx = botResult.validPixels;
#endif

    // --- EMA smoothing ---
    if (firstReading) { smoothedAngle = cachedRaw; firstReading = false; }
    else smoothedAngle = (smoothedAngle * EMA_ALPHA) + (cachedRaw * (1.0f - EMA_ALPHA));

    // --- Clamp to calibrated range ---
#if USE_LIVE_CAL
    if (calibrationDone) {
      smoothedAngle = (smoothedAngle >= 0.0f)
                        ? constrain(smoothedAngle, CAL_ANGLE_MIN, CAL_ANGLE_MAX)
                        : constrain(smoothedAngle, -CAL_ANGLE_MAX, -CAL_ANGLE_MIN);
      cachedRaw     = (cachedRaw >= 0.0f)
                        ? constrain(cachedRaw, CAL_ANGLE_MIN, CAL_ANGLE_MAX)
                        : constrain(cachedRaw, -CAL_ANGLE_MAX, -CAL_ANGLE_MIN);
    }
#endif

    cachedSmoothed = smoothedAngle;
    if (settleFrames < 10) settleFrames++;
  }

  // --- Notify at fixed rate ---
  uint32_t now = millis();
  if (now - lastNotify >= NOTIFY_INTERVAL_MS) {
    lastNotify = now;

    // Read battery every 5 seconds to avoid excessive MOSFET switching
    if (now - lastBattRead >= 5000) {
      lastBattRead = now;
      battMV  = readBatteryMV();
      battPct = batteryPercent(battMV);
    }

    // LED: alert on high angle, otherwise reflect BLE connection state
    if (fabsf(cachedSmoothed) > 70.0f) {
      setLedState(LED_ALERT);
    } else if (Bluefruit.connected()) {
      setLedState(LED_CONNECTED);
    } else {
      setLedState(LED_ADVERTISING);
    }

    if (Bluefruit.connected()) {
      KNNResult tr = { 0.0f, cachedTopPx, 0, 0.0f };
      KNNResult br = { 0.0f, cachedBotPx, 0, 0.0f };
      sendBLE(cachedSmoothed, cachedRaw, tr, br, cachedDominant, settleFrames);
    }

    const char* dom = (cachedDominant==1) ? "TOP" : (cachedDominant==2) ? "BOT" : "BAL";
    Serial.print("  Smoothed: "); Serial.print(cachedSmoothed, 1);
    Serial.print(" deg  Raw: ");  Serial.print(cachedRaw, 1);
#if SENSOR_MODE == 2
    Serial.print(" deg  TopPx: "); Serial.print(cachedTopPx);
    Serial.print("  BotPx: ");     Serial.print(cachedBotPx);
    Serial.print("  Dom: ");       Serial.print(dom);
#elif SENSOR_MODE == 0
    Serial.print(" deg  ValidPx: "); Serial.print(cachedTopPx);
#else
    Serial.print(" deg  ValidPx: "); Serial.print(cachedBotPx);
#endif
    Serial.print("  Batt: "); Serial.print(battPct); Serial.print("%");
    if (isCharging()) Serial.print("(chg)");
    Serial.print("  BLE: ");
    Serial.println(Bluefruit.connected() ? "connected" : "advertising");
  }

  delay(5);
}


// ═════════════════════════════════════════════════════════════════════════════
//  ANGLE KEEPALIVE
//  Called from calibration routines to prevent the webmonitor from dropping
//  its BLE link while the main loop is blocked.
// ═════════════════════════════════════════════════════════════════════════════
void sendAngleKeepalive() {
  if (!Bluefruit.connected()) return;
  KNNResult tr = { 0.0f, cachedTopPx, 0, 0.0f };
  KNNResult br = { 0.0f, cachedBotPx, 0, 0.0f };
  sendBLE(cachedSmoothed, cachedRaw, tr, br, cachedDominant, settleFrames);
}


// ═════════════════════════════════════════════════════════════════════════════
//  BLE CALLBACKS
// ═════════════════════════════════════════════════════════════════════════════
void onCmdWrite(uint16_t conn_handle, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void) conn_handle; (void) chr;
  if (len < 1) return;
  if (data[0] == 0x01) bleCalRequested = true;  // start calibration
  if (data[0] == 0x02) bleCaptureReady = true;  // advance to next capture
}

void connect_callback(uint16_t conn_handle) {
  char name[32] = { 0 };
  Bluefruit.Connection(conn_handle)->getPeerName(name, sizeof(name));
  Serial.print("\nBLE connected: "); Serial.println(name);
  setLedState(LED_CONNECTED);
  bleJustConnected = true;
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  (void) conn_handle;
  Serial.print("\nBLE disconnected. Reason: 0x"); Serial.println(reason, HEX);
  setLedState(LED_ADVERTISING);
  firstReading = true;
  settleFrames = 0;
}
