// ═════════════════════════════════════════════════════════════════════════════
//  calibration_v11.h — Live pause-based calibration for Wallaby Clarity Project
//
//  IMPORTANT: This file must be #included FIRST in the .ino, before any other
//  includes. It defines KNNResult, Pattern, SortEntry, and maskBit.
//
//  CALIBRATION SEQUENCE (18 steps):
//    Steps  0-8 : extension positions  (top sensor)    0°,10°,...,80°
//    Steps 9-17 : flexion positions    (bottom sensor)  0°,-10°,...,-80°
// ═════════════════════════════════════════════════════════════════════════════

#pragma once
#include <Arduino.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <math.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include "config.h"

using namespace Adafruit_LittleFS_Namespace;

// ── BLE calibration flags (defined in main_lucas_collins.cpp) ─────────────
extern volatile bool bleCalRequested;
extern volatile bool bleCaptureReady;
extern volatile bool bleJustConnected;  // set by connect_callback; cleared by waitForUser
// Sends calibration status via BLE CAL characteristic (defined in ble_handler.h)
void sendCalStatus(uint8_t state, uint8_t step, uint8_t total, int8_t angle);
// Re-sends last known angle/status so the webmonitor doesn't drop the BLE link
// while runCalibration() blocks the main loop (defined in main_lucas_collins.cpp)
void sendAngleKeepalive();
// Saves/loads calibration data to/from internal flash (LittleFS).
// loadCalibrationFromFlash() is also called from setup() in the main .cpp.
bool loadCalibrationFromFlash();


// ═════════════════════════════════════════════════════════════════════════════
//  SHARED TYPE DEFINITIONS
// ═════════════════════════════════════════════════════════════════════════════

struct KNNResult {
  float rawAngle;
  int   validPixels;
  int   bestPatternAngle;
  float confidence;
};

struct SortEntry { int id; float avgError; int validPixels; };

struct Pattern {
  float          angle;
  const int*     data;
  const uint8_t* mask;
  int            thresh;
  const float*   stdDev;  // per-pixel std deviation — nullptr = unweighted
};

inline bool maskBit(const uint8_t* mask, int i) {
  return (mask[i >> 3] >> (i & 7)) & 1;
}


// ═════════════════════════════════════════════════════════════════════════════
//  CALIBRATION SETTINGS
// ═════════════════════════════════════════════════════════════════════════════

#define CAL_FRAMES_PER_STEP   30
#define NUM_CAL_PATTERNS       9    // 9 positions per sensor: 0/10/20/30/40/50/60/70/80°
#define CAL_VECTOR_SIZE       64
#define CAL_ANGLE_MIN          0.0f // output clamped to this floor (degrees)
#define CAL_ANGLE_MAX         80.0f // output clamped to this ceiling (degrees)

// Fixed 10° increments from 0° to 80°
static const float CAL_ANGLES_DEG[NUM_CAL_PATTERNS] = {
  0.0f, 10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f
};


// ═════════════════════════════════════════════════════════════════════════════
//  CALIBRATION STORAGE
// ═════════════════════════════════════════════════════════════════════════════

static int     calTopData[NUM_CAL_PATTERNS][CAL_VECTOR_SIZE];
static int     calBotData[NUM_CAL_PATTERNS][CAL_VECTOR_SIZE];
static float   calTopStd[NUM_CAL_PATTERNS][CAL_VECTOR_SIZE];
static float   calBotStd[NUM_CAL_PATTERNS][CAL_VECTOR_SIZE];
static uint8_t calTopMask[NUM_CAL_PATTERNS][8];
static uint8_t calBotMask[NUM_CAL_PATTERNS][8];
static float   calTopAngles[NUM_CAL_PATTERNS];
static float   calBotAngles[NUM_CAL_PATTERNS];
static int     calTopThresh[NUM_CAL_PATTERNS];
static int     calBotThresh[NUM_CAL_PATTERNS];

static Pattern calTopDB[NUM_CAL_PATTERNS];
static Pattern calBotDB[NUM_CAL_PATTERNS];

static int  calWristThresh  = 100;
bool        calibrationDone = false;


// ═════════════════════════════════════════════════════════════════════════════
//  INTERNAL HELPERS
// ═════════════════════════════════════════════════════════════════════════════

// Waits for Serial keypress, physical button, OR BLE capture command.
// Sends BLE waiting notification before blocking, capturing notification after.
static void waitForUser(uint8_t step, uint8_t total, int8_t angle) {
  sendCalStatus(1, step, total, angle);  // state=1: waiting for position
  uint32_t lastBlink          = millis();
  uint32_t lastAngleKeepalive = millis();
  uint32_t lastCalStatus      = millis();
  bool blinkPhase = false;
  while (true) {
    yield();  // let BLE task run so bleCaptureReady can be set by onCmdWrite

    // Resend current step status if iOS just reconnected mid-calibration
    if (bleJustConnected) {
      bleJustConnected = false;
      sendCalStatus(1, step, total, angle);
      lastCalStatus = millis();
    }

    if (millis() - lastAngleKeepalive >= 100) {
      lastAngleKeepalive = millis();
      if (NRF_WDT->RUNSTATUS) NRF_WDT->RR[0] = WDT_RR_RR_Reload;
      sendAngleKeepalive();
    }

    // Resend state=1 every 500ms — the initial send can be dropped if the
    // SoftDevice notify queue was briefly full from preceding keepalive bursts.
    if (millis() - lastCalStatus >= 500) {
      lastCalStatus = millis();
      sendCalStatus(1, step, total, angle);
    }

    if (Serial.available()) {
      while (Serial.available()) Serial.read();
      break;
    }
    if (digitalRead(PIN_SW1) == LOW) {
      delay(30);
      while (digitalRead(PIN_SW1) == LOW) delay(10);
      break;
    }
    if (bleCaptureReady) {
      bleCaptureReady = false;
      break;
    }
    uint32_t now = millis();
    if (now - lastBlink >= 150) {
      lastBlink  = now;
      blinkPhase = !blinkPhase;
      digitalWrite(PIN_LED_BLU, blinkPhase ? LOW : HIGH);
    }
  }
  digitalWrite(PIN_LED_BLU, HIGH);
  sendCalStatus(2, step, total, angle);  // state=2: capturing
}

static void buildMask(int data[CAL_VECTOR_SIZE], int thresh, uint8_t mask[8]) {
  for (int b = 0; b < 8; b++) mask[b] = 0;
  for (int i = 0; i < CAL_VECTOR_SIZE; i++)
    if (data[i] < thresh) mask[i >> 3] |= (1 << (i & 7));
}

static int maskPopCount(uint8_t mask[8]) {
  int count = 0;
  for (int b = 0; b < 8; b++) {
    uint8_t v = mask[b];
    while (v) { count += (v & 1); v >>= 1; }
  }
  return count;
}

static void printGrid(int data[CAL_VECTOR_SIZE], const char* label) {
  Serial.print("  "); Serial.println(label);
  for (int row = 0; row < 8; row++) {
    Serial.print("    ");
    for (int col = 0; col < 8; col++) {
      int v = data[row * 8 + col];
      if      (v <   10) Serial.print("   ");
      else if (v <  100) Serial.print("  ");
      else if (v < 1000) Serial.print(" ");
      Serial.print(v); Serial.print(" ");
    }
    Serial.println();
  }
}

static int deriveThreshold(int data[CAL_VECTOR_SIZE]) {
  int sorted[CAL_VECTOR_SIZE];
  memcpy(sorted, data, sizeof(int) * CAL_VECTOR_SIZE);
  for (int i = 1; i < CAL_VECTOR_SIZE; i++) {
    int key = sorted[i], j = i - 1;
    while (j >= 0 && sorted[j] > key) { sorted[j+1] = sorted[j]; j--; }
    sorted[j+1] = key;
  }
  int maxGap = 0, gapIdx = 1;
  for (int i = 1; i < CAL_VECTOR_SIZE; i++) {
    int gap = sorted[i] - sorted[i-1];
    if (gap > maxGap) { maxGap = gap; gapIdx = i; }
  }
  if (maxGap < 100) {
    int maxVal = sorted[CAL_VECTOR_SIZE - 1];
    int thresh = constrain(maxVal + 20, 40, 150);
    Serial.print("  High-angle mode: threshold="); Serial.print(thresh); Serial.println("mm");
    return thresh;
  }
  int thresh = sorted[gapIdx-1] + 30;
  return constrain(thresh, 40, 250);
}

// Captures CAL_FRAMES_PER_STEP frames, computes per-pixel mean AND std dev.
// Both sensors always drained to prevent I2C buffer overflow.
// bleStep/bleTotal/bleAngle are forwarded to periodic keep-alive calChar notifications
// so the web monitor doesn't time out while the main loop is blocked.
static bool captureStep(SparkFun_VL53L5CX* topSensor,  bool storeTop,
                        SparkFun_VL53L5CX* botSensor,  bool storeBot,
                        int   topMean[CAL_VECTOR_SIZE], float topStd[CAL_VECTOR_SIZE],
                        int   botMean[CAL_VECTOR_SIZE], float botStd[CAL_VECTOR_SIZE],
                        uint8_t bleStep, uint8_t bleTotal, int8_t bleAngle) {

  // Static to avoid stack overflow — captureStep is never called recursively.
  static long                  topSum[CAL_VECTOR_SIZE];
  static long                  botSum[CAL_VECTOR_SIZE];
  static float                 topSumSq[CAL_VECTOR_SIZE];
  static float                 botSumSq[CAL_VECTOR_SIZE];
  static VL53L5CX_ResultsData  d;
  memset(topSum,   0, sizeof(topSum));
  memset(botSum,   0, sizeof(botSum));
  memset(topSumSq, 0, sizeof(topSumSq));
  memset(botSumSq, 0, sizeof(botSumSq));
  int   topFrames = 0, botFrames = 0;

  int topTarget = storeTop ? CAL_FRAMES_PER_STEP : 0;
  int botTarget = storeBot ? CAL_FRAMES_PER_STEP : 0;

  uint32_t timeout     = millis() + 120000;
  uint32_t lastKeepalive = millis();

  while ((topFrames < topTarget || botFrames < botTarget) && millis() < timeout) {
    yield();

    if (millis() - lastKeepalive >= 100) {
      lastKeepalive = millis();
      if (NRF_WDT->RUNSTATUS) NRF_WDT->RR[0] = WDT_RR_RR_Reload;
      sendCalStatus(2, bleStep, bleTotal, bleAngle);
      sendAngleKeepalive();
    }

    if (topSensor && topSensor->isDataReady()) {
      topSensor->getRangingData(&d);
      if (storeTop && topFrames < CAL_FRAMES_PER_STEP) {
        for (int i = 0; i < CAL_VECTOR_SIZE; i++) {
          float v = (float)d.distance_mm[i];
          topSum[i]   += (long)v;
          topSumSq[i] += v * v;
        }
        topFrames++;
      }
    }

    if (botSensor && botSensor->isDataReady()) {
      botSensor->getRangingData(&d);
      if (storeBot && botFrames < CAL_FRAMES_PER_STEP) {
        for (int i = 0; i < CAL_VECTOR_SIZE; i++) {
          float v = (float)d.distance_mm[i];
          botSum[i]   += (long)v;
          botSumSq[i] += v * v;
        }
        botFrames++;
      }
    }

    int progress = storeTop ? topFrames : botFrames;
    int filled = (progress * 20) / CAL_FRAMES_PER_STEP;
    Serial.print("\r  Capturing... [");
    for (int b = 0; b < 20; b++) Serial.print(b < filled ? '=' : ' ');
    Serial.print("] ");
    Serial.print(progress); Serial.print("/");
    Serial.print(CAL_FRAMES_PER_STEP); Serial.print("   ");
  }
  Serial.println();

  if (storeTop && topFrames > 0) {
    float n = (float)topFrames;
    for (int i = 0; i < CAL_VECTOR_SIZE; i++) {
      float mean = (float)topSum[i] / n;
      topMean[i] = (int)mean;
      float variance = (topSumSq[i] / n) - (mean * mean);
      topStd[i] = (variance > 0.0f) ? sqrtf(variance) : 0.0f;
    }
  }
  if (storeBot && botFrames > 0) {
    float n = (float)botFrames;
    for (int i = 0; i < CAL_VECTOR_SIZE; i++) {
      float mean = (float)botSum[i] / n;
      botMean[i] = (int)mean;
      float variance = (botSumSq[i] / n) - (mean * mean);
      botStd[i] = (variance > 0.0f) ? sqrtf(variance) : 0.0f;
    }
  }

  bool ok = true;
  if (storeTop && topFrames < CAL_FRAMES_PER_STEP / 2) {
    Serial.println("  WARNING: Top sensor captured fewer frames than expected.");
    ok = false;
  }
  if (storeBot && botFrames < CAL_FRAMES_PER_STEP / 2) {
    Serial.println("  WARNING: Bottom sensor captured fewer frames than expected.");
    ok = false;
  }
  return ok;
}


// ═════════════════════════════════════════════════════════════════════════════
//  CALIBRATION CODE PRINTER
//  Called at end of runCalibration(). Prints all captured arrays as valid C++
//  that can be copy-pasted into the savedCal section of the .cpp file.
// ═════════════════════════════════════════════════════════════════════════════

static void printCalibrationCode() {
  Serial.println();
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.println("  Paste the block below into the savedCal section of");
  Serial.println("  main_lucas_collins.cpp, then set USE_SAVED_CAL 1");
  Serial.println("  and reflash to skip calibration on future boots.");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

  // savedTopData
  Serial.print("static const int savedTopData["); Serial.print(NUM_CAL_PATTERNS);
  Serial.print("]["); Serial.print(CAL_VECTOR_SIZE); Serial.println("] = {");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print("  {");
    for (int i = 0; i < CAL_VECTOR_SIZE; i++) {
      Serial.print(calTopData[s][i]); if (i < CAL_VECTOR_SIZE-1) Serial.print(',');
    }
    Serial.print(s < NUM_CAL_PATTERNS-1 ? "}," : "}"); Serial.println(); delay(2);
  }
  Serial.println("};");

  // savedTopStd
  Serial.print("static const float savedTopStd["); Serial.print(NUM_CAL_PATTERNS);
  Serial.print("]["); Serial.print(CAL_VECTOR_SIZE); Serial.println("] = {");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print("  {");
    for (int i = 0; i < CAL_VECTOR_SIZE; i++) {
      Serial.print(calTopStd[s][i], 3); if (i < CAL_VECTOR_SIZE-1) Serial.print(',');
    }
    Serial.print(s < NUM_CAL_PATTERNS-1 ? "}," : "}"); Serial.println(); delay(2);
  }
  Serial.println("};");

  // savedTopMask
  Serial.print("static const uint8_t savedTopMask["); Serial.print(NUM_CAL_PATTERNS);
  Serial.println("][8] = {");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print("  {");
    for (int b = 0; b < 8; b++) {
      Serial.print("0x"); if (calTopMask[s][b] < 0x10) Serial.print('0');
      Serial.print(calTopMask[s][b], HEX); if (b < 7) Serial.print(',');
    }
    Serial.print(s < NUM_CAL_PATTERNS-1 ? "}," : "}"); Serial.println();
  }
  Serial.println("};");

  // savedTopThresh
  Serial.print("static const int savedTopThresh["); Serial.print(NUM_CAL_PATTERNS); Serial.println("] = {");
  Serial.print("  ");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print(calTopThresh[s]); if (s < NUM_CAL_PATTERNS-1) Serial.print(',');
  }
  Serial.println("\n};");

  // savedBotData
  Serial.print("static const int savedBotData["); Serial.print(NUM_CAL_PATTERNS);
  Serial.print("]["); Serial.print(CAL_VECTOR_SIZE); Serial.println("] = {");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print("  {");
    for (int i = 0; i < CAL_VECTOR_SIZE; i++) {
      Serial.print(calBotData[s][i]); if (i < CAL_VECTOR_SIZE-1) Serial.print(',');
    }
    Serial.print(s < NUM_CAL_PATTERNS-1 ? "}," : "}"); Serial.println(); delay(2);
  }
  Serial.println("};");

  // savedBotStd
  Serial.print("static const float savedBotStd["); Serial.print(NUM_CAL_PATTERNS);
  Serial.print("]["); Serial.print(CAL_VECTOR_SIZE); Serial.println("] = {");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print("  {");
    for (int i = 0; i < CAL_VECTOR_SIZE; i++) {
      Serial.print(calBotStd[s][i], 3); if (i < CAL_VECTOR_SIZE-1) Serial.print(',');
    }
    Serial.print(s < NUM_CAL_PATTERNS-1 ? "}," : "}"); Serial.println(); delay(2);
  }
  Serial.println("};");

  // savedBotMask
  Serial.print("static const uint8_t savedBotMask["); Serial.print(NUM_CAL_PATTERNS);
  Serial.println("][8] = {");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print("  {");
    for (int b = 0; b < 8; b++) {
      Serial.print("0x"); if (calBotMask[s][b] < 0x10) Serial.print('0');
      Serial.print(calBotMask[s][b], HEX); if (b < 7) Serial.print(',');
    }
    Serial.print(s < NUM_CAL_PATTERNS-1 ? "}," : "}"); Serial.println();
  }
  Serial.println("};");

  // savedBotThresh
  Serial.print("static const int savedBotThresh["); Serial.print(NUM_CAL_PATTERNS); Serial.println("] = {");
  Serial.print("  ");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print(calBotThresh[s]); if (s < NUM_CAL_PATTERNS-1) Serial.print(',');
  }
  Serial.println("\n};");

  // savedWristThresh
  Serial.print("static const int savedWristThresh = "); Serial.print(calWristThresh); Serial.println(';');

  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.println("  Scroll up in Serial Monitor to see the full block.");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
}


// ═════════════════════════════════════════════════════════════════════════════
//  FLASH PERSISTENCE  (LittleFS — survives power cycles, no reflash needed)
// ═════════════════════════════════════════════════════════════════════════════

static const char*    CAL_FLASH_PATH = "/wallaby_cal.dat";
static const uint32_t CAL_FLASH_MAGIC = 0xCA1B0001;

static bool saveCalibrationToFlash() {
  if (!InternalFS.begin()) {
    Serial.println("Flash: filesystem init failed.");
    return false;
  }
  File f(InternalFS);
  if (!f.open(CAL_FLASH_PATH, FILE_O_WRITE)) {
    Serial.println("Flash: could not open for write.");
    return false;
  }
  f.write((const uint8_t*)&CAL_FLASH_MAGIC, sizeof(CAL_FLASH_MAGIC));
  f.write((const uint8_t*)calTopData,        sizeof(calTopData));
  f.write((const uint8_t*)calBotData,        sizeof(calBotData));
  f.write((const uint8_t*)calTopStd,         sizeof(calTopStd));
  f.write((const uint8_t*)calBotStd,         sizeof(calBotStd));
  f.write((const uint8_t*)calTopMask,        sizeof(calTopMask));
  f.write((const uint8_t*)calBotMask,        sizeof(calBotMask));
  f.write((const uint8_t*)calTopThresh,      sizeof(calTopThresh));
  f.write((const uint8_t*)calBotThresh,      sizeof(calBotThresh));
  f.write((const uint8_t*)&calWristThresh,   sizeof(calWristThresh));
  f.close();
  Serial.println("  Calibration saved to flash.");
  return true;
}

bool loadCalibrationFromFlash() {
  if (!InternalFS.begin()) return false;
  File f(InternalFS);
  if (!f.open(CAL_FLASH_PATH, FILE_O_READ)) return false;

  uint32_t magic = 0;
  f.read((uint8_t*)&magic, sizeof(magic));
  if (magic != CAL_FLASH_MAGIC) { f.close(); return false; }

  f.read((uint8_t*)calTopData,      sizeof(calTopData));
  f.read((uint8_t*)calBotData,      sizeof(calBotData));
  f.read((uint8_t*)calTopStd,       sizeof(calTopStd));
  f.read((uint8_t*)calBotStd,       sizeof(calBotStd));
  f.read((uint8_t*)calTopMask,      sizeof(calTopMask));
  f.read((uint8_t*)calBotMask,      sizeof(calBotMask));
  f.read((uint8_t*)calTopThresh,    sizeof(calTopThresh));
  f.read((uint8_t*)calBotThresh,    sizeof(calBotThresh));
  f.read((uint8_t*)&calWristThresh, sizeof(calWristThresh));
  f.close();

  // Angles are always fixed — reconstruct from constants rather than storing them.
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    calTopAngles[s] =  CAL_ANGLES_DEG[s];
    calBotAngles[s] = -CAL_ANGLES_DEG[s];
    calTopDB[s] = { calTopAngles[s], calTopData[s], calTopMask[s], calTopThresh[s], calTopStd[s] };
    calBotDB[s] = { calBotAngles[s], calBotData[s], calBotMask[s], calBotThresh[s], calBotStd[s] };
  }
  calibrationDone = true;

  Serial.println("  Calibration loaded from flash.");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print("    E"); Serial.print((int)calTopAngles[s]);
    Serial.print("°  px="); Serial.print(maskPopCount(calTopMask[s]));
    Serial.print("  thresh="); Serial.print(calTopThresh[s]);
    Serial.print("  |  F-"); Serial.print((int)(-calBotAngles[s]));
    Serial.print("°  px="); Serial.print(maskPopCount(calBotMask[s]));
    Serial.print("  thresh="); Serial.println(calBotThresh[s]);
  }
  Serial.print("  Wrist threshold: "); Serial.print(calWristThresh); Serial.println("mm");
  return true;
}


// ═════════════════════════════════════════════════════════════════════════════
//  MAIN CALIBRATION ROUTINE
// ═════════════════════════════════════════════════════════════════════════════

void runCalibration(SparkFun_VL53L5CX* topSensor,
                    SparkFun_VL53L5CX* botSensor) {

  const uint8_t totalSteps = (uint8_t)(NUM_CAL_PATTERNS * 2);

  Serial.println("\n");
  Serial.println("╔═══════════════════════════════════════════════════╗");
  Serial.println("║         LIVE CALIBRATION — Wallaby Clarity        ║");
  Serial.println("╚═══════════════════════════════════════════════════╝");
  Serial.println("This will guide you through 18 hold positions.");
  Serial.println("Range: 0° to 80° extension and flexion.");
  Serial.println("Trigger each capture via: Serial key, button, OR web UI.\n");

  sendCalStatus(0, 0, totalSteps, 0);  // notify web: calibration starting

  // Fixed angles — no user input needed
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    calTopAngles[s] =  CAL_ANGLES_DEG[s];
    calBotAngles[s] = -CAL_ANGLES_DEG[s];
  }

  Serial.println("Calibration angles:");
  Serial.print("  Extension: ");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print((int)calTopAngles[s]); Serial.print("°");
    if (s < NUM_CAL_PATTERNS-1) Serial.print(", ");
  }
  Serial.println();
  Serial.print("  Flexion:   ");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    if (calTopAngles[s] > 0.0f) Serial.print("-");
    Serial.print((int)calTopAngles[s]); Serial.print("°");
    if (s < NUM_CAL_PATTERNS-1) Serial.print(", ");
  }
  Serial.println("\n");

  // Static to reduce stack pressure — runCalibration is never called recursively.
  static int   topMeanBuf[CAL_VECTOR_SIZE];
  static float topStdBuf[CAL_VECTOR_SIZE];
  static int   botMeanBuf[CAL_VECTOR_SIZE];
  static float botStdBuf[CAL_VECTOR_SIZE];

  // ── EXTENSION STEPS (steps 0-8) ─────────────────────────────────────────
  Serial.println("━━━━━━━━━━  EXTENSION PHASE  ━━━━━━━━━━");

  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    int deg = (int)calTopAngles[s];
    Serial.println();
    Serial.print("--- Step "); Serial.print(s+1); Serial.print("/18 ---  ");
    Serial.print("Hold at "); Serial.print(deg); Serial.println("° EXTENSION");
    Serial.println("  Trigger via: Serial key / button / web Capture button...");
    waitForUser((uint8_t)s, totalSteps, (int8_t)calTopAngles[s]);

    captureStep(topSensor, true, botSensor, false,
                topMeanBuf, topStdBuf, botMeanBuf, botStdBuf,
                (uint8_t)s, totalSteps, (int8_t)calTopAngles[s]);

    sendAngleKeepalive();  // prevent webmonitor timeout during post-capture processing

    memcpy(calTopData[s], topMeanBuf, sizeof(int)   * CAL_VECTOR_SIZE);
    memcpy(calTopStd[s],  topStdBuf,  sizeof(float) * CAL_VECTOR_SIZE);

    calTopThresh[s] = deriveThreshold(calTopData[s]);
    if (s == 0) calWristThresh = calTopThresh[s];
    Serial.print("  Threshold: "); Serial.print(calTopThresh[s]); Serial.println("mm");

    buildMask(calTopData[s], calTopThresh[s], calTopMask[s]);
    int px = maskPopCount(calTopMask[s]);

    float avgStd = 0;
    for (int i = 0; i < CAL_VECTOR_SIZE; i++) avgStd += calTopStd[s][i];
    avgStd /= CAL_VECTOR_SIZE;
    Serial.print("  Done. Wrist pixels: "); Serial.print(px);
    Serial.print("/64  Avg noise: "); Serial.print(avgStd, 1); Serial.println("mm");

    // Brief green flash: step captured successfully
    digitalWrite(PIN_LED_GRN, LOW); delay(120); digitalWrite(PIN_LED_GRN, HIGH);
    sendAngleKeepalive();  // prevent webmonitor timeout during green flash delay

    if (s == 0 || s == NUM_CAL_PATTERNS-1) {
      char lbl[20]; sprintf(lbl, "Top E%d deg", deg);
      printGrid(calTopData[s], lbl);
    }
    sendAngleKeepalive();  // prevent webmonitor timeout after printGrid/serial output
  }

  // ── FLEXION STEPS (steps 9-17) ───────────────────────────────────────────
  Serial.println("\n━━━━━━━━━━  FLEXION PHASE  ━━━━━━━━━━━━");

  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    int deg = (int)(-calBotAngles[s]);
    Serial.println();
    Serial.print("--- Step "); Serial.print(s+10); Serial.print("/18 ---  ");
    if (deg == 0) Serial.println("Hold at 0° NEUTRAL (bottom sensor)");
    else { Serial.print("Hold at -"); Serial.print(deg); Serial.println("° FLEXION"); }
    Serial.println("  Trigger via: Serial key / button / web Capture button...");
    waitForUser((uint8_t)(s + NUM_CAL_PATTERNS), totalSteps, (int8_t)calBotAngles[s]);

    captureStep(topSensor, false, botSensor, true,
                topMeanBuf, topStdBuf, botMeanBuf, botStdBuf,
                (uint8_t)(s + NUM_CAL_PATTERNS), totalSteps, (int8_t)calBotAngles[s]);

    sendAngleKeepalive();  // prevent webmonitor timeout during post-capture processing

    memcpy(calBotData[s], botMeanBuf, sizeof(int)   * CAL_VECTOR_SIZE);
    memcpy(calBotStd[s],  botStdBuf,  sizeof(float) * CAL_VECTOR_SIZE);

    calBotThresh[s] = deriveThreshold(calBotData[s]);
    if (s == 0) calWristThresh = min(calWristThresh, calBotThresh[s]);
    Serial.print("  Threshold: "); Serial.print(calBotThresh[s]); Serial.println("mm");

    buildMask(calBotData[s], calBotThresh[s], calBotMask[s]);
    int px = maskPopCount(calBotMask[s]);

    float avgStd = 0;
    for (int i = 0; i < CAL_VECTOR_SIZE; i++) avgStd += calBotStd[s][i];
    avgStd /= CAL_VECTOR_SIZE;
    Serial.print("  Done. Wrist pixels: "); Serial.print(px);
    Serial.print("/64  Avg noise: "); Serial.print(avgStd, 1); Serial.println("mm");

    // Brief green flash: step captured successfully
    digitalWrite(PIN_LED_GRN, LOW); delay(120); digitalWrite(PIN_LED_GRN, HIGH);
    sendAngleKeepalive();  // prevent webmonitor timeout during green flash delay

    if (s == 0 || s == NUM_CAL_PATTERNS-1) {
      char lbl[20]; sprintf(lbl, "Bot F%d deg", deg);
      printGrid(calBotData[s], lbl);
    }
    sendAngleKeepalive();  // prevent webmonitor timeout after printGrid/serial output
  }

  // ── Assemble Pattern structs ─────────────────────────────────────────────
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    calTopDB[s].angle  = calTopAngles[s];
    calTopDB[s].data   = calTopData[s];
    calTopDB[s].mask   = calTopMask[s];
    calTopDB[s].thresh = calTopThresh[s];
    calTopDB[s].stdDev = calTopStd[s];

    calBotDB[s].angle  = calBotAngles[s];
    calBotDB[s].data   = calBotData[s];
    calBotDB[s].mask   = calBotMask[s];
    calBotDB[s].thresh = calBotThresh[s];
    calBotDB[s].stdDev = calBotStd[s];
  }

  // ── Summary ─────────────────────────────────────────────────────────────
  Serial.println("\n╔═══════════════════════════════════════════════════╗");
  Serial.println(  "║           CALIBRATION COMPLETE                    ║");
  Serial.println(  "╚═══════════════════════════════════════════════════╝");
  Serial.print("  Wrist threshold : "); Serial.print(calWristThresh); Serial.println("mm");
  Serial.println("  Active range    : 0° to 80° (extension and flexion)");
  Serial.print("  Patterns/sensor : "); Serial.println(NUM_CAL_PATTERNS);
  Serial.println("\n  Pattern summary:");
  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    Serial.print("    E"); Serial.print((int)calTopAngles[s]);
    Serial.print("°  px="); Serial.print(maskPopCount(calTopMask[s]));
    Serial.print("  thresh="); Serial.print(calTopThresh[s]);
    Serial.print("  |  F-"); Serial.print((int)(-calBotAngles[s]));
    Serial.print("°  px="); Serial.print(maskPopCount(calBotMask[s]));
    Serial.print("  thresh="); Serial.println(calBotThresh[s]);
  }
  Serial.println("\n  Starting live angle estimation...");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

  saveCalibrationToFlash();          // persist to flash — survives power cycles
  sendCalStatus(3, totalSteps, totalSteps, 0);  // notify web: done (before long serial dump)
  calibrationDone = true;

  printCalibrationCode();            // serial backup — useful if flash fails
}
