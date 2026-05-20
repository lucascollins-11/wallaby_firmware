#pragma once
// ── FLASH CALIBRATION PERSISTENCE ────────────────────────────────────────────
// Saves and loads calibration data to/from LittleFS on the nRF52832's internal
// flash.  Data survives reboots and power cycles.
//
// Usage (handled automatically by setup() in the main .cpp):
//   saveCalToFlash()  — call once after runCalibration() completes
//   loadCalFromFlash() — call on boot; returns true if valid data found
//
// The magic number encodes NUM_CAL_PATTERNS and CAL_VECTOR_SIZE so stale data
// from a different calibration layout is automatically rejected.

#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include "calibration_v11.h"

using namespace Adafruit_LittleFS_Namespace;

#define CAL_FLASH_FILE  "/wallaby_cal.dat"
#define CAL_FLASH_MAGIC (0xCAFE0000u \
                         | ((uint32_t)NUM_CAL_PATTERNS << 8) \
                         | (uint32_t)(CAL_VECTOR_SIZE  >> 3))

// ── SAVE ──────────────────────────────────────────────────────────────────────
static bool saveCalToFlash() {
  File f(InternalFS);
  if (!f.open(CAL_FLASH_FILE, FILE_O_WRITE)) {
    Serial.println("  Flash: could not open file for writing.");
    return false;
  }

  uint32_t magic = CAL_FLASH_MAGIC;
  f.write((uint8_t*)&magic,          sizeof(magic));
  f.write((uint8_t*)calTopData,      sizeof(calTopData));
  f.write((uint8_t*)calTopStd,       sizeof(calTopStd));
  f.write((uint8_t*)calTopMask,      sizeof(calTopMask));
  f.write((uint8_t*)calTopThresh,    sizeof(calTopThresh));
  f.write((uint8_t*)calBotData,      sizeof(calBotData));
  f.write((uint8_t*)calBotStd,       sizeof(calBotStd));
  f.write((uint8_t*)calBotMask,      sizeof(calBotMask));
  f.write((uint8_t*)calBotThresh,    sizeof(calBotThresh));
  f.write((uint8_t*)&calWristThresh, sizeof(calWristThresh));
  f.close();

  Serial.println("  Calibration auto-saved to flash.");
  return true;
}

// ── LOAD ──────────────────────────────────────────────────────────────────────
static bool loadCalFromFlash() {
  File f(InternalFS);
  if (!f.open(CAL_FLASH_FILE, FILE_O_READ)) {
    return false;  // no saved data yet
  }

  uint32_t magic = 0;
  f.read(&magic, sizeof(magic));
  if (magic != CAL_FLASH_MAGIC) {
    f.close();
    Serial.println("  Flash: format mismatch — recalibration required.");
    return false;
  }

  f.read(calTopData,      sizeof(calTopData));
  f.read(calTopStd,       sizeof(calTopStd));
  f.read(calTopMask,      sizeof(calTopMask));
  f.read(calTopThresh,    sizeof(calTopThresh));
  f.read(calBotData,      sizeof(calBotData));
  f.read(calBotStd,       sizeof(calBotStd));
  f.read(calBotMask,      sizeof(calBotMask));
  f.read(calBotThresh,    sizeof(calBotThresh));
  f.read(&calWristThresh, sizeof(calWristThresh));
  f.close();

  for (int s = 0; s < NUM_CAL_PATTERNS; s++) {
    calTopAngles[s] =  CAL_ANGLES_DEG[s];
    calBotAngles[s] = -CAL_ANGLES_DEG[s];
    calTopDB[s] = { calTopAngles[s], calTopData[s], calTopMask[s], calTopThresh[s], calTopStd[s] };
    calBotDB[s] = { calBotAngles[s], calBotData[s], calBotMask[s], calBotThresh[s], calBotStd[s] };
  }
  calibrationDone = true;
  return true;
}
