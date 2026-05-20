#pragma once
// ── RAW PIXEL DUMP ────────────────────────────────────────────────────────────
// Send any character over Serial to print the live 8x8 distance grids for both
// sensors.  Useful for comparing live pixel values against calibration data to
// diagnose threshold or geometry issues.

#include "sensor_setup.h"
#include "config.h"

static void checkSerialDump() {
  if (!Serial.available()) return;
  while (Serial.available()) Serial.read();  // flush

  Serial.println("\n--- RAW PIXEL DUMP (8x8 distances in mm) ---");
#if SENSOR_MODE == 0 || SENSOR_MODE == 2
  Serial.println("TOP sensor:");
  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      int val = topScan[row * 8 + col];
      if      (val <   10) Serial.print("   ");
      else if (val <  100) Serial.print("  ");
      else if (val < 1000) Serial.print(" ");
      Serial.print(val);
      Serial.print(" ");
    }
    Serial.println();
  }
#endif
#if SENSOR_MODE == 1 || SENSOR_MODE == 2
  Serial.println("BOTTOM sensor:");
  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      int val = botScan[row * 8 + col];
      if      (val <   10) Serial.print("   ");
      else if (val <  100) Serial.print("  ");
      else if (val < 1000) Serial.print(" ");
      Serial.print(val);
      Serial.print(" ");
    }
    Serial.println();
  }
#endif
  Serial.println("--- END DUMP ---\n");
}
