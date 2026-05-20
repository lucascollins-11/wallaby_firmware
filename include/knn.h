#pragma once
// ── KNN — VARIANCE-WEIGHTED BACKGROUND-FILTERED MANHATTAN DISTANCE ────────────
// calculateAngle() runs one sensor's live pixel data against a pattern database
// and returns the best-estimate angle with confidence score.
//
// Distance metric: weighted Manhattan, weight = 1/(stdDev+1) per pixel.
// Stable pixels dominate; noisy boundary pixels contribute almost nothing.
// Include once from the main .cpp.

#include "calibration_v11.h"
#include "config.h"

static KNNResult calculateAngle(int* liveData, Pattern* db, int numPatterns,
                                int wristThresh, float prevAngle) {
  SortEntry entries[35];  // sized for the largest possible database (t3=17, live=9)

  for (int i = 0; i < numPatterns; i++) {
    const int*     pat    = db[i].data;
    const uint8_t* mask   = db[i].mask;
    const float*   stdDev = db[i].stdDev;
    int patThresh = (db[i].thresh > 0) ? db[i].thresh : wristThresh;

    float totalDist   = 0.0f;
    float totalWeight = 0.0f;
    int   validCount  = 0;

    for (int j = 0; j < VECTOR_SIZE; j++) {
      if (maskBit(mask, j) &&
          liveData[j] < patThresh &&
          pat[j]      < patThresh)
      {
        float w = (stdDev != nullptr)
                  ? 1.0f / (stdDev[j] + 1.0f)
                  : 1.0f;
        totalDist   += w * (float)abs((long)liveData[j] - (long)pat[j]);
        totalWeight += w;
        validCount++;
      }
    }

    entries[i].id          = i;
    entries[i].validPixels = validCount;
    entries[i].avgError    = (validCount >= MIN_VALID_PIXELS && totalWeight > 0.0f)
                               ? totalDist / totalWeight
                               : 99999.0f;
  }

  // Linear scan for K=3 best entries
  int kIdx[3] = {0, 1, 2};
  for (int i = 0; i < numPatterns; i++) {
    if (entries[i].avgError < entries[kIdx[0]].avgError) {
      kIdx[2] = kIdx[1]; kIdx[1] = kIdx[0]; kIdx[0] = i;
    } else if (entries[i].avgError < entries[kIdx[1]].avgError && i != kIdx[0]) {
      kIdx[2] = kIdx[1]; kIdx[1] = i;
    } else if (entries[i].avgError < entries[kIdx[2]].avgError && i != kIdx[0] && i != kIdx[1]) {
      kIdx[2] = i;
    }
  }

  // Validity gate — too few pixels, hold last reading with zero confidence
  if (entries[kIdx[0]].validPixels < MIN_VALID_PIXELS) {
    KNNResult r;
    r.rawAngle         = prevAngle;
    r.validPixels      = entries[kIdx[0]].validPixels;
    r.bestPatternAngle = (int)db[entries[kIdx[0]].id].angle;
    r.confidence       = 0.0f;
    return r;
  }

  // Max error gate — no close match, hold last reading with zero confidence
  if (entries[kIdx[0]].avgError > MAX_KNN_ERROR) {
    KNNResult r;
    r.rawAngle         = prevAngle;
    r.validPixels      = entries[kIdx[0]].validPixels;
    r.bestPatternAngle = (int)db[entries[kIdx[0]].id].angle;
    r.confidence       = 0.0f;
    return r;
  }

  // Exact match shortcut
  if (entries[kIdx[0]].avgError < 0.5f) {
    KNNResult r;
    r.rawAngle         = db[entries[kIdx[0]].id].angle;
    r.validPixels      = entries[kIdx[0]].validPixels;
    r.bestPatternAngle = (int)db[entries[kIdx[0]].id].angle;
    float px           = (float)entries[kIdx[0]].validPixels;
    r.confidence       = px * px;
    return r;
  }

  // Inverse-distance weighted blend of K nearest neighbours
  float weightedSum = 0.0f, totalWeight = 0.0f;
  for (int k = 0; k < K_NEIGHBORS && k < numPatterns; k++) {
    float w   = 1.0f / (entries[kIdx[k]].avgError + 1.0f);
    weightedSum  += w * db[entries[kIdx[k]].id].angle;
    totalWeight  += w;
  }

  KNNResult r;
  r.rawAngle         = weightedSum / totalWeight;
  r.validPixels      = entries[kIdx[0]].validPixels;
  r.bestPatternAngle = (int)db[entries[kIdx[0]].id].angle;
  float px           = (float)entries[kIdx[0]].validPixels;
  r.confidence       = (px * px) / (entries[kIdx[0]].avgError + 1.0f);
  return r;
}
