#pragma once
// ── RGB LED STATE MACHINE ─────────────────────────────────────────────────────
// LED1 (EAST1616RGBA3) is active-LOW: drive pin LOW to turn color on.
// States are set by the main logic; updateLED() is called each loop iteration
// to handle timed blinking without blocking.
//
// Pin assignments (from config.h):
//   PIN_LED_RED = P0.19
//   PIN_LED_GRN = P0.13
//   PIN_LED_BLU = P0.20

#include <Arduino.h>
#include "config.h"

enum LedState {
  LED_OFF,
  LED_ADVERTISING,   // slow blue blink  — BLE advertising, waiting for connection
  LED_CONNECTED,     // solid green      — BLE connected, normal operation
  LED_ALERT,         // solid red        — angle exceeds high-angle warning threshold
  LED_CALIBRATING,   // fast blue blink  — (set in calibration; not used in main loop)
};

static LedState _ledState      = LED_OFF;
static uint32_t _ledLastToggle = 0;
static bool     _ledBlink      = false;

static void ledInit() {
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GRN, OUTPUT);
  pinMode(PIN_LED_BLU, OUTPUT);
  // All off (HIGH = off for active-low LEDs)
  digitalWrite(PIN_LED_RED, HIGH);
  digitalWrite(PIN_LED_GRN, HIGH);
  digitalWrite(PIN_LED_BLU, HIGH);
}

// Internal: drive all three channels. true = LED on (drives LOW).
static void _ledSetRGB(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_RED, r ? LOW : HIGH);
  digitalWrite(PIN_LED_GRN, g ? LOW : HIGH);
  digitalWrite(PIN_LED_BLU, b ? LOW : HIGH);
}

// Set a new LED state. Static states (solid colors) take effect immediately.
// Blinking states are animated by updateLED().
static void setLedState(LedState state) {
  if (state == _ledState) return;
  _ledState      = state;
  _ledLastToggle = millis();
  _ledBlink      = true;
  switch (state) {
    case LED_OFF:         _ledSetRGB(false, false, false); break;
    case LED_CONNECTED:   _ledSetRGB(false, true,  false); break;
    case LED_ALERT:       _ledSetRGB(true,  false, false); break;
    default: break;  // blinking states handled in updateLED
  }
}

// Call once per loop iteration. Manages blink timing for animated states.
static void updateLED() {
  uint32_t now = millis();
  switch (_ledState) {
    case LED_ADVERTISING:
      // 600 ms on / 600 ms off blue blink
      if (now - _ledLastToggle >= 600) {
        _ledLastToggle = now;
        _ledBlink = !_ledBlink;
        _ledSetRGB(false, false, _ledBlink);
      }
      break;
    case LED_CALIBRATING:
      // 150 ms on / 150 ms off blue blink (faster, used during cal wait)
      if (now - _ledLastToggle >= 150) {
        _ledLastToggle = now;
        _ledBlink = !_ledBlink;
        _ledSetRGB(false, false, _ledBlink);
      }
      break;
    default:
      break;  // static states set once in setLedState
  }
}
