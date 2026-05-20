#pragma once
// ── BLE SETUP AND TRANSMIT ────────────────────────────────────────────────────
// BLE objects, characteristic setup, advertising, and packet transmission.
// Include once from the main .cpp. All functions are static.
//
// sendBLE() takes settleFrames as a parameter (it is a global in main .cpp).

#include <bluefruit.h>
#include "calibration_v11.h"
#include "config.h"

// Callbacks are defined in main_lucas_collins.cpp
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);

// ── BLE UUIDs ─────────────────────────────────────────────────────────────────
static uint8_t const TOF_SVC_UUID[] = {
  0x5A, 0x6B, 0x7C, 0x8D, 0x9E, 0x0F, 0xB1, 0x92,
  0xA8, 0x47, 0xD6, 0xE5, 0xC4, 0xA1, 0xB2, 0xF3
};
static uint8_t const ANGLE_CHAR_UUID[]  = { 0x01, 0x00 };
static uint8_t const STATUS_CHAR_UUID[] = { 0x02, 0x00 };
static uint8_t const CMD_CHAR_UUID[]    = { 0x03, 0x00 };  // WRITE  web→device
static uint8_t const CAL_CHAR_UUID[]    = { 0x04, 0x00 };  // NOTIFY device→web

// ── BLE OBJECTS ───────────────────────────────────────────────────────────────
static BLEService        tofService(TOF_SVC_UUID);
static BLECharacteristic angleChar(ANGLE_CHAR_UUID);
static BLECharacteristic statusChar(STATUS_CHAR_UUID);
static BLECharacteristic cmdChar(CMD_CHAR_UUID);
static BLECharacteristic calChar(CAL_CHAR_UUID);

// CMD write callback — defined in main_lucas_collins.cpp
void onCmdWrite(uint16_t conn_handle, BLECharacteristic* chr, uint8_t* data, uint16_t len);

// CAL_STATUS (0x0004): state | step | total | angle(int8)
// state: 0=idle, 1=waiting_for_position, 2=capturing, 3=done
void sendCalStatus(uint8_t state, uint8_t step, uint8_t total, int8_t angle) {
  uint8_t pkt[4] = { state, step, total, (uint8_t)angle };
  if (Bluefruit.connected()) calChar.notify(pkt, sizeof(pkt));
}

// ── CHARACTERISTIC AND ADVERTISING SETUP ─────────────────────────────────────
static void setupService() {
  tofService.begin();

  angleChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  angleChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  angleChar.setFixedLen(4);
  angleChar.begin();

  statusChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  statusChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  statusChar.setFixedLen(4);
  statusChar.begin();

  cmdChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  cmdChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  cmdChar.setFixedLen(1);
  cmdChar.setWriteCallback(onCmdWrite);
  cmdChar.begin();

  calChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  calChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  calChar.setFixedLen(4);
  calChar.begin();
}

static void startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(tofService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

static void setupBLE() {
  Bluefruit.begin();
  Bluefruit.setTxPower(4);

  uint16_t id = NRF_FICR->DEVICEID[1] & 0xFFFF;
  String devName = "ToF_Sensor_" + String(id, HEX);
  devName.toUpperCase();
  Bluefruit.setName(devName.c_str());

  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  setupService();
  startAdvertising();

  Serial.print("Advertising as: ");
  Serial.println(devName);
}

// ── PACKET TRANSMISSION ───────────────────────────────────────────────────────
// ANGLE  (0x0001): smoothed×10 int16 LE | raw×10 int16 LE
// STATUS (0x0002): top_px | bot_px | flags | dominant
static void sendBLE(float smoothed, float rawAngle,
                    KNNResult& topResult, KNNResult& botResult,
                    uint8_t dominant, int settleFrames) {

  int16_t smoothedInt = (int16_t)constrain(smoothed  * 10.0f, -32768, 32767);
  int16_t rawInt      = (int16_t)constrain(rawAngle  * 10.0f, -32768, 32767);

  uint8_t anglePkt[4];
  anglePkt[0] =  smoothedInt       & 0xFF;
  anglePkt[1] = (smoothedInt >> 8) & 0xFF;
  anglePkt[2] =  rawInt            & 0xFF;
  anglePkt[3] = (rawInt >> 8)      & 0xFF;
  angleChar.notify(anglePkt, sizeof(anglePkt));

  int totalPx = topResult.validPixels + botResult.validPixels;
  uint8_t flags = 0;
  flags |= (1 << 0);                              // sensors_ready
  if (totalPx < MIN_VALID_PIXELS * 2) flags |= (1 << 1);  // low_confidence
  if (fabsf(smoothed) > 70.0f)        flags |= (1 << 2);  // high_angle_warn
  if (settleFrames < 10)              flags |= (1 << 3);  // ema_settling

  uint8_t statusPkt[4];
  statusPkt[0] = (uint8_t)constrain(topResult.validPixels, 0, 64);
  statusPkt[1] = (uint8_t)constrain(botResult.validPixels, 0, 64);
  statusPkt[2] = flags;
  statusPkt[3] = dominant;  // 0=balanced, 1=top(extension), 2=bottom(flexion)
  statusChar.notify(statusPkt, sizeof(statusPkt));
}
