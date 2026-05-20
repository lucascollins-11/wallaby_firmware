/*
 * Wallaby PCB-0814 bootloader board definition
 * Based on Adafruit Feather nRF52832 board.h
 *
 * Key differences from feather_nrf52832:
 *   UART:   RX=P0.11, TX=P0.12  (DBG header J2, was P0.08/P0.06)
 *   LEDs:   active-LOW RGB LED1  (was active-HIGH discrete LEDs)
 *   Button: SW1n = P0.01        (was P0.20)
 */

#ifndef _WALLABY_NRF52832_H
#define _WALLABY_NRF52832_H

/*------------------------------------------------------------------*/
/* LED — RGB LED1 (EAST1616RGBA3), active LOW
 * PRIMARY   = Green (P0.13) — solid on while in DFU mode
 * SECONDARY = Blue  (P0.20) — blinks during packet transfer
 *------------------------------------------------------------------*/
#define LEDS_NUMBER       2
#define LED_PRIMARY_PIN   13  // P0.13  LED_GRN_PWMn
#define LED_SECONDARY_PIN 20  // P0.20  LED_BLU_PWMn
#define LED_STATE_ON      0   // active LOW: drive LOW to turn on

/*------------------------------------------------------------------*/
/* BUTTON — SW1n (P0.01), active LOW, MCU pull-up
 * Hold SW1 during reset to enter serial DFU mode.
 * Both DFU and DFU_OTA map to the same pin (one button on PCB).
 *------------------------------------------------------------------*/
#define BUTTON_DFU        1   // P0.01  SW1n
#define BUTTON_DFU_OTA    1   // P0.01  SW1n (same button)
#define BUTTON_PULL       NRF_GPIO_PIN_PULLUP

/*------------------------------------------------------------------*/
/* UART — serial DFU over J2 debug header
 * From nRF perspective: RX=P0.11 (DBG_TX net), TX=P0.12 (DBG_RX net)
 *------------------------------------------------------------------*/
#define RX_PIN_NUMBER  11   // P0.11
#define TX_PIN_NUMBER  12   // P0.12
#define CTS_PIN_NUMBER 0
#define RTS_PIN_NUMBER 0
#define HWFC           false

//--------------------------------------------------------------------+
// BLE OTA
//--------------------------------------------------------------------+
#define BLEDIS_MANUFACTURER  "Clarity Design"
#define BLEDIS_MODEL         "Wallaby PCB-0814"

#define UF2_PRODUCT_NAME     "Wallaby PCB-0814"
#define UF2_INDEX_URL        "https://www.claritydesign.com"

#endif // _WALLABY_NRF52832_H
