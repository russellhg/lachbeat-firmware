// pin_map.h - Team H03 (LatchBeat / MusicCard) Unified Hardware Pin Map (Task H-01)
//
// Centralizes all pin assignments across:
// Breadboard / 2025 Card Prototype Leader (HiLetgo ESP-32S / ESP-WROOM-32)
// V1 Custom PCB Leader (ESP32-S3-WROOM-1 / ESP32-S3-MINI-1, 12-Pin Bus)
// Follower Modules on ESP32 Dev Boards (HiLetgo ESP-32S / ESP32-WROOM-32 - Owned Stock!)
//  Follower Modules on Arduino Pro Mini (ATmega328P 3.3V 8MHz)

#pragma once
#include <stdint.h>

namespace pins {

#if defined(ARDUINO_AVR_PRO) || defined(__AVR_ATmega328P__)
// ============================================================================
// 4. FOLLOWER MODULE PIN MAP — Arduino Pro Mini (3.3V / 8MHz)
// ============================================================================
const uint8_t PIN_I2C_SDA   = A4;   // Off-grid inner hole A4 on Pro Mini (Pin 3)
const uint8_t PIN_I2C_SCL   = A5;   // Off-grid inner hole A5 on Pro Mini (Pin 4)
const uint8_t PIN_ALERT     = 2;    // D2: Open-drain active-low interrupt (Pin 5)
const uint8_t PIN_BUTTON    = 3;    // D3: Pushbutton / Gateron switch to GND
const uint8_t PIN_ENC_A     = 4;    // D4: Rotary encoder CLK (quadrature A) to GND
const uint8_t PIN_ENC_B     = 5;    // D5: Rotary encoder DT  (quadrature B) to GND
const uint8_t PIN_ENC_SW    = 6;    // D6: Rotary encoder push-switch to GND
const uint8_t PIN_POT       = A0;   // A0: 10k potentiometer wiper (0..3.3V)
const uint8_t PIN_LED       = 13;   // D13: Onboard status LED (HIGH = assigned)

#elif defined(FOLLOWER_ESP32_BUILD)
// ============================================================================
// 3. FOLLOWER MODULE PIN MAP — ESP32 Dev Board (HiLetgo ESP-32S Owned Stock!)
// ============================================================================
const int     PIN_I2C_SDA   = 21;   // P21: I2C_SDA (Yellow wire to shared bus)
const int     PIN_I2C_SCL   = 22;   // P22: I2C_SCL (Green wire to shared bus)
const uint8_t PIN_ALERT     = 23;   // P23: ALERT# open-drain interrupt (Orange wire)
const uint8_t PIN_BUTTON    = 4;    // P4:  Pushbutton / Gateron switch to GND
const uint8_t PIN_ENC_A     = 16;   // P16: Rotary encoder CLK (quadrature A) to GND
const uint8_t PIN_ENC_B     = 17;   // P17: Rotary encoder DT  (quadrature B) to GND
const uint8_t PIN_ENC_SW    = 5;    // P5:  Rotary encoder push-switch to GND
const uint8_t PIN_POT       = 34;   // P34 (ADC1_CH6): 10k potentiometer wiper (0..3.3V)
const uint8_t PIN_LED       = 2;    // P2:  Built-in blue onboard LED on HiLetgo ESP-32S

#elif CONFIG_IDF_TARGET_ESP32S3
// ============================================================================
// 2. V1 CUSTOM PCB LEADER PIN MAP (ESP32-S3 - 12-Pin Module Bus)
// ============================================================================
const int PIN_USB_DM        = 19;   // USB_D-
const int PIN_USB_DP        = 20;   // USB_D+

// 12-Pin Connector — Core Bus (Pins 1..6: Mirrored on Pins 12..7)
const int PIN_SDA           = 8;    // Pin 3 / 10: I2C0_SDA
const int PIN_SCL           = 9;    // Pin 4 / 9:  I2C0_SCL
const int PIN_ALERT         = 15;   // Pin 5 / 8:  Active-low open-drain interrupt
const int PIN_DETECT        = 16;   // Pin 6 / 7:  Module presence detect
const int PIN_MOD_PWR_EN    = 21;   // Enables AP22802 / TPS2553 3V3_MOD load switch
const int PIN_SIM_RESET     = 4;    // Demo simultaneous follower reset line

// 12-Pin Connector — Expansion Lanes (Optional non-mirrored mode)
const int PIN_EXP_SCK       = 12;   // SPI2_SCK  / I2S1_BCK
const int PIN_EXP_MOSI      = 11;   // SPI2_MOSI / I2S1_DOUT
const int PIN_EXP_MISO      = 13;   // SPI2_MISO / I2S1_DIN
const int PIN_EXP_CS        = 10;   // SPI2_CS0  / I2S1_WS
const int PIN_MOD_ADC0      = 5;    // ADC1_CH4  / TOUCH5
const int PIN_MOD_ADC1      = 6;    // ADC1_CH5  / TOUCH6

// Onboard Card Internal I2C1 Bus (MPU-6050 / LSM6DS3 IMU)
const int PIN_IMU_SDA       = 47;   // Dedicated internal IMU SDA
const int PIN_IMU_SCL       = 48;   // Dedicated internal IMU SCL

// 8 Scale-Locked Card Keys + Mode Button
const uint8_t NUM_CARD_KEYS = 8;
const int CARD_KEY_PINS[NUM_CARD_KEYS] = { 1, 2, 3, 5, 6, 7, 14, 17 };
const int PIN_MODE_BTN      = 0;    // GPIO0: Scale/Mode shift button on ESP32-S3

// Addressable RGB LEDs & Battery Sense
const int PIN_RGB_LED       = 38;   // WS2812 / SK6812 data line (RMT DMA)
const int PIN_VBAT_ADC      = 18;   // 100k/100k voltage divider from LiPo VBAT

#else
// ============================================================================
// 1. BREADBOARD & 2025 CARD PROTOTYPE LEADER PIN MAP (HiLetgo ESP-32S)
// ============================================================================
const int PIN_SDA           = 21;   // P21 (Yellow/Grey wire to SDA bus & MPU-6050)
const int PIN_SCL           = 22;   // P22 (Green/Purple wire to SCL bus & MPU-6050)
const int PIN_IMU_SDA       = 21;
const int PIN_IMU_SCL       = 22;

const int PIN_ALERT         = 23;   // P23 (Orange wire to ALERT# bus)
const int PIN_MOD_PWR_EN    = 25;   // P25
const int PIN_SIM_RESET     = 26;   // P26

const uint8_t NUM_CARD_KEYS = 8;
const int CARD_KEY_PINS[NUM_CARD_KEYS] = {
  15,   // Key 0 (Root / C)   - P15
  2,    // Key 1 (2nd / D)    - P2
  0,    // Key 2 (3rd / E)    - P0
  4,    // Key 3 (4th / F)    - P4
  16,   // Key 4 (5th / G)    - P16
  17,   // Key 5 (6th / A)    - P17
  5,    // Key 6 (7th / B)    - P5
  18    // Key 7 (Octave / C) - P18
};
const int PIN_MODE_BTN      = 19;   // P19: Scale/Mode shift

#endif

}  // namespace pins
