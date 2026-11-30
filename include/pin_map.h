#pragma once

namespace pins {

#if defined(__AVR_ATmega328P__)
// Arduino Pro Mini 3.3V / 8MHz (I2C is hardware-fixed on A4 = SDA, A5 = SCL)
constexpr int PIN_ALERT        = 2;   // D2  -> Shared open-drain ALERT#
constexpr int PIN_BTN_INPUT    = 3;   // D3  -> Follower 1: Button (to GND)
constexpr int PIN_ENC_CLK      = 4;   // D4  -> Follower 2: KY-040 CLK
constexpr int PIN_ENC_DT       = 5;   // D5  -> Follower 2: KY-040 DT
constexpr int PIN_ENC_SW       = 6;   // D6  -> Follower 2: KY-040 SW
constexpr int PIN_POT_INPUT    = A0;  // A0  -> Follower 3: Pot wiper
constexpr int PIN_STATUS_LED   = 13;  // D13 -> Onboard status LED

#elif defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr int CARD_KEY_PINS[8] = {4, 5, 6, 7, 15, 16, 17, 18};
constexpr int PIN_MODE_BTN     = 0;
constexpr int PIN_OCT_UP_BTN   = 10;
constexpr int PIN_OCT_DN_BTN   = 11;
constexpr int PIN_SCL_UP_BTN   = 12;
constexpr int PIN_SCL_DN_BTN   = 13;
constexpr int PIN_I2C_SDA      = 8;
constexpr int PIN_I2C_SCL      = 9;
constexpr int PIN_ALERT        = 14;
constexpr int PIN_MOD_PWR_EN   = 21;

#else
// HiLetgo ESP-32S (H-03 Breadboard Leader)
constexpr int CARD_KEY_PINS[8] = {15, 2, 0, 4, 16, 17, 5, 18};
constexpr int PIN_MODE_BTN     = 19;
constexpr int PIN_OCT_UP_BTN   = 13;
constexpr int PIN_OCT_DN_BTN   = 12;
constexpr int PIN_SCL_UP_BTN   = 14;
constexpr int PIN_SCL_DN_BTN   = 27;
constexpr int PIN_I2C_SDA      = 21;
constexpr int PIN_I2C_SCL      = 22;
constexpr int PIN_ALERT        = 23;
constexpr int PIN_MOD_PWR_EN   = 25;
constexpr int PIN_SIM_RESET    = 33;
#endif

} // namespace pins
