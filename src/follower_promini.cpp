#include <Arduino.h>
#include <Wire.h>
#include "lb_bus.h"
#include "pin_map.h"

// Default to Button (0x01) if built with [env:follower_promini];
// overridden by [env:follower_button], [env:follower_pot], [env:follower_encoder].
#ifndef MODULE_TYPE_SELECT
  #define MODULE_TYPE_SELECT 0x01
#endif

#if (MODULE_TYPE_SELECT != 0x01) && (MODULE_TYPE_SELECT != 0x02) && (MODULE_TYPE_SELECT != 0x03)
  #error "Invalid MODULE_TYPE_SELECT: use 0x01 (Button), 0x02 (Pot), or 0x03 (Encoder)"
#endif

static const uint8_t MY_UID[lb::UID_LEN] = {
    0x4C, 0x42, 0x56, 0x30, 0x00, 0x00, 0x01, static_cast<uint8_t>(MODULE_TYPE_SELECT)
};

static uint8_t          currentAddr    = lb::BOOT_ADDR;
static volatile uint8_t pendingReg     = lb::REG_IDENT;
static volatile uint8_t pendingNewAddr = 0;
static volatile bool    pendingReinit  = false;

// 4-byte REG_EVENTS state matching card_main.cpp: [seq, btn_mask, raw_hi, raw_lo]
static volatile uint8_t  evtSeq        = 0;
static volatile uint8_t  evtBtnMask    = 0;
static volatile uint16_t evtRawVal     = 0;
static volatile bool     evtReadDone   = false;

// Local input debounce / tracking state
static uint8_t  btnShiftReg    = 0xFF;
static bool     btnStableState = false;
static uint8_t  encPrevAB      = 0x03;
static int8_t   encAccum       = 0;
static int16_t  encVirtualRaw  = 512;  // 0..1023 -> MIDI CC 0..127 (starts centered at 64)
static int16_t  lastPotRaw     = -100;
static uint32_t lastScanMs     = 0;

// Open-drain ALERT# (NEVER drives HIGH — safe to tie all followers together)
static inline void setAlert(bool active) {
    if (active) {
        pinMode(pins::PIN_ALERT, OUTPUT);
        digitalWrite(pins::PIN_ALERT, LOW);
    } else {
        pinMode(pins::PIN_ALERT, INPUT);
    }
}

static void publishState(uint8_t btnMask, uint16_t rawVal) {
    noInterrupts();
    evtBtnMask = btnMask;
    evtRawVal  = rawVal;
    evtSeq++;
    interrupts();

    setAlert(true);
    digitalWrite(pins::PIN_STATUS_LED, HIGH);
}

static void onI2CReceive(int numBytes) {
    if (numBytes < 1) return;

    uint8_t buf[16];
    int len = (numBytes > 16) ? 16 : numBytes;
    for (int i = 0; i < len; ++i) {
        buf[i] = static_cast<uint8_t>(Wire.read());
    }
    while (Wire.available()) (void)Wire.read();

    uint8_t cmd = buf[0];
    if (currentAddr == lb::BOOT_ADDR) {
        if (cmd == lb::CMD_ASSIGN && len >= static_cast<int>(1 + lb::UID_LEN + 2)) {
            uint8_t expectedCrc = lb::crc8(buf, 1 + lb::UID_LEN + 1);
            uint8_t rxCrc       = buf[2 + lb::UID_LEN];
            uint8_t newAddr     = buf[1 + lb::UID_LEN];
            if (rxCrc == expectedCrc &&
                lb::uidEqual(&buf[1], MY_UID) &&
                newAddr >= lb::SESSION_FIRST &&
                newAddr <= lb::SESSION_LAST) {
                pendingNewAddr = newAddr;
                pendingReinit  = true;
            }
        }
        pendingReg = lb::REG_IDENT;
    } else {
        if (cmd == lb::REG_UNASSIGN) {
            pendingNewAddr = lb::BOOT_ADDR;
            pendingReinit  = true;
        } else {
            pendingReg = cmd;
        }
    }
}

static void onI2CRequest() {
    if (currentAddr == lb::BOOT_ADDR || pendingReg == lb::REG_IDENT) {
        uint8_t pkt[lb::BOOT_FRAME_LEN];
        pkt[0] = lb::MAGIC;
        pkt[1] = lb::PROTO_VERSION;
        pkt[2] = static_cast<uint8_t>(MODULE_TYPE_SELECT);
        memcpy(&pkt[3], MY_UID, lb::UID_LEN);
        pkt[11] = lb::crc8(pkt, 11);
        Wire.write(pkt, lb::BOOT_FRAME_LEN);
    } else if (pendingReg == lb::REG_EVENTS) {
        uint8_t pkt[lb::EVENTS_LEN] = {
            evtSeq,
            evtBtnMask,
            static_cast<uint8_t>(evtRawVal >> 8),
            static_cast<uint8_t>(evtRawVal & 0xFF)
        };
        Wire.write(pkt, lb::EVENTS_LEN);
        evtReadDone = true;
    } else {
        uint8_t zero = 0x00;
        Wire.write(&zero, 1);
    }
}

static void initI2C(uint8_t addr) {
    currentAddr = addr;
    pendingReg  = (addr == lb::BOOT_ADDR) ? lb::REG_IDENT : lb::REG_EVENTS;
    Wire.begin(currentAddr);
    Wire.onReceive(onI2CReceive);
    Wire.onRequest(onI2CRequest);
}

static void scanInputs() {
#if MODULE_TYPE_SELECT == 0x01
    // Follower 1: Tactile Button (D3 -> ev[1] bit 0)
    btnShiftReg = static_cast<uint8_t>((btnShiftReg << 1) | (digitalRead(pins::PIN_BTN_INPUT) ? 1 : 0));
    if (btnShiftReg == 0x00 && !btnStableState) {
        btnStableState = true;
        publishState(0x01, 0);
        Serial.println(F("[BTN] Pressed"));
    } else if (btnShiftReg == 0xFF && btnStableState) {
        btnStableState = false;
        publishState(0x00, 0);
        Serial.println(F("[BTN] Released"));
    }

#elif MODULE_TYPE_SELECT == 0x03
    // Follower 2: KY-040 Rotary Encoder (D4=CLK, D5=DT -> ev[2..3] CC; D6=SW -> ev[1] bit 0)
    static const int8_t QUAD_TABLE[16] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0
    };
    uint8_t curAB = static_cast<uint8_t>(
        ((digitalRead(pins::PIN_ENC_CLK) ? 1 : 0) << 1) |
         (digitalRead(pins::PIN_ENC_DT)  ? 1 : 0)
    );
    encAccum += QUAD_TABLE[(encPrevAB << 2) | curAB];
    encPrevAB = curAB;

    if (encAccum >= 4) {
        encAccum = 0;
        encVirtualRaw = min(1023, encVirtualRaw + 16); // +2 MIDI CC per detent
        publishState(btnStableState ? 0x01 : 0x00, static_cast<uint16_t>(encVirtualRaw));
        Serial.print(F("[ENC] CW -> CC="));
        Serial.println(encVirtualRaw >> 3);
    } else if (encAccum <= -4) {
        encAccum = 0;
        encVirtualRaw = max(0, encVirtualRaw - 16);    // -2 MIDI CC per detent
        publishState(btnStableState ? 0x01 : 0x00, static_cast<uint16_t>(encVirtualRaw));
        Serial.print(F("[ENC] CCW -> CC="));
        Serial.println(encVirtualRaw >> 3);
    }

    btnShiftReg = static_cast<uint8_t>((btnShiftReg << 1) | (digitalRead(pins::PIN_ENC_SW) ? 1 : 0));
    if (btnShiftReg == 0x00 && !btnStableState) {
        btnStableState = true;
        publishState(0x01, static_cast<uint16_t>(encVirtualRaw));
        Serial.println(F("[ENC SW] Pressed"));
    } else if (btnShiftReg == 0xFF && btnStableState) {
        btnStableState = false;
        publishState(0x00, static_cast<uint16_t>(encVirtualRaw));
        Serial.println(F("[ENC SW] Released"));
    }

#elif MODULE_TYPE_SELECT == 0x02
    // Follower 3: Slide Potentiometer (A0 -> ev[2..3] 10-bit raw 0..1023)
    static uint8_t potDivider = 0;
    if (++potDivider < 10) return; // Sample at 100 Hz
    potDivider = 0;

    int16_t raw = analogRead(pins::PIN_POT_INPUT);
    if (abs(raw - lastPotRaw) >= 6) {
        lastPotRaw = raw;
        publishState(0x00, static_cast<uint16_t>(raw));
        Serial.print(F("[POT] CC="));
        Serial.println(raw >> 3);
    }
#endif
}

void setup() {
    Serial.begin(115200);
    pinMode(pins::PIN_STATUS_LED, OUTPUT);
    digitalWrite(pins::PIN_STATUS_LED, LOW);
    setAlert(false);

#if MODULE_TYPE_SELECT == 0x01
    pinMode(pins::PIN_BTN_INPUT, INPUT_PULLUP);
#elif MODULE_TYPE_SELECT == 0x03
    pinMode(pins::PIN_ENC_CLK, INPUT_PULLUP);
    pinMode(pins::PIN_ENC_DT,  INPUT_PULLUP);
    pinMode(pins::PIN_ENC_SW,  INPUT_PULLUP);
    encPrevAB = static_cast<uint8_t>(
        ((digitalRead(pins::PIN_ENC_CLK) ? 1 : 0) << 1) |
         (digitalRead(pins::PIN_ENC_DT)  ? 1 : 0)
    );
#elif MODULE_TYPE_SELECT == 0x02
    pinMode(pins::PIN_POT_INPUT, INPUT);
#endif

    // Stagger cold-boot so all 3 modules join 0x30 one at a time (0ms, 500ms, 1000ms)
    delay((MODULE_TYPE_SELECT - 1) * 500);

    initI2C(lb::BOOT_ADDR);

    // 2 quick blinks on D13 = firmware alive
    for (uint8_t i = 0; i < 2; ++i) {
        digitalWrite(pins::PIN_STATUS_LED, HIGH);
        delay(80);
        digitalWrite(pins::PIN_STATUS_LED, LOW);
        delay(80);
    }

    Serial.print(F("LatchBeat Follower Ready | Type=0x"));
    Serial.print(MODULE_TYPE_SELECT, HEX);
    Serial.print(F(" | I2C Addr=0x"));
    Serial.println(currentAddr, HEX);
}

void loop() {
    if (pendingReinit) {
        noInterrupts();
        uint8_t nextAddr = pendingNewAddr;
        pendingReinit = false;
        interrupts();

        Wire.end();
        initI2C(nextAddr);

        Serial.print(F("[BUS] Address updated -> 0x"));
        Serial.println(currentAddr, HEX);
    }

    if (evtReadDone) {
        evtReadDone = false;
        setAlert(false);
        digitalWrite(pins::PIN_STATUS_LED, LOW);
    }

    uint32_t now = millis();
    if (now - lastScanMs >= 1) {
        lastScanMs = now;
        scanInputs();
    }
}
