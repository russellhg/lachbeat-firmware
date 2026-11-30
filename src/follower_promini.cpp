#include <Arduino.h>
#include <Wire.h>
#include "lb_bus.h"
#include "pin_map.h"

// Default to Button (0x01) if built with base [env:follower_promini];
// overridden automatically by [env:follower_button], [env:follower_pot],
// and [env:follower_encoder] in platformio.ini.
#ifndef MODULE_TYPE_SELECT
  #define MODULE_TYPE_SELECT 0x01
#endif

#if (MODULE_TYPE_SELECT != 0x01) && (MODULE_TYPE_SELECT != 0x02) && (MODULE_TYPE_SELECT != 0x03)
  #error "Invalid MODULE_TYPE_SELECT: use 0x01 (Button), 0x02 (Pot), or 0x03 (Encoder)"
#endif

#define MODULE_UID_SERIAL static_cast<uint8_t>(MODULE_TYPE_SELECT)

static uint8_t currentAddr            = lb_bus::BOOT_ADDR;
static volatile uint8_t pendingReg    = lb_bus::REG_IDENT;
static volatile uint8_t pendingNewAddr = 0;
static volatile bool    pendingReinit = false;

static volatile uint8_t evtCount      = 0;
static volatile uint8_t evtType       = lb_bus::EVT_NONE;
static volatile uint8_t evtCtrlId     = 0;
static volatile uint8_t evtValHi      = 0;
static volatile uint8_t evtValLo      = 0;
static volatile bool    evtConsumed   = false;

static uint8_t  btnShiftReg    = 0xFF;
static bool     btnStableState = false;
static uint8_t  swShiftReg     = 0xFF;
static bool     swStableState  = false;
static uint8_t  encPrevAB      = 0x03;
static int8_t   encAccum       = 0;
static uint8_t  lastPotCC      = 255;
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

static void queueEvent(uint8_t type, uint8_t ctrlId, uint8_t valHi, uint8_t valLo) {
    noInterrupts();
    evtType   = type;
    evtCtrlId = ctrlId;
    evtValHi  = valHi;
    evtValLo  = valLo;
    evtCount  = 1;
    interrupts();

    setAlert(true);
    digitalWrite(pins::PIN_STATUS_LED, HIGH);
}

static void onI2CReceive(int numBytes) {
    if (numBytes < 1) return;
    uint8_t reg = static_cast<uint8_t>(Wire.read());
    pendingReg = reg;

    if (reg == lb_bus::REG_ASSIGN_ADDR && numBytes >= 3) {
        uint8_t newAddr = static_cast<uint8_t>(Wire.read());
        uint8_t rxCrc   = static_cast<uint8_t>(Wire.read());
        uint8_t buf[2]  = { reg, newAddr };
        if (lb_bus::crc8(buf, 2) == rxCrc &&
            newAddr >= lb_bus::SESSION_ADDR_MIN &&
            newAddr <= lb_bus::SESSION_ADDR_MAX) {
            pendingNewAddr = newAddr;
            pendingReinit  = true;
        }
    } else if (reg == lb_bus::REG_UNASSIGN) {
        pendingNewAddr = lb_bus::BOOT_ADDR;
        pendingReinit  = true;
    }

    while (Wire.available()) (void)Wire.read();
}

static void onI2CRequest() {
    if (pendingReg == lb_bus::REG_IDENT) {
        uint8_t pkt[lb_bus::IDENT_PACKET_LEN] = {
            lb_bus::PROTO_VERSION,
            static_cast<uint8_t>(MODULE_TYPE_SELECT),
            0x4C, 0x42, 0x56, 0x30, 0x00, 0x00, 0x01, MODULE_UID_SERIAL,
            0x01,
            0x00
        };
        pkt[lb_bus::IDENT_PACKET_LEN - 1] = lb_bus::crc8(pkt, lb_bus::IDENT_PACKET_LEN - 1);
        Wire.write(pkt, lb_bus::IDENT_PACKET_LEN);
    } else if (pendingReg == lb_bus::REG_EVENTS) {
        uint8_t pkt[lb_bus::EVENT_PACKET_LEN] = {
            evtCount, evtType, evtCtrlId, evtValHi, evtValLo, 0x00
        };
        pkt[lb_bus::EVENT_PACKET_LEN - 1] = lb_bus::crc8(pkt, lb_bus::EVENT_PACKET_LEN - 1);
        Wire.write(pkt, lb_bus::EVENT_PACKET_LEN);

        if (evtCount > 0) {
            evtCount    = 0;
            evtType     = lb_bus::EVT_NONE;
            evtConsumed = true;
        }
    } else {
        uint8_t zero = 0x00;
        Wire.write(&zero, 1);
    }
}

static void initI2C(uint8_t addr) {
    currentAddr = addr;
    Wire.begin(currentAddr);
    Wire.onReceive(onI2CReceive);
    Wire.onRequest(onI2CRequest);
}

static void scanInputs() {
#if MODULE_TYPE_SELECT == 0x01
    // Follower 1: Tactile Button (D3)
    btnShiftReg = static_cast<uint8_t>((btnShiftReg << 1) | (digitalRead(pins::PIN_BTN_INPUT) ? 1 : 0));
    if (btnShiftReg == 0x00 && !btnStableState) {
        btnStableState = true;
        queueEvent(lb_bus::EVT_BTN_PRESS, 0, 0, 1);
        Serial.println(F("[BTN] Pressed"));
    } else if (btnShiftReg == 0xFF && btnStableState) {
        btnStableState = false;
        queueEvent(lb_bus::EVT_BTN_PRESS, 0, 0, 0);
        Serial.println(F("[BTN] Released"));
    }

#elif MODULE_TYPE_SELECT == 0x03
    // Follower 2: KY-040 Rotary Encoder (D4=CLK, D5=DT, D6=SW)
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
        queueEvent(lb_bus::EVT_ENC_DELTA, 0, 0, static_cast<uint8_t>(int8_t(1)));
        Serial.println(F("[ENC] +1 (CW)"));
    } else if (encAccum <= -4) {
        encAccum = 0;
        queueEvent(lb_bus::EVT_ENC_DELTA, 0, 0, static_cast<uint8_t>(int8_t(-1)));
        Serial.println(F("[ENC] -1 (CCW)"));
    }

    swShiftReg = static_cast<uint8_t>((swShiftReg << 1) | (digitalRead(pins::PIN_ENC_SW) ? 1 : 0));
    if (swShiftReg == 0x00 && !swStableState) {
        swStableState = true;
        queueEvent(lb_bus::EVT_ENC_SWITCH, 1, 0, 1);
        Serial.println(F("[ENC SW] Pressed"));
    } else if (swShiftReg == 0xFF && swStableState) {
        swStableState = false;
        queueEvent(lb_bus::EVT_ENC_SWITCH, 1, 0, 0);
        Serial.println(F("[ENC SW] Released"));
    }

#elif MODULE_TYPE_SELECT == 0x02
    // Follower 3: Slide Potentiometer (A0)
    static uint8_t potDivider = 0;
    if (++potDivider < 10) return; // Sample at 100 Hz
    potDivider = 0;

    int16_t raw = analogRead(pins::PIN_POT_INPUT);
    if (abs(raw - lastPotRaw) >= 6) {
        uint8_t cc = static_cast<uint8_t>(raw >> 3); // 0..1023 -> 0..127
        if (cc != lastPotCC) {
            lastPotRaw = raw;
            lastPotCC  = cc;
            queueEvent(lb_bus::EVT_POT_CC, 0, 0, cc);
            Serial.print(F("[POT] CC = "));
            Serial.println(cc);
        }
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

    initI2C(lb_bus::BOOT_ADDR);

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

    if (evtConsumed) {
        evtConsumed = false;
        if (evtCount == 0) {
            setAlert(false);
            digitalWrite(pins::PIN_STATUS_LED, LOW);
        }
    }

    uint32_t now = millis();
    if (now - lastScanMs >= 1) {
        lastScanMs = now;
        scanInputs();
    }
}
