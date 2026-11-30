#pragma once
#include <stdint.h>
#include <stddef.h>

namespace lb_bus {

constexpr uint8_t BOOT_ADDR        = 0x30; // Default hot-plug discovery address
constexpr uint8_t SESSION_ADDR_MIN = 0x10; // First dynamic session address
constexpr uint8_t SESSION_ADDR_MAX = 0x27; // Last dynamic session address
constexpr uint8_t PROTO_VERSION    = 0x01;

// Register Map
constexpr uint8_t REG_IDENT        = 0x00; // Read 12 bytes: [ver, type, uid[8], caps, crc8]
constexpr uint8_t REG_EVENTS       = 0x10; // Read 6 bytes:  [count, evt_type, ctrl_id, val_hi, val_lo, crc8]
constexpr uint8_t REG_ASSIGN_ADDR  = 0x20; // Write 2 bytes: [new_addr, crc8]
constexpr uint8_t REG_UNASSIGN     = 0x7E; // Write 1 byte:  [0x00] -> return to BOOT_ADDR

// Module Types
constexpr uint8_t TYPE_DEMO_BUTTON = 0x01; // Follower 1: Button (D3)
constexpr uint8_t TYPE_DEMO_POT    = 0x02; // Follower 3: Potentiometer (A0)
constexpr uint8_t TYPE_ENCODER     = 0x03; // Follower 2: KY-040 Encoder (D4, D5, D6)

// Event Types
constexpr uint8_t EVT_NONE         = 0x00;
constexpr uint8_t EVT_BTN_PRESS    = 0x01; // val_lo = 1 (pressed) or 0 (released)
constexpr uint8_t EVT_POT_CC       = 0x02; // val_lo = 0..127 (7-bit MIDI CC)
constexpr uint8_t EVT_ENC_DELTA    = 0x03; // val_lo = int8_t (+1 CW / -1 CCW)
constexpr uint8_t EVT_ENC_SWITCH   = 0x04; // val_lo = 1 (pressed) or 0 (released)

constexpr size_t IDENT_PACKET_LEN  = 12;
constexpr size_t EVENT_PACKET_LEN  = 6;

// CRC-8 / SMBUS (Poly 0x07, Init 0x00)
inline uint8_t crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                               : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

} // namespace lb_bus
