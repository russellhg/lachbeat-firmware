#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace lb {

constexpr uint8_t BOOT_ADDR       = 0x30; // Default hot-plug discovery address
constexpr uint8_t SESSION_FIRST   = 0x10; // First dynamic session address
constexpr uint8_t SESSION_LAST    = 0x27; // Last dynamic session address
constexpr uint8_t MAX_MODULES     = SESSION_LAST - SESSION_FIRST + 1;

constexpr uint8_t MAGIC           = 0x4C; // 'L' for LatchBeat
constexpr uint8_t PROTO_VERSION   = 0x01;
constexpr size_t  UID_LEN         = 8;
constexpr size_t  BOOT_FRAME_LEN  = 12;   // [MAGIC, ver, type, uid[8], crc8]
constexpr size_t  EVENTS_LEN      = 4;    // [seq, btn_mask, raw_hi, raw_lo]

// Commands (written to BOOT_ADDR 0x30)
constexpr uint8_t CMD_BACKOFF     = 0x01;
constexpr uint8_t CMD_ASSIGN      = 0x02; // [CMD_ASSIGN, uid[8], new_addr, crc8]

// Registers (written/read on assigned session address)
constexpr uint8_t REG_IDENT       = 0x00; // Returns 12-byte BOOT_FRAME
constexpr uint8_t REG_EVENTS      = 0x10; // Returns 4-byte [seq, btn_mask, raw_hi, raw_lo]
constexpr uint8_t REG_UNASSIGN    = 0x7E; // Returns module to BOOT_ADDR (0x30)

// Module Types
constexpr uint8_t TYPE_DEMO_BUTTON = 0x01; // Follower 1: Button (D3)
constexpr uint8_t TYPE_DEMO_POT    = 0x02; // Follower 3: Slide Pot (A0)
constexpr uint8_t TYPE_ENCODER     = 0x03; // Follower 2: KY-040 Encoder (D4, D5, D6)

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

inline bool uidEqual(const uint8_t* a, const uint8_t* b) {
    return memcmp(a, b, UID_LEN) == 0;
}

} // namespace lb
