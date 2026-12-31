#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Timemore's official open protocol documents the manufacturer-data
// broadcast type (01 whitelist / 02 general) and device type
// (01 = DOT TES017), but it does not publish the Bluetooth SIG
// company identifier that prefixes manufacturer data.
// Captured from the user's real DOT on 2026-12-28 (v5.23 log):
// addr tail 2771, rssi about -21, name='', mfg=ffff0101, with FFF0.
// So the company id is 0xFFFF (little-endian ff ff), broadcast 01,
// device 01. (v5.22 matched only the 01/01 type bytes and repeatedly
// connected to a Midea device, mfg=a8060101..., no FFF0 service.)
#define TIMEMORE_COMPANY_ID 0xFFFF

// True only for a verified Timemore manufacturer-data payload:
// company id (little-endian) + broadcast type + DOT device type.
static inline bool dot_adv_mfg_verified(const uint8_t *m, size_t len,
                                        uint16_t company_id)
{
    if (!m || company_id == 0 || len < 4) return false;
    uint16_t id = (uint16_t)(m[0] | ((uint16_t)m[1] << 8));
    return id == company_id &&
           (m[2] == 0x01 || m[2] == 0x02) && m[3] == 0x01;
}

// Diagnostic only: the type bytes look like a DOT, but the company
// id is unverified, so this must not trigger an auto-connect.
static inline bool dot_adv_mfg_type_bytes(const uint8_t *m, size_t len)
{
    if (!m) return false;
    if (len >= 4 && (m[2] == 0x01 || m[2] == 0x02) && m[3] == 0x01)
        return true;
    // Some vendors omit the company id; log that shape too so a real
    // DOT capture can settle the layout.
    if (len >= 2 && (m[0] == 0x01 || m[0] == 0x02) && m[1] == 0x01)
        return true;
    return false;
}
