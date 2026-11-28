// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
#include "ShengBattmgr.h"

namespace ThorGauge {
enum Field : unsigned { Present, Capacity, Status, UsbOnline, FieldCount };
struct Property { uint32_t opcode, id; };
constexpr Property fields[FieldCount] = {
    {SHENG_BATTMGR_OP_BATTERY_GET, 2}, {SHENG_BATTMGR_OP_BATTERY_GET, 4},
    {SHENG_BATTMGR_OP_BATTERY_GET, 0}, {SHENG_BATTMGR_OP_USB_GET, 0},
};
inline uint32_t read32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
struct Cycle {
    unsigned cursor = 0;
    bool sent = false;
    uint32_t valid = 0, values[FieldCount] = {};
    void request(uint32_t (&p)[6]) const {
        p[0] = SHENG_BATTMGR_OWNER;
        p[1] = SHENG_BATTMGR_TYPE_REQUEST;
        p[2] = fields[cursor].opcode;
        p[3] = 0; // battery 0
        p[4] = fields[cursor].id;
        p[5] = 0;
    }
    bool answer(const uint8_t *p, unsigned n) {
        if (!sent || cursor >= FieldCount || n != 24 || read32(p) != SHENG_BATTMGR_OWNER ||
            read32(p+4) != SHENG_BATTMGR_TYPE_REQUEST || read32(p+8) != fields[cursor].opcode ||
            read32(p+12) != fields[cursor].id) return false;
        const uint32_t value = read32(p+16);
        const uint32_t limit[FieldCount] = {1, 10000, 4, 1};
        if (!read32(p+20) && value <= limit[cursor]) {
            values[cursor] = value;
            valid |= 1u << cursor;
        }
        ++cursor;
        sent = false;
        return true;
    }
    bool retireOptional(unsigned &disabled) {
        if (cursor < Status || cursor >= FieldCount) return false;
        disabled |= 1u << cursor;
        ++cursor;
        sent = false;
        return true;
    }
    void skipDisabled(unsigned disabled) {
        while (cursor < FieldCount && (disabled & (1u << cursor))) ++cursor;
    }
    bool has(Field f) const { return (valid & (1u << f)) != 0; }
    bool measured() const { return has(Present) && values[Present] == 1 && has(Capacity); }
    unsigned percent() const { return (values[Capacity] + 50) / 100; }
};
// Require a new peer VERSION at the start of an otherwise unowned AP transport.
// Resuming firmware-owned AP FIFO indices would steal another client's channel.
inline bool initialVersion(const uint32_t (&d)[4], uint32_t txBytes, uint32_t rxBytes, uint32_t header) {
    return txBytes == 0x4000 && rxBytes == 0x4000 && !d[0] && !d[1] && !d[2] &&
        d[3] >= 8 && d[3] < rxBytes && !(d[3] & 7) && header == (1u << 16);
}
}
