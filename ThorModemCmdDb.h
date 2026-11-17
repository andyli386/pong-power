/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#pragma once

#include <stddef.h>
#include <stdint.h>

/* Read-only CMD DB v1 layout, also used by PongAdrenoPower.c. Keep the
 * modem lookup independent of the GPU-only requirements and HFI tables. */
struct ThorModemRail {
    uint32_t address;
    int corner;
};
struct ThorModemCmdDb {
    uint32_t version;
    ThorModemRail cx, mss, xo;
};
enum ThorModemCmdStatus {
    kThorCmdOk,
    kThorCmdInvalid,
    kThorCmdDuplicate,
    kThorCmdMissing,
    kThorCmdCornerMissing,
};
static constexpr size_t kThorCmdDbBytes = 0x20000;

static uint16_t thorCmdLe16(const uint8_t *p)
{
    return uint16_t(p[0]) | uint16_t(uint16_t(p[1]) << 8);
}

static uint32_t thorCmdLe32(const uint8_t *p)
{
    return uint32_t(thorCmdLe16(p)) | (uint32_t(thorCmdLe16(p + 2)) << 16);
}

static int thorCmdCorner(const uint8_t *p, size_t bytes)
{
    constexpr uint16_t nominal = 0x180;  // Thor's validated CX/MSS DT request
    if (!bytes || (bytes & 1) || bytes > 512 || thorCmdLe16(p)) {
        return -1;
    }
    uint16_t previous = 0;
    int corner = -1;
    bool padding = false;
    for (size_t index = 1; index < bytes / 2; ++index) {
        const uint16_t level = thorCmdLe16(p + 2 * index);
        if (!level) {
            padding = true;
            continue;
        }
        if (padding || level < previous) {
            return -1;
        }
        previous = level;
        if (corner < 0 && level >= nominal) {
            corner = static_cast<int>(index);
        }
    }
    return corner;
}

static ThorModemCmdStatus thorModemCmdDbRead(const uint8_t *db, size_t bytes, ThorModemCmdDb &out)
{
    constexpr size_t payload = 144, rowBytes = 16, entryBytes = 24;
    const uint8_t names[][8] = {{'c','x','.','l','v','l'}, {'m','s','s','.','l','v','l'}, {'x','o','.','l','v','l'}};
    if (!db || bytes != kThorCmdDbBytes || !thorCmdLe32(db) || thorCmdLe32(db + 4) != 0x0c0330db) {
        return kThorCmdInvalid;
    }
    struct Table { size_t start, end, aux; unsigned slave; } tables[8]{};
    unsigned count = 0;
    for (; count < sizeof(tables) / sizeof(tables[0]); ++count) {
        const uint8_t *row = db + 8 + rowBytes * count;
        const unsigned slave = thorCmdLe16(row);
        if (!slave) {
            break;
        }
        const size_t start = payload + thorCmdLe16(row + 2);
        const size_t size = entryBytes * thorCmdLe16(row + 6);
        const size_t aux = payload + thorCmdLe16(row + 4);
        if (start > bytes || size > bytes - start || aux > bytes) {
            return kThorCmdInvalid;
        }
        tables[count] = {start, start + size, aux, slave};
    }

    ThorModemRail rails[3]{};
    unsigned seen = 0;
    for (unsigned index = 0; index < count; ++index) {
        const auto &table = tables[index];
        for (size_t offset = table.start; offset < table.end; offset += entryBytes) {
            const uint8_t *entry = db + offset;
            for (unsigned rail = 0; rail < sizeof(rails) / sizeof(rails[0]); ++rail) {
                if (memcmp(entry, names[rail], sizeof(names[rail]))) {
                    continue;
                }
                if (seen & (1U << rail)) {
                    return kThorCmdDuplicate;
                }
                const uint32_t address = thorCmdLe32(entry + 16);
                const size_t size = thorCmdLe16(entry + 20);
                const size_t start = table.aux + thorCmdLe16(entry + 22);
                if (!address || (address & 3) || table.slave != 3 || ((address >> 16) & 7) != table.slave ||
                    start > bytes || size > bytes - start) {
                    return kThorCmdInvalid;
                }
                for (unsigned other = 0; size && other < count; ++other) {
                    if (start < tables[other].end && tables[other].start < start + size) {
                        return kThorCmdInvalid;
                    }
                }
                const int corner = rail < 2 ? thorCmdCorner(db + start, size) : -1;
                if (rail < 2 && corner < 0) {
                    return kThorCmdCornerMissing;
                }
                rails[rail] = {address, corner};
                seen |= 1U << rail;
            }
        }
    }
    if (seen != 7) {
        return kThorCmdMissing;
    }
    if (rails[0].address == rails[1].address || rails[0].address == rails[2].address ||
        rails[1].address == rails[2].address) {
        return kThorCmdDuplicate;
    }
    out = {thorCmdLe32(db), rails[0], rails[1], rails[2]};
    return kThorCmdOk;
}
