/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#pragma once

#include <stddef.h>
#include <stdint.h>

/* Read-only CMD DB v1 layout, also used by PongAdrenoPower.c. Keep the
 * modem lookup independent of the GPU-only requirements and HFI tables. */
struct ThorModemRail {
    uint32_t address;
    int corner, highest;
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

static int thorCmdCorner(const uint8_t *p, size_t bytes, uint16_t nominal, int &highest)
{
    highest = -1;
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
        highest = static_cast<int>(index);
        if (corner < 0 && level >= nominal) {
            corner = static_cast<int>(index);
        }
    }
    return corner;
}

struct ThorCmdTable { size_t start, end, aux; unsigned slave; };
struct ThorCmdDirectory {
    ThorCmdTable tables[8];
    unsigned count;
};
static constexpr size_t kThorCmdEntryBytes = 24;

static bool thorCmdDirectory(const uint8_t *db, size_t bytes, ThorCmdDirectory &directory)
{
    constexpr size_t payload = 144, rowBytes = 16;
    if (!db || bytes != kThorCmdDbBytes || !thorCmdLe32(db) || thorCmdLe32(db + 4) != 0x0c0330db) {
        return false;
    }
    directory.count = 0;
    for (auto &table : directory.tables) {
        const uint8_t *row = db + 8 + rowBytes * directory.count;
        const unsigned slave = thorCmdLe16(row);
        if (!slave) {
            break;
        }
        const size_t start = payload + thorCmdLe16(row + 2);
        const size_t size = kThorCmdEntryBytes * thorCmdLe16(row + 6);
        const size_t aux = payload + thorCmdLe16(row + 4);
        if (start > bytes || size > bytes - start || aux > bytes) {
            return false;
        }
        table = {start, start + size, aux, slave};
        ++directory.count;
    }
    return true;
}

struct ThorCmdRailSpec {
    char name[8];
    uint16_t level;
    bool allowAbsentCorner;
};
template <size_t N>
static ThorModemCmdStatus thorCmdReadRails(const uint8_t *db, size_t bytes,
        const ThorCmdRailSpec (&specs)[N], ThorModemRail (&rails)[N])
{
    ThorCmdDirectory directory{};
    if (!thorCmdDirectory(db, bytes, directory)) {
        return kThorCmdInvalid;
    }
    const auto &tables = directory.tables;
    const unsigned count = directory.count;
    static_assert(N > 0 && N < 32, "rail mask size");
    unsigned seen = 0;
    for (unsigned index = 0; index < count; ++index) {
        const auto &table = tables[index];
        for (size_t offset = table.start; offset < table.end; offset += kThorCmdEntryBytes) {
            const uint8_t *entry = db + offset;
            for (unsigned rail = 0; rail < N; ++rail) {
                if (memcmp(entry, specs[rail].name, sizeof(specs[rail].name))) {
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
                int highest = -1;
                const int corner = thorCmdCorner(db + start, size, specs[rail].level, highest);
                if (!specs[rail].allowAbsentCorner && corner < 0) {
                    return kThorCmdCornerMissing;
                }
                rails[rail] = {address, corner, highest};
                seen |= 1U << rail;
            }
        }
    }
    if (seen != (1U << N) - 1) return kThorCmdMissing;
    for (unsigned i = 0; i < N; ++i)
        for (unsigned j = 0; j < i; ++j)
            if (rails[i].address == rails[j].address) return kThorCmdDuplicate;
    return kThorCmdOk;
}

static ThorModemCmdStatus thorModemCmdDbRead(const uint8_t *db, size_t bytes, ThorModemCmdDb &out)
{
    // Cape's proxy domains request level 384. XO on is level 128.
    const ThorCmdRailSpec spec[] = {{"cx.lvl", 384, false}, {"mss.lvl", 384, false}, {"xo.lvl", 128, true}};
    ThorModemRail rails[3]{};
    const auto status = thorCmdReadRails(db, bytes, spec, rails);
    if (status == kThorCmdOk) out = {thorCmdLe32(db), rails[0], rails[1], rails[2]};
    return status;
}

// HLOS voter paths in the Thor live FDT and Qualcomm waipio.c. Both paths end
// at EBI. The four bridge/source BCMs are unique to crypto_ddr.
static constexpr char kThorModemBcmNames[][8] = {"ACV", "MC0", "CE0", "SN3", "SN0", "SH0"};
static constexpr unsigned kThorRprocDdrMask = 0x03, kThorCryptoDdrMask = 0x3f;
struct ThorModemBcm {
    uint32_t address, unit;
    uint16_t width;
    uint8_t vcd;
};
struct ThorModemBcmPaths {
    ThorModemBcm resources[6];
    unsigned present;
};

static ThorModemCmdStatus thorModemReadBcmPaths(const uint8_t *db, size_t bytes, ThorModemBcmPaths &out)
{
    ThorCmdDirectory directory{};
    out = {};
    if (!thorCmdDirectory(db, bytes, directory) || thorCmdLe32(db) != 1) {
        return kThorCmdInvalid;
    }
    ThorModemBcmPaths found{};
    for (unsigned t = 0; t < directory.count; ++t) {
        const auto &table = directory.tables[t];
        for (size_t pos = table.start; pos < table.end; pos += kThorCmdEntryBytes) {
            const auto *entry = db + pos;
            for (unsigned i = 0; i < sizeof(found.resources) / sizeof(found.resources[0]); ++i) {
                if (memcmp(entry, kThorModemBcmNames[i], sizeof(kThorModemBcmNames[i]))) continue;
                const unsigned bit = 1u << i;
                if (found.present & bit) return kThorCmdDuplicate;
                const uint32_t address = thorCmdLe32(entry + 16);
                const size_t length = thorCmdLe16(entry + 20);
                const size_t start = table.aux + thorCmdLe16(entry + 22);
                // cmd-db BCM slave id 5, auxiliary layout from struct bcm_db.
                if (table.slave != 5 || ((address >> 16) & 7) != 5 ||
                    length < 8 || start > bytes || length > bytes - start) return kThorCmdInvalid;
                for (unsigned k = 0; k < directory.count; ++k) {
                    const auto &header = directory.tables[k];
                    if (start < header.end && header.start < start + length) return kThorCmdInvalid;
                }
                for (const auto &other : found.resources) {
                    if (other.address == address) return kThorCmdDuplicate;
                }
                const auto *aux = db + start;
                const uint32_t unit = thorCmdLe32(aux);
                const uint16_t width = thorCmdLe16(aux + 4);
                // Match qcom_icc_bcm_init on stock, including zero divisors.
                found.resources[i] = {address, unit ? unit : 1u,
                                      static_cast<uint16_t>(width ? width : 1u), aux[6]};
                found.present |= bit;
            }
        }
    }
    out = found;
    return found.present == kThorCryptoDdrMask ? kThorCmdOk : kThorCmdMissing;
}
