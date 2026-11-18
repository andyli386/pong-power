// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "ThorModemAossPacket.h"

// Cape soc_sleep_stats config reads the relative DDR table pointer at 0x1c.
// Both stock mappings were observed in Recovery on physical page 0x0c3f0000.
constexpr unsigned kThorDdrPageBase = 0x0c3f0000, kThorDdrPageBytes = 4096, kThorDdrDrivers = 18;
constexpr uint32_t kThorDdrAbsent = 0xdeaddead, kThorDdrInvalid = 0xffffdead;
struct ThorDdrVotes {
    unsigned offset, modes;
    uint32_t rows[kThorDdrDrivers];
};

template <typename Read>
static const char *thorDdrVotes(Read read, ThorDdrVotes &out)
{
    const uint32_t pointer = read(0x1c / 4);
    // The stock driver forms this address with base OR pointer. Accept either
    // a relative offset or an address that resolves into the same mapped page.
    const uint32_t address = kThorDdrPageBase | pointer;
    if (address - kThorDdrPageBase >= kThorDdrPageBytes) return "offset-unavailable";
    const uint32_t offset = address - kThorDdrPageBase;
    constexpr unsigned header = 8, rowBytes = 16, resultBytes = 4 * kThorDdrDrivers;
    if (offset < 0x20 || (offset & 3) || offset > kThorDdrPageBytes - header - resultBytes)
        return "offset-unavailable";
    const unsigned word = offset / 4;
    if (read(word) != 0xa1157a75) return "bad-stats-magic";
    const uint32_t modes = read(word + 1);
    if (!modes || modes > 20 || modes * rowBytes > kThorDdrPageBytes - offset - header - resultBytes)
        return "bad-stats-count";
    const unsigned first = word + (header + modes * rowBytes) / 4;
    ThorDdrVotes sample{offset, modes, {}};
    for (unsigned i = 0; i < kThorDdrDrivers; ++i) sample.rows[i] = read(first + i);
    for (unsigned i = 0; i < kThorDdrDrivers; ++i)
        if (sample.rows[i] != read(first + i)) return "unstable-votes";
    if (read(0x1c / 4) != pointer || read(word) != 0xa1157a75 || read(word + 1) != modes)
        return "stats-layout-changed";
    out = sample;
    return nullptr;
}
