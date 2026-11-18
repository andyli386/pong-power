// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "ThorModemAoss.h"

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

template <typename Read>
static bool thorDdrQmpOpen(Read read)
{
    ThorAossSnapshot a{}, b{};
    for (unsigned i = 0; i < 15; ++i) a.words[i] = read(i);
    for (unsigned i = 0; i < 15; ++i) b.words[i] = read(i);
    const auto status = thorAossStatus(a, b);
    return status.aopUp == 0xf && status.appsUp == 0xf && status.box == 0x128 && status.boxBytes == 0x2d8;
}

// Sole AP payload sender on Thor in this profile, following the stock
// soc_sleep_stats rounded size and qmp_send publish/readback/doorbell order.
// A timeout leaves the AP mailbox intact until the peer consumes it.
template <typename Read, typename Write, typename Kick, typename Wait>
static const char *thorDdrRequest(Read read, Write write, Kick kick, Wait wait)
{
    constexpr char message[] = "{class: ddr, res: drvs_ddr_votes}";
    constexpr unsigned size = ((sizeof(message) - 1) + 3u) & ~3u;
    static_assert(size == 36, "Cape DDR query packet size");
    constexpr unsigned box = 0x128 / 4;
    if (!thorDdrQmpOpen(read)) return "channel-unavailable";
    if (read(box)) return "mailbox-busy";
    for (unsigned offset = 0; offset < size; offset += 4) {
        uint32_t word = 0;
        for (unsigned i = 0; i < 4 && offset + i < sizeof(message) - 1; ++i)
            word |= static_cast<uint32_t>(message[offset + i]) << (i * 8);
        write(box + 1 + offset / 4, word);
    }
    write(box, size);
    const uint32_t readback = read(box);
    if (readback != size && readback != 0) return "publication-changed";
    kick();
    do {
        if (!thorDdrQmpOpen(read)) return "channel-changed";
        const uint32_t length = read(box);
        if (!length) return nullptr;
        if (length != size) return "mailbox-changed";
    } while (wait());
    return "ack-timeout";
}
