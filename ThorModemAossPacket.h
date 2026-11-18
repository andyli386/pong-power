// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "ThorModemAoss.h"

template <typename Read>
static bool thorAossMailboxOpen(Read read)
{
    ThorAossSnapshot a{}, b{};
    for (unsigned i = 0; i < 15; ++i) a.words[i] = read(i);
    for (unsigned i = 0; i < 15; ++i) b.words[i] = read(i);
    const auto status = thorAossStatus(a, b);
    return status.aopUp == 0xf && status.appsUp == 0xf && status.box == 0x128 && status.boxBytes == 0x2d8;
}

// Publish the complete padded packet before the length and the doorbell. A
// timeout keeps its length intact so a second sender cannot steal ownership.
template <unsigned Bytes, typename Read, typename Write, typename Kick, typename Wait>
static const char *thorAossSend(const char (&packet)[Bytes], Read read, Write write,
                                Kick kick, Wait wait, bool &published)
{
    static_assert(Bytes && !(Bytes % 4) && Bytes <= 0x2d8 - 4, "mailbox bounds");
    published = false;
    constexpr unsigned box = 0x128 / 4;
    if (!thorAossMailboxOpen(read)) return "channel-unavailable";
    if (read(box)) return "mailbox-busy";
    for (unsigned offset = 0; offset < Bytes; offset += 4) {
        uint32_t word = 0;
        for (unsigned i = 0; i < 4; ++i)
            word |= static_cast<uint32_t>(static_cast<uint8_t>(packet[offset + i])) << (i * 8);
        write(box + 1 + offset / 4, word);
    }
    write(box, Bytes);
    published = true;
    const uint32_t readback = read(box);
    if (readback != Bytes && readback != 0) return "publication-changed";
    kick();
    // A zero already present at readback cannot independently establish that
    // the peer retired this publication. Do not retry an ambiguous request.
    if (!readback) return "cleared-before-doorbell";
    do {
        if (!thorAossMailboxOpen(read)) return "channel-changed";
        const uint32_t length = read(box);
        if (!length) return nullptr;
        if (length != Bytes) return "mailbox-changed";
    } while (wait());
    return "ack-timeout";
}

// Linux soc_sleep_stats uses a 36-byte aligned packet, while the Cape
// remoteproc driver sends the full 64-byte zero-padded qmp_name=modem packet.
static constexpr char kThorDdrPacket[36] = "{class: ddr, res: drvs_ddr_votes}";
static constexpr char kThorModemOnPacket[64] = "{class: image, res: load_state, name: modem, val: on}";

enum ThorAossPrerequisite : unsigned {
    kThorMssMetadata = 1,
    kThorMssChannel = 2,
};

// The verified firmware and channel/SMEM preflight complete on independent
// workers. Only the transition that supplies the last prerequisite can send.
static bool thorModemMayRequest(unsigned &state, ThorAossPrerequisite event)
{
    const unsigned previous = __atomic_fetch_or(&state, unsigned(event), __ATOMIC_ACQ_REL);
    return previous != (kThorMssMetadata | kThorMssChannel) &&
           (previous | unsigned(event)) == (kThorMssMetadata | kThorMssChannel);
}
