// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "ThorModemAoss.h"

constexpr unsigned kThorAossAopChannelAck = 6;
constexpr unsigned kThorAossApChannel = 11;
constexpr unsigned kThorAossApChannelAck = 12;

struct ThorAossChannelResult {
    const char *state;
    uint32_t apChannel;
    uint32_t apAck;
    bool freshAck = false;
};

static bool thorAossClosed(uint32_t state)
{
    return state == 0 || state == 0xffff0000;
}

// AP channel and peer acknowledgement are the only fields that may change.
static bool thorAossSameChannel(const ThorAossSnapshot &initial, const ThorAossSnapshot &next)
{
    for (unsigned i = 0; i < sizeof(initial.words) / sizeof(initial.words[0]); ++i) {
        if (i != kThorAossApChannel && i != kThorAossApChannelAck &&
            next.words[i] != initial.words[i]) {
            return false;
        }
    }
    return true;
}

template <typename Read, typename Write, typename Kick, typename Wait>
static ThorAossChannelResult thorAossOpenChannel(Read read, Write write, Kick kick, Wait wait)
{
    ThorAossSnapshot initial{};
    if (!read(initial)) {
        return {"unstable", 0, 0};
    }
    const auto status = thorAossStatus(initial, initial);
    const uint32_t originalChannel = initial.words[kThorAossApChannel];
    const uint32_t originalAck = initial.words[kThorAossApChannelAck];
    if (status.version != 1 || status.box != 0x128 || status.boxBytes != 0x2d8 ||
        status.aopUp != 0xf) {
        return {"descriptor-not-admitted", originalChannel, originalAck};
    }
    if (status.appsUp == 0xf) {
        return {"existing-open", originalChannel, originalAck};
    }
    if (status.appsUp != 0x3 || !thorAossClosed(originalChannel) ||
        !thorAossClosed(originalAck)) {
        return {"state-not-admitted", originalChannel, originalAck};
    }

    // Complete the already-acknowledged link using the vendor channel order.
    // The AP owns D_MCORE_CH and D_UCORE_CH_ACK. The AOP owns D_MCORE_CH_ACK.
    write(kThorAossApChannel, kThorAossUp);
    kick();
    ThorAossSnapshot current{};
    bool acknowledgedAop = false;
    do {
        if (!read(current)) {
            continue;
        }
        const uint32_t channel = current.words[kThorAossApChannel];
        const uint32_t ack = current.words[kThorAossApChannelAck];
        if (!thorAossSameChannel(initial, current) || channel != kThorAossUp ||
            (ack != kThorAossUp && !thorAossClosed(ack))) {
            return {"peer-state-changed", channel, ack};
        }
        if (!acknowledgedAop) {
            write(kThorAossAopChannelAck, kThorAossUp);
            kick();
            acknowledgedAop = true;
        }
        if (ack == kThorAossUp) {
            return {"open-acked", channel, ack, true};
        }
    } while (wait());

    // Verify ownership and identity again before undoing our sole changed
    // word. Never reset the inherited AP link or write the AOP's ACK.
    if (!read(current) || !thorAossSameChannel(initial, current) ||
        current.words[kThorAossApChannel] != kThorAossUp) {
        return {"rollback-not-admitted", current.words[kThorAossApChannel],
            current.words[kThorAossApChannelAck]};
    }
    const uint32_t ack = current.words[kThorAossApChannelAck];
    if (ack == kThorAossUp) {
        return {acknowledgedAop ? "open-acked-at-deadline" : "peer-ack-unadopted", kThorAossUp, ack, acknowledgedAop};
    }
    if (!thorAossClosed(ack)) {
        return {"rollback-not-admitted", kThorAossUp, ack};
    }
    write(kThorAossApChannel, originalChannel);
    kick();
    ThorAossSnapshot rolledBack{};
    if (!read(rolledBack) || !thorAossSameChannel(initial, rolledBack) ||
        rolledBack.words[kThorAossApChannel] != originalChannel ||
        !thorAossClosed(rolledBack.words[kThorAossApChannelAck])) {
        return {"rollback-unverified", rolledBack.words[kThorAossApChannel],
            rolledBack.words[kThorAossApChannelAck]};
    }
    return {"timeout-rolled-back", rolledBack.words[kThorAossApChannel],
        rolledBack.words[kThorAossApChannelAck]};
}
