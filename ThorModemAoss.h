// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "QcomQmp.h"

/* Same shared RAM descriptor and AP send bounds as PoNG QcomQmp.c. A
 * stable snapshot describes the link; a channel owner still has to
 * establish and serialize the handshake before sending any messages. */
constexpr uint32_t kThorAossRamBytes = 0x400;
constexpr uint32_t kThorAossUp = 0x0000ffff;
struct ThorAossSnapshot {
    uint32_t words[15];
};

struct ThorAossStatus {
    const char *state;
    uint32_t version;
    uint32_t box;
    uint32_t boxBytes;
    uint32_t aopUp;
    uint32_t appsUp;
};

static ThorAossStatus thorAossStatus(const ThorAossSnapshot &first, const ThorAossSnapshot &second)
{
    for (unsigned i = 0; i < 15; ++i) {
        if (first.words[i] != second.words[i]) {
            return {"unstable", 0, 0, 0, 0, 0};
        }
    }

    const auto *r = second.words;
    ThorAossStatus info{"bad-magic", r[1], r[14], r[13], 0, 0};
    if (r[0] != 0x4d41494c) {
        return info;
    }
    if (info.version != 1) {
        info.state = "bad-version";
        return info;
    }
    if ((info.box & 3u) || info.box < sizeof(ThorAossSnapshot) ||
        info.box > kThorAossRamBytes || info.boxBytes > kThorAossRamBytes - info.box ||
        info.boxBytes < QCOM_QMP_MESSAGE + sizeof(uint32_t)) {
        info.state = "bad-ap-box";
        return info;
    }

    // Each mask contains link, link ACK, channel and channel ACK, in that order.
    for (unsigned i = 0; i < 4; ++i) {
        info.aopUp |= uint32_t(r[3 + i] == kThorAossUp) << i;
        info.appsUp |= uint32_t(r[9 + i] == kThorAossUp) << i;
    }
    // qcom_qmp_step adopts an existing channel with these five UP signals.
    info.state = info.appsUp == 0xf && (info.aopUp & 4) ? "open-observed" :
        (info.aopUp || info.appsUp) ? "handshake-pending" : "inactive";
    return info;
}
