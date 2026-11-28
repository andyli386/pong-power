// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include <stdint.h>
#include <string.h>
#include "ThorActiveTcs.h"

// A staged low-power command is a future message, not a readback of
// the BCM hardware voter. This observer cannot submit or authorize votes.
struct ThorStagedBcm {
    static constexpr unsigned resources = 6;
    struct Set {
        uint32_t enabled[2] = {};
        unsigned unstable = 0, malformed = 0, seen = 0, duplicate = 0, unsupported = 0;
        uint32_t words[resources] = {};
    } sets[2]; // FDT order: TCS3/4 sleep, TCS5/6 wake.
    uint32_t version = 0, caps = 0;

    template<class Reader>
    bool collect(Reader &io, const uint32_t (&addresses)[resources])
    {
        *this = {};
        version = io.read(0);
        caps = io.read(0xc);
        // Match the v2.7 APSS DRV2 and command geometry seen on this board.
        if (version != 0x20700 || ((caps >> 12) & 63) != 8 || (caps >> 27) != 16)
            return false;
        for (unsigned r = 0; r < resources; r++) {
            if ((addresses[r] & 3) || (addresses[r] >> 16) != 5) return false;
            for (unsigned j = 0; j < r; j++) if (addresses[j] == addresses[r]) return false;
        }
        struct Command { uint32_t msg, addr, data; };
        for (unsigned id = 3; id <= 6; id++) {
            auto &s = sets[(id - 3) / 2];
            unsigned slot = (id - 3) % 2;
            unsigned base = ThorActiveTcs::base(id);
            auto mask = io.read(base + 0x1c);
            s.enabled[slot] = mask;
            if (mask >> 16) { s.malformed |= 1u << slot; continue; }
            Command first[16] = {};
            bool changed = false;
            for (unsigned pass = 0; pass < 2; pass++) {
                for (unsigned i = 0; i < 16; i++) {
                    if (!(mask & (1u << i))) continue;
                    unsigned b = base + 20 * i;
                    Command c{io.read(b + 0x30), io.read(b + 0x34), io.read(b + 0x38)};
                    if (!pass) first[i] = c;
                    else if (first[i].msg != c.msg || first[i].addr != c.addr || first[i].data != c.data)
                        changed = true;
                }
                if (io.read(base + 0x1c) != mask) { changed = true; break; }
            }
            if (changed) { s.unstable |= 1u << slot; continue; }
            for (unsigned i = 0; i < 16; i++) {
                if (!(mask & (1u << i))) continue;
                const auto &c = first[i];
                for (unsigned r = 0; r < resources; r++) {
                    if (addresses[r] != c.addr) continue;
                    const unsigned bit = 1u << r;
                    if (s.seen & bit) s.duplicate |= bit;
                    else s.words[r] = c.data;
                    s.seen |= bit;
                    if ((c.msg & ~(1u << 8)) != 0x10008 || (c.data & 0x90000000))
                        s.unsupported |= bit;
                    break;
                }
            }
        }
        return true;
    }
};
