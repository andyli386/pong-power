// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "ThorModemCmdDb.h"

// This board's three ACTIVE ARC votes share one APSS DRV. powerLock protects
// both TCS4 MMIO and the values below, including GPU writes before preflight.
struct ThorModemArc {
    struct Vote {
        uint32_t address;
        uint32_t ack;
        // Combined boot-lifetime minimum. The legacy API has no owner
        // token that could release another consumer's inherited vote.
        uint32_t retainedFloor;
        bool known;
    };
    Vote votes[3] = {{0x30000, 0, 0, false}, {0x30060, 0, 0, false},
                     {0x300b0, 0, 0, false}};

    Vote *find(uint32_t address) {
        for (auto &v : votes) if (v.address == address) return &v;
        return nullptr;
    }

    template <class Write>
    bool legacy(uint32_t address, uint32_t value, Write write) {
        Vote *v = find(address);
        if (!v) return write(address, value);
        const uint32_t effective = value < v->retainedFloor ? v->retainedFloor : value;
        const bool ok = write(address, effective);
        v->known = ok;
        if (ok) v->ack = effective;
        return ok;
    }

    struct Result {
        const char *state;
        unsigned inherited, sent, acknowledged;
        uint32_t level[3];
    };

    // Admission is checked for every rail before publishing any floor.
    // Never lower a firmware-inherited vote of unknown value. The highest
    // legal index in the runtime AUX table is the only safe initial request
    // in that case; fail closed if another board has further performance levels.
    template <class Write>
    Result acquire(const ThorModemCmdDb &db, Write write) {
        Result r{"invalid-cmd-db", 0, 0, 0, {}};
        const ThorModemRail rails[] = {db.cx, db.mss, db.xo};
        if (db.version != 1 || db.xo.corner != 3) return r;
        for (unsigned i = 0; i < 3; ++i) {
            const auto &rail = rails[i];
            const auto &vote = votes[i];
            if (rail.address != vote.address || rail.corner <= 0 ||
                rail.highest < rail.corner || rail.highest > 15 ||
                (vote.known && vote.ack > unsigned(rail.highest))) return r;
            if (!vote.known && rail.corner != rail.highest) {
                r.state = "baseline-unknown";
                return r;
            }
            r.level[i] = unsigned(rail.corner);
            if (vote.known && vote.ack >= r.level[i]) {
                r.inherited |= 1u << i;
                r.level[i] = vote.ack;
            }
        }
        for (unsigned i = 0; i < 3; ++i) {
            Vote &v = votes[i];
            v.retainedFloor = r.level[i];
            if (!(r.inherited & (1u << i))) {
                r.sent |= 1u << i;
                if (!legacy(v.address, v.retainedFloor, write)) {
                    // An ambiguous late completion is possible; keep this
                    // startup floor as well as earlier acknowledged votes.
                    r.state = "vote-failed";
                    return r;
                }
            }
            r.acknowledged |= 1u << i;
        }
        r.state = "held";
        return r;
    }
};
