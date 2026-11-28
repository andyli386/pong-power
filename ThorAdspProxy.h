// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
// All accesses under the DRV2 power lock. A new AP request replaces the
// captured HLOS baseline only after its own, appropriately clamped write ACK.
struct ThorAdspProxy {
    struct Rail {uint32_t addr{},minimum{},limit{},other{},effective{};bool held{};};
    Rail rail[2]{};
    bool raised() const {
        for (const auto &r:rail) if (r.held && r.effective!=r.other) return true;
        return false;
    }
    template<class Read,class Write> bool acquire(Read read,Write write) {
        for (auto &r:rail)
            if (r.held || !r.addr || !r.minimum || r.minimum>r.limit || r.limit>15 ||
                !read(r.addr,r.other) || r.other>r.limit) return false;
        for (auto &r:rail) {
            r.effective=r.other<r.minimum?r.minimum:r.other;
            r.held=true; // A failed acknowledgement may still have reached the remote.
            if (r.effective!=r.other && !write(r.addr,r.effective)) return false;
        }
        return true;
    }
    template<class Send> bool client(uint32_t addr,uint32_t value,Send send) {
        for (auto &r:rail) {
            if (!r.held || r.addr!=addr) continue;
            if (value>r.limit) return false;
            const uint32_t level=value<r.minimum?r.minimum:value;
            if (!send(level)) return false;
            r.other=value;r.effective=level;return true;
        }
        return send(value);
    }
    template<class Read,class Write> bool release(Read read,Write write) {
        bool ok=true;
        for (unsigned i=2;i;--i) {
            auto &r=rail[i-1];
            if (!r.held) continue;
            uint32_t live=0;
            if (!read(r.addr,live) ||
                (live!=r.other && (live!=r.effective || !write(r.addr,r.other))) ||
                !read(r.addr,live) || live!=r.other) {ok=false;continue;}
            r.held=false;
        }
        return ok;
    }
};
