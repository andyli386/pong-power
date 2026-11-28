// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "ThorModemCmdDb.h"

// Thor cape PAS requests (average=0, peak=UINT_MAX) on crypto_ddr while
// loading and rproc_ddr during start. These are the modem contribution only:
// an APSS active-set writer must also retain votes belonging to other clients.
struct ThorIccCommand {
    uint32_t address, data;
    uint8_t resource, vcd;
};

struct ThorIccPlan {
    ThorIccCommand commands[6];
    unsigned count;
    unsigned commitSlots;
};

static uint64_t thorIccDiv(uint64_t value, uint32_t divisor)
{
    // Downstream bcm_div rounds small nonzero demands up to one.
    return value && value < divisor ? 1 : value / divisor;
}

static bool thorIccPlan(const ThorModemBcmPaths &paths, unsigned pathMask, ThorIccPlan &result)
{
    result = {};
    if ((pathMask != kThorCryptoDdrMask && pathMask != kThorRprocDdrMask) ||
        (paths.present & pathMask) != pathMask) return false;

    // waipio HLOS BCM nodes: ebi (ACV,MC0), qxm_crypto, qnm_aggre2_noc,
    // qns_gemnoc_sf and qns_llcc. For a peak vote only buswidth is used.
    constexpr uint16_t busWidth[] = {4, 4, 8, 16, 16, 16};
    constexpr uint32_t valid = 1u << 29, commit = 1u << 30;
    ThorIccPlan plan{};
    for (unsigned i = 0; i < sizeof(busWidth) / sizeof(busWidth[0]); ++i) {
        if (!(pathMask & (1u << i))) continue;
        const auto &bcm = paths.resources[i];
        if (!bcm.unit || !bcm.width || (bcm.address & 3) ||
            ((bcm.address >> 16) & 7) != 5) return false;
        for (unsigned j = 0; j < plan.count; ++j) {
            if (plan.commands[j].address == bcm.address) return false;
        }
        uint64_t peak = thorIccDiv(uint64_t(UINT32_MAX) * bcm.width, busWidth[i]);
        peak = thorIccDiv(peak * 1000u, bcm.unit);
        const uint32_t y = (i == 0) ? 8 : static_cast<uint32_t>(peak > 0x3fff ? 0x3fff : peak);
        // Keep identical VCDs together. The atomic commit belongs only to
        // the final command of each domain, including the two SN resources.
        unsigned slot = plan.count;
        while (slot && plan.commands[slot - 1].vcd > bcm.vcd) {
            plan.commands[slot] = plan.commands[slot - 1];
            --slot;
        }
        plan.commands[slot] = {bcm.address, valid | y, static_cast<uint8_t>(i), bcm.vcd};
        ++plan.count;
    }
    for (unsigned i = 0; i < plan.count; ++i) {
        if (i + 1 == plan.count || plan.commands[i].vcd != plan.commands[i + 1].vcd) {
            plan.commands[i].data |= commit;
            plan.commitSlots |= 1u << i;
        }
    }
    result = plan;
    return true;
}
