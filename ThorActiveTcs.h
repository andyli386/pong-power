// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

// Thor APSS DRV2. The vendor FDT allocates 3 ACTIVE, 2 SLEEP, 2 WAKE,
// and 1 FAST_PATH in this order. powerLock serializes every Thor AP sender.
struct ThorActiveTcs {
    static constexpr unsigned irqEnable = 0xd00, irqStatus = 0xd04, irqClear = 0xd08;
    static constexpr unsigned mode = 1u << 16, trigger = 1u << 24;
    static constexpr unsigned completed = (1u << 16) | (1u << 8);
    static constexpr unsigned base(unsigned id) { return 0xd00 + id * 0x2a0; }
    uint32_t version = 0, caps = 0, irqMask = 0, pending = 0;
    unsigned idleMask = 0, enabledMask = 0, armedMask = 0;
    bool retained = false;
    // An ADSP command can leave an entry here. Do not reuse its slot or
    // resource after an ambiguous result. GPU/board votes retain ACTIVE0.
    uint32_t pendingArc[3]{};
    int selected = -1;

    template<class Io>
    const char *vote(Io &io, uint32_t address, uint32_t value)
    {
        return transfer(io,address,value,nullptr);
    }

    template<class Io>
    const char *transfer(Io &io, uint32_t address, uint32_t value, uint32_t *response, bool adspWrite = false)
    {
        const bool scoped = response || adspWrite;
        selected = -1;
        if (retained) return "prior-transaction-retained";
        caps = io.read(0xc);
        const unsigned commands = (caps >> 27) & 31;
        version = io.read(0);
        const unsigned major = (version >> 16) & 255;
        if (major == 0 || major >= 3 || ((caps >> 12) & 63) < 8 || !commands || commands > 16)
            return "layout-unverified";

        if (address && (pendingArc[1] == address || pendingArc[2] == address))
            return "prior-arc-address-quarantined";
        pending = io.read(irqStatus);
        irqMask = io.read(irqEnable);
        idleMask = enabledMask = armedMask = 0;
        for (unsigned id = 0; id < 3; ++id) {
            const unsigned b = base(id);
            const unsigned enabled = io.read(b + 0x1c);
            const unsigned ctl = io.read(b + 0x14);
            const bool idle = io.read(b + 0x18) != 0;
            if (idle) idleMask |= 1u << id;
            if (enabled) enabledMask |= 1u << id;
            if (ctl & ~mode) armedMask |= 1u << id;
            if (enabled >> commands || (!idle && !enabled && !pendingArc[id])) return "active-state-unverified";
            for (unsigned i = 0; i < commands; ++i) {
                if ((enabled & (1u << i)) && io.read(b + 0x34 + 20 * i) == address)
                    return "active-address-in-use";
            }
            if (selected < 0 && !pendingArc[id] && (!scoped || id != 0) && idle && !enabled && !(pending & (1u << id)) && !(ctl & ~mode))
                selected = int(id);
        }
        if (selected < 0) return "no-empty-active-slot";
        const unsigned b = base(unsigned(selected)), bit = 1u << selected;
        const unsigned ctl = io.read(b + 0x14);
        if ((ctl & ~mode) || !io.read(b + 0x18) || io.read(b + 0x1c) || (io.read(irqStatus) & bit))
            return "active-slot-changed";
        const unsigned oldWait = io.read(b + 0x10);
        const bool irqWasEnabled = (io.read(irqEnable) & bit) != 0;
        // ADSP uses distinct cmd-db resources. A scoped failure retains its
        // slot and target, including any unconfirmed change to that rail.
        // Legacy writes keep their original sender-wide uncertain state.
        if (scoped) pendingArc[selected] = address;
        else retained = true;
        unsigned arcDelays = 0;
        auto pause = [&]() {
            if (scoped && arcDelays++ >= 200) return false;
            io.delay();
            return true;
        };
        auto sync = [&](unsigned reg, unsigned data) {
            io.write(reg, data);
            for (unsigned n = 0; n < 1000; ++n) {
                if (io.read(reg) == data) return true;
                if (!pause()) break;
            }
            return false;
        };
        if (irqWasEnabled) {
            io.write(irqEnable, io.read(irqEnable) & ~bit);
            if (io.read(irqEnable) & bit) return "irq-mask-unconfirmed";
        }
        if (!sync(b + 0x14, ctl & ~trigger) || !sync(b + 0x14, 0))
            return "disarm-unconfirmed";
        io.write(b + 0x30, response ? 0x108 : 0x10108); // length 8, response requested; only writes set bit 16
        io.write(b + 0x34, address);
        if (!response) io.write(b + 0x38, value);
        io.write(b + 0x10, 1);
        if (!sync(b + 0x1c, 1) || !sync(b + 0x14, mode)) return "arm-unconfirmed";
        io.write(b + 0x14, mode | trigger);

        bool progressed = false;
        for (unsigned n = 0; n < 10000; ++n) {
            const unsigned status = io.read(b + 0x3c);
            const bool idle = io.read(b + 0x18) != 0;
            if (!idle || (status & completed) != completed) progressed = true;
            else if ((!scoped && progressed) || (io.read(irqStatus) & bit)) {
                // An ARC baseline must come from this read's IRQ and completed
                // command. Capture slot zero before retiring it, and publish
                // nothing to the caller until retirement also succeeds.
                const uint32_t word = response ? io.read(b + 0x40) : 0;
                if (!sync(b + 0x14, mode) || !sync(b + 0x14, 0) || !sync(b + 0x1c, 0))
                    return "retirement-unconfirmed";
                io.write(irqClear, bit);
                if ((io.read(irqStatus) & bit) || !sync(b + 0x10, oldWait) || !sync(b + 0x14, ctl))
                    return "retirement-unconfirmed";
                if (irqWasEnabled) {
                    io.write(irqEnable, io.read(irqEnable) | bit);
                    if (!(io.read(irqEnable) & bit)) return "irq-restore-unconfirmed";
                }
                if (scoped) pendingArc[selected] = 0;
                else retained = false;
                if (response) *response = word;
                return nullptr;
            }
            if (!pause()) break;
        }
        return "response-timeout-retained";
    }
};
