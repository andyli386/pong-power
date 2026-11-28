// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace ThorWifiPcie {
// SM8475 GCC register offsets. The Thor DT "collapse-vote" is an AP-specific
// syscon. The stock GDSC driver writes that vote instead of touching GDSCR.
constexpr unsigned domain = 0x7b004;
constexpr unsigned collapseVote = 0x62128;
constexpr unsigned gateVote = 0x62008;
constexpr uint32_t busMask = (1U << 0) | (1U << 1) | (1U << 2) | (1U << 5);
constexpr uint32_t powerOn = 1U << 31;
constexpr uint32_t clockOff = 1U << 31;

struct Result {
    const char *state;
    uint32_t initialDomain, enabledDomain, initialCollapse, initialGates;
    uint32_t ownedGates, runningGates, finalCollapse, finalGates;
    bool ownsPower, restored;
};

template<class IO, class WhileClocked>
Result exerciseHostBus(IO &io, bool parentReady, WhileClocked whileClocked)
{
    Result r{};
    r.initialDomain = io.read(domain);
    r.initialCollapse = io.read(collapseVote);
    r.initialGates = io.read(gateVote);
    r.state = "parent-unavailable";
    if (!parentReady) return r;
    // Respect hardware-controlled domains and an AP owner whose vote existed
    // before us. 0xffffffff from an inaccessible bus must never be used for RMW.
    if (r.initialDomain == UINT32_MAX || r.initialCollapse == UINT32_MAX ||
        r.initialGates == UINT32_MAX || (r.initialDomain & 6U)) {
        r.state = "invalid-handoff";
        return r;
    }
    if (!(r.initialCollapse & 1U) && !(r.initialDomain & powerOn)) {
        r.state = "existing-vote-off";
        return r;
    }
    r.ownsPower = (r.initialCollapse & 1U) != 0;
    if (r.ownsPower) io.write(collapseVote, r.initialCollapse & ~1U);
    io.delay(1);
    r.state = "domain-timeout";
    if (!(io.read(collapseVote) & 1U)) {
        // Same 500 us GDSC status bound as Thor's live regulator node.
        for (unsigned i=0; i<500; ++i) {
            r.enabledDomain = io.read(domain);
            if (r.enabledDomain == UINT32_MAX || (r.enabledDomain & powerOn)) break;
            io.delay(1);
        }
        if (r.enabledDomain != UINT32_MAX && (r.enabledDomain & powerOn)) {
            io.delay(2); // memory power-up settling before enabling the branches
            const uint32_t current=io.read(gateVote);
            r.state = "gate-handoff-changed";
            if (current != UINT32_MAX && (current & busMask) == (r.initialGates & busMask)) {
                r.ownedGates = busMask & ~current;
                if (r.ownedGates) io.write(gateVote, current | r.ownedGates);
                r.state = "gate-vote-failed";
                const uint32_t voted = io.read(gateVote);
                if (voted != UINT32_MAX && (voted & busMask) == busMask) {
                    // Master/slave/configuration AHB and Q2A. PIPE is clocked by
                    // the PHY, which this stage does not configure or release.
                    const struct { unsigned off; uint32_t bit; } gates[] = {
                        {0x7b020,1U}, {0x7b028,2U}, {0x7b030,4U}, {0x7b01c,32U}
                    };
                    r.state = "clock-timeout";
                    for (unsigned i=0; i<200; ++i) {
                        r.runningGates=0;
                        for (const auto &g:gates)
                            if (!(io.read(g.off) & clockOff)) r.runningGates |= g.bit;
                        if (r.runningGates == busMask) {
                            r.state = "bus-clocked";
                            if (!whileClocked()) {
                                // A child clock could still be enabled. Keep its supply.
                                r.state = "child-restore-failed";
                                r.finalGates = io.read(gateVote);
                                r.finalCollapse = io.read(collapseVote);
                                return r;
                            }
                            break;
                        }
                        io.delay(1);
                    }
                }
            }
        }
    } else r.state = "domain-vote-failed";
    uint32_t current = io.read(gateVote);
    if (r.ownedGates && current != UINT32_MAX)
        io.write(gateVote, current & ~r.ownedGates);
    r.finalGates = io.read(gateVote);
    // Never cut power from a remaining bus vote after a failed rollback.
    const bool gatesRestored = r.finalGates != UINT32_MAX &&
        (r.finalGates & busMask) == (r.initialGates & busMask);
    if (r.ownsPower && gatesRestored) {
        io.delay(1);
        current = io.read(collapseVote);
        if (current != UINT32_MAX) io.write(collapseVote, current | 1U);
        io.delay(100); // qcom,no-status-check-on-disable
    }
    r.finalCollapse = io.read(collapseVote);
    r.restored = gatesRestored && r.finalCollapse != UINT32_MAX &&
        ((r.finalCollapse ^ r.initialCollapse) & 1U) == 0;
    return r;
}
template<class IO>
Result exerciseHostBus(IO &io, bool parentReady)
{
    return exerciseHostBus(io, parentReady, [] { return true; });
}

// GCC_PCIE_0_CLKREF_EN (called pcie_0_ldo in the RC0 DT) is a dedicated
// clock branch. The separate RPMh XO parent must be acknowledged before use.
struct ReferenceHandoff {
    bool firmwareVerified = false, attempted = false;
    // Called under powerLock. Either the stock image or the shared parent
    // announcement can arrive first. An unknown XO vote does not enable this gate.
    bool claim(bool firmwareReady, uint32_t cx, uint32_t xo, bool stockXo)
    {
        firmwareVerified |= firmwareReady;
        if (!firmwareVerified || attempted || !cx || xo != 3 || !stockXo) return false;
        attempted = true;
        return true;
    }
};

constexpr unsigned refBranch = 0x9c004;
struct Reference {
    const char *state = "bus-unavailable";
    uint32_t before = UINT32_MAX, active = UINT32_MAX, after = UINT32_MAX;
    uint32_t auxCmd = UINT32_MAX, auxCfg = UINT32_MAX, auxBranch = UINT32_MAX;
    uint32_t coreReset = UINT32_MAX, pipeMux = UINT32_MAX;
    bool owned = false, restored = false;
};

// Thor's live RC0 requests 19.2 MHz. The GCC table provides this rate on
// BI_TCXO, with no fractional divider. Both bypass (HID 0) and HID 1 are 1:1.
// Only acquire the AP branch vote for an already configured source. Leave the
// shared RCG configuration, its other votes and external consumers intact.
constexpr unsigned auxCmd = 0x7b064, auxCfg = 0x7b068, auxCbcr = 0x7b034;
constexpr uint32_t auxVote = 1U << 3;
struct AuxClock {
    const char *state = "not-run";
    uint32_t source = UINT32_MAX, before = UINT32_MAX, active = UINT32_MAX;
    uint32_t root = UINT32_MAX, branch = UINT32_MAX, after = UINT32_MAX;
    bool owned = false, restored = false, clocked = false;
};
inline bool auxAtXoRate(uint32_t cmd, uint32_t cfg)
{
    // Reject UPDATE and dirty shadow registers while the active source is unknown.
    return cmd != UINT32_MAX && !(cmd & 0xf1U) && cfg != UINT32_MAX &&
           !(cfg & ((7U << 8) | (3U << 12))) && (cfg & 31U) <= 1;
}
template<class IO>
bool exerciseAux(IO &io, AuxClock &aux, bool railsReady)
{
    if (!railsReady) { aux.state = "rails-unconfirmed"; return true; }
    const uint32_t cmd = io.read(auxCmd);
    aux.source = io.read(auxCfg);
    if (!auxAtXoRate(cmd, aux.source)) { aux.state = "source-unconfirmed"; return true; }
    aux.before = io.read(gateVote);
    if (aux.before == UINT32_MAX || (aux.before & busMask) != busMask) {
        aux.state = "bus-vote-unconfirmed";
        return true;
    }
    aux.owned = !(aux.before & auxVote);
    if (aux.owned) io.write(gateVote, aux.before | auxVote);
    aux.state = "aux-timeout";
    for (unsigned i = 0; i < 200; ++i) {
        aux.active = io.read(gateVote);
        aux.root = io.read(auxCmd);
        aux.branch = io.read(auxCbcr);
        const uint32_t cfg = io.read(auxCfg);
        if (aux.active == UINT32_MAX || (aux.active & (busMask | auxVote)) != (busMask | auxVote)) {
            aux.state = "aux-vote-unconfirmed";
            break;
        }
        if (!auxAtXoRate(aux.root, cfg) || cfg != aux.source) {
            aux.state = "source-changed";
            break;
        }
        if (!(aux.branch & clockOff) && !(aux.root & clockOff)) {
            aux.clocked = true;
            aux.state = "aux-clocked";
            break;
        }
        io.delay(1);
    }
    uint32_t gates = io.read(gateVote);
    if (aux.owned && gates != UINT32_MAX && (gates & auxVote))
        io.write(gateVote, gates & ~auxVote);
    aux.after = io.read(gateVote);
    aux.restored = aux.after != UINT32_MAX && !((aux.after ^ aux.before) & auxVote);
    // BRANCH_HALT_VOTED can stay running for a foreign voter. The AP bit
    // is our ownership boundary. On ambiguous release retain our parents.
    return !aux.owned || aux.restored;
}

// The Thor PCIe host selects the external PIPE parent after GDSC power-up.
// Only repoint the dedicated mux with the branch idle.
constexpr unsigned pipeMuxReg = 0x7b060, pipeCbcr = 0x7b03c;
constexpr uint32_t pipeGate = 1U << 4, pipeSel = 3U, parkedXo = 2U;
struct PipeParent {
    const char *state = "not-run";
    uint32_t before = UINT32_MAX, active = UINT32_MAX, after = UINT32_MAX;
    uint32_t vote = UINT32_MAX, branch = UINT32_MAX;
    uint32_t endVote = UINT32_MAX, endBranch = UINT32_MAX;
    uint32_t nocVotes = UINT32_MAX, nocBranch = UINT32_MAX;
    uint32_t rateCmd = UINT32_MAX, rateCfg = UINT32_MAX, rateBranch = UINT32_MAX;
    bool attempted = false, restored = false;
};

inline bool pipeIsIdle(uint32_t vote, uint32_t cbcr)
{
    return vote != UINT32_MAX && !(vote & pipeGate) && cbcr != UINT32_MAX &&
           (cbcr & clockOff) && !(cbcr & 1U);
}

template<class IO>
bool exercisePipeParent(IO &io, PipeParent &p)
{
    p.nocVotes = io.read(0x62000);
    p.nocBranch = io.read(0x7b08c);
    p.rateCmd = io.read(0x7b048);
    p.rateCfg = io.read(0x7b04c);
    p.rateBranch = io.read(0x7b044);
    p.vote = io.read(gateVote);
    p.branch = io.read(pipeCbcr);
    p.before = io.read(pipeMuxReg);
    if (!pipeIsIdle(p.vote, p.branch)) {
        p.state = "pipe-busy-or-unknown";
        return true;
    }
    if (p.before == UINT32_MAX || (p.before & pipeSel) != parkedXo) {
        p.state = (p.before & pipeSel) == 0 ? "external-inherited" : "source-unknown";
        return true;
    }
    p.attempted = true;
    io.write(pipeMuxReg, p.before & ~pipeSel);
    p.active = io.read(pipeMuxReg);
    p.endVote = io.read(gateVote);
    p.endBranch = io.read(pipeCbcr);
    p.after = io.read(pipeMuxReg);
    if (!pipeIsIdle(p.endVote, p.endBranch)) {
        p.state = "gate-changed";
        return false; // Preserve the supplies of the unexpected PIPE consumer.
    }
    if (p.after != UINT32_MAX && (p.after & pipeSel) == 0) {
        io.write(pipeMuxReg, (p.after & ~pipeSel) | parkedXo);
        p.after = io.read(pipeMuxReg);
    }
    p.restored = p.after != UINT32_MAX && (p.after & pipeSel) == parkedXo;
    p.state = !p.restored ? "restore-unconfirmed" :
              p.active != UINT32_MAX && !(p.active & pipeSel) ? "external-selected" :
              "select-unconfirmed";
    return p.restored;
}

// Thor's live RC0 DT requests both aggregate PCIe branches and DDRSS SF TBU.
// Their vendor halt policy is BRANCH_HALT_SKIP: AP votes can be verified even
// when hardware gates an idle fabric. CLK_OFF alone cannot prove a failed vote.
constexpr unsigned fabricVote = 0x62000, aggre0Cbcr = 0x7b08c;
constexpr unsigned aggre1Cbcr = 0x9d098, tbuCbcr = 0x9d094;
constexpr uint32_t fabricMask = (1U << 12) | (1U << 11) | (1U << 19);
struct Fabric {
    const char *state = "not-run";
    uint32_t before = UINT32_MAX, active = UINT32_MAX, after = UINT32_MAX;
    uint32_t aggre0 = UINT32_MAX, aggre1 = UINT32_MAX, tbu = UINT32_MAX;
    uint32_t owned = 0;
    bool restored = false;
};

// Caller owns powerLock. The Thor GPU's votes in the same register are
// merged from a fresh read under that same lock.
template<class IO>
bool exerciseFabric(IO &io, Fabric &f)
{
    f.before = io.read(fabricVote);
    if (f.before == UINT32_MAX) {
        f.state = "vote-unavailable";
        return true;
    }
    f.owned = fabricMask & ~f.before;
    if (f.owned) io.write(fabricVote, f.before | f.owned);
    f.active = io.read(fabricVote);
    if (f.active != UINT32_MAX && (f.active & fabricMask) == fabricMask) {
        io.delay(10);
        f.aggre0 = io.read(aggre0Cbcr);
        f.aggre1 = io.read(aggre1Cbcr);
        f.tbu = io.read(tbuCbcr);
        f.state = "fabric-voted";
    } else {
        f.state = "vote-unconfirmed";
    }
    const uint32_t current = io.read(fabricVote);
    if (f.owned && current != UINT32_MAX && (current & f.owned))
        io.write(fabricVote, current & ~f.owned);
    f.after = io.read(fabricVote);
    f.restored = f.after != UINT32_MAX && !((f.after ^ f.before) & fabricMask);
    if (f.owned && !f.restored) {
        f.state = "restore-unconfirmed";
        return false;
    }
    return true;
}

template<class IO, class WhileReferenced>
bool exerciseReference(IO &io, Reference &r, WhileReferenced whileReferenced)
{
    r.auxCmd = io.read(0x7b064);
    r.auxCfg = io.read(0x7b068);
    r.auxBranch = io.read(0x7b034);
    r.coreReset = io.read(0x7b000);
    r.pipeMux = io.read(0x7b060);
    r.before = io.read(refBranch);
    if (r.before == UINT32_MAX) {
        r.state = "ref-unreadable";
        return true;
    }
    r.owned = !(r.before & 1U);
    if (r.owned) io.write(refBranch, r.before | 1U);
    r.state = "ref-timeout";
    for (unsigned i = 0; i < 200; ++i) {
        r.active = io.read(refBranch);
        if (r.active == UINT32_MAX || !(r.active & 1U)) {
            r.state = "ref-vote-unconfirmed";
            break;
        }
        if (!(r.active & clockOff)) {
            r.state = "ref-clocked";
            if (!whileReferenced()) {
                r.after = io.read(refBranch);
                return false;
            }
            break;
        }
        io.delay(1);
    }
    if (!r.owned) {
        // We did not acquire the inherited gate and must never release it.
        r.after = io.read(refBranch);
        r.restored = r.after != UINT32_MAX && (r.after & 1U);
        return true;
    }
    uint32_t current = io.read(refBranch);
    if (current != UINT32_MAX && (current & 1U)) io.write(refBranch, current & ~1U);
    for (unsigned i = 0; i < 200; ++i) {
        r.after = io.read(refBranch);
        if (r.after != UINT32_MAX && !((r.after ^ r.before) & (clockOff | 1U))) {
            r.restored = true;
            return true;
        }
        io.delay(1);
    }
    return false;
}
template<class IO>
bool exerciseReference(IO &io, Reference &r)
{
    return exerciseReference(io, r, [] { return true; });
}
} // namespace ThorWifiPcie
