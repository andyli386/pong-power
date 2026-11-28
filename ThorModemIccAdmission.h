// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include <string.h>
#include "ThorModemIcc.h"

// Diagnostic inventory only. CMD DB describes resources; DDR statistics and
// reusable TCS command slots are not inherited per-BCM/APSS-voter votes. This
// version has no trusted baseline provider or owner-handoff importer, and no
// operation here can acquire ICC ownership or permit AUTH_AND_RESET.
enum class ThorIccDescriptionState : uint32_t { Unavailable, Rejected, Incomplete, Complete };
enum class ThorIccDdrSampleState : uint32_t { NotObserved, Unavailable, Rejected, Stable };

enum ThorIccDiagnosticSource : uint32_t {
    kThorIccCmdDbDescription = 1u << 0,
    kThorIccDdrStatistics = 1u << 1,
    kThorIccTcsCommandSlots = 1u << 2, // No TCS read is added by this diagnostic.
};
enum ThorIccAdmissionBlocker : uint32_t {
    kThorIccDescriptionUnavailable = 1u << 0,
    kThorIccDescriptionRejected = 1u << 1,
    kThorIccPlansIncomplete = 1u << 2,
    kThorIccBaselineProviderMissing = 1u << 3,
    kThorIccBaselineSetsIncomplete = 1u << 4,
    kThorIccInheritedVoterUnverified = 1u << 5,
    kThorIccOwnerHandoffMissing = 1u << 6,
    kThorIccDiagnosticLockUnavailable = 1u << 7,
    kThorIccDdrSampleRejected = 1u << 8,
    kThorIccDescriptionIncomplete = 1u << 9,
};

// Fixed-size copy made under powerLock before logging. The topology fields are
// expectations from this board, not an observed inherited-voter identity.
struct ThorIccAdmissionSnapshot {
    uint32_t schemaVersion = 1;
    uint32_t diagnosticSources = 0;
    uint32_t cmdDbVersion = 0;
    uint32_t cmdDbStatus = kThorCmdInvalid;
    ThorIccDescriptionState description = ThorIccDescriptionState::Unavailable;
    ThorIccDdrSampleState ddrSample = ThorIccDdrSampleState::NotObserved;
    uint32_t requiredResources = kThorCryptoDdrMask;
    uint32_t describedResources = 0;
    uint32_t requiredPlans = 3; // bit 0: rproc_ddr, bit 1: crypto_ddr
    uint32_t validatedPlans = 0;
    uint32_t requiredSets = 7; // bit 0: active, bit 1: wake, bit 2: sleep
    uint32_t baselineResources[3] = {};
    uint32_t ownerResources = 0;
    uint32_t expectedHlosVoter = 0;
    uint32_t expectedApssDrv = 2;
    uint32_t inheritedVoter = UINT32_MAX;
    uint64_t baselineEpoch = 0;
    uint32_t baselineSources = 0;
    uint32_t blockers = 0;
    bool diagnosticOnly = true;
    bool authAllowed = false;
};
static_assert(sizeof(ThorIccAdmissionSnapshot) <= 128, "Keep the diagnostic snapshot bounded");

class ThorIccAdmissionDiagnostics {
    uint32_t sources_ = 0, version_ = 0, status_ = kThorCmdInvalid;
    uint32_t resources_ = 0, plans_ = 0;
    ThorIccDescriptionState description_ = ThorIccDescriptionState::Unavailable;
    ThorIccDdrSampleState ddr_ = ThorIccDdrSampleState::NotObserved;

public:
    // A new read replaces the prior description; partial reads never combine.
    void clearDescriptions()
    {
        sources_ &= ~kThorIccCmdDbDescription;
        version_ = resources_ = plans_ = 0;
        status_ = kThorCmdInvalid;
        description_ = ThorIccDescriptionState::Unavailable;
    }

    void observeDescriptions(uint32_t version, ThorModemCmdStatus status, const ThorModemBcmPaths &paths)
    {
        clearDescriptions();
        sources_ |= kThorIccCmdDbDescription;
        version_ = version;
        status_ = status;
        resources_ = paths.present;
        description_ = ThorIccDescriptionState::Rejected;
        if (version != 1 || (status != kThorCmdOk && status != kThorCmdMissing) ||
            (paths.present & ~kThorCryptoDdrMask)) return;

        ThorIccPlan plan{};
        if (thorIccPlan(paths, kThorRprocDdrMask, plan)) plans_ |= 1;
        if (thorIccPlan(paths, kThorCryptoDdrMask, plan)) plans_ |= 2;
        description_ = status == kThorCmdOk && resources_ == kThorCryptoDdrMask && plans_ == 3 ?
            ThorIccDescriptionState::Complete : ThorIccDescriptionState::Incomplete;
    }

    // Stability is only a property of the diagnostic DDR sample. No sample
    // state changes baseline coverage, inherited voter, epoch, or ownership.
    void observeDdrSample(ThorIccDdrSampleState state)
    {
        sources_ |= kThorIccDdrStatistics;
        switch (state) {
        case ThorIccDdrSampleState::Unavailable:
        case ThorIccDdrSampleState::Rejected:
        case ThorIccDdrSampleState::Stable:
            ddr_ = state;
            break;
        default:
            ddr_ = ThorIccDdrSampleState::Rejected;
            break;
        }
    }

    ThorIccAdmissionSnapshot snapshot() const
    {
        ThorIccAdmissionSnapshot r{};
        r.diagnosticSources = sources_;
        r.cmdDbVersion = version_;
        r.cmdDbStatus = status_;
        r.description = description_;
        r.ddrSample = ddr_;
        r.describedResources = resources_;
        r.validatedPlans = plans_;
        r.blockers = kThorIccBaselineProviderMissing | kThorIccBaselineSetsIncomplete |
            kThorIccInheritedVoterUnverified | kThorIccOwnerHandoffMissing;
        if (description_ == ThorIccDescriptionState::Unavailable) r.blockers |= kThorIccDescriptionUnavailable;
        if (description_ == ThorIccDescriptionState::Rejected) r.blockers |= kThorIccDescriptionRejected;
        if (description_ == ThorIccDescriptionState::Incomplete) r.blockers |= kThorIccDescriptionIncomplete;
        if (plans_ != r.requiredPlans) r.blockers |= kThorIccPlansIncomplete;
        if (ddr_ == ThorIccDdrSampleState::Rejected) r.blockers |= kThorIccDdrSampleRejected;
        // The zero coverage/epoch, unknown inherited voter, and authAllowed=false
        // defaults are deliberate. A future provider needs a separate reviewed
        // protocol implementation; a diagnostic sample is never that provider.
        return r;
    }
};

static const char *thorIccDescriptionStateName(ThorIccDescriptionState state)
{
    switch (state) {
    case ThorIccDescriptionState::Unavailable: return "unavailable";
    case ThorIccDescriptionState::Rejected: return "rejected";
    case ThorIccDescriptionState::Incomplete: return "incomplete";
    case ThorIccDescriptionState::Complete: return "complete";
    }
    return "invalid";
}

static const char *thorIccDdrSampleStateName(ThorIccDdrSampleState state)
{
    switch (state) {
    case ThorIccDdrSampleState::NotObserved: return "not-observed";
    case ThorIccDdrSampleState::Unavailable: return "unavailable";
    case ThorIccDdrSampleState::Rejected: return "rejected";
    case ThorIccDdrSampleState::Stable: return "stable-diagnostic-only";
    }
    return "invalid";
}
