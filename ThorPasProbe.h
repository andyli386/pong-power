// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace ThorPasProbe {
// Successful local characterization of the six resource paths is distinct
// from registering an ICC writer. Only this one-shot diagnostic can use
// Cape's absent-provider path and it requests no BCM transactions.
struct Admission {
    bool requested, methods, newOutbound, routes, railsHeld, noProvider;
    bool allowed() const { return requested && methods && newOutbound && routes && railsHeld && noProvider; }
};

enum class End { AuthUnknown, ShutdownUnknown, OffUnknown, StopBitUnconfirmed, Stopped };
template<class Ops> End run(Ops &ops)
{
    // Missing ACK or FATAL cannot invalidate ownership established by a
    // successful AUTH. Always issue one owned SHUTDOWN on that path.
    if (!ops.authenticate()) return End::AuthUnknown;
    bool ready = ops.observeReady();
    bool stopSent = ready && ops.requestStop();
    bool cleared = true;
    if (stopSent) { ops.waitStopAck(); cleared = ops.clearStop(); }
    bool shut = ops.shutdown();
    if (!shut) return End::ShutdownUnknown;
    if (!ops.loadOff()) return End::OffUnknown;
    return cleared ? End::Stopped : End::StopBitUnconfirmed;
}
}

namespace ThorPasProbe {
enum class StopResult { Confirmed, ReturnedRefusal, Unknown };

// Cape sets free_after_auth_reset, which selects 100 ms x 50 shutdown
// retries in its downstream remoteproc driver. This probe uses that policy
// only for the completed shutdown response reproduced on this board.
template<class Submit, class Delay>
bool stopOwned(Submit submit, Delay delay)
{
    constexpr unsigned retryLimit = 50;
    for (unsigned attempt = 1; attempt <= 1 + retryLimit; ++attempt) {
        const auto state = submit(attempt);
        if (state == StopResult::Confirmed) return true;
        if (state != StopResult::ReturnedRefusal || attempt == 1 + retryLimit) return false;
        delay(100);
    }
    return false;
}

inline StopResult classifyShutdown(bool direct, int64_t raw, uint64_t service)
{
    if (raw == 0 && service == 0) return StopResult::Confirmed;
    constexpr int32_t observed = -3145800; // observed PAS SHUTDOWN x0 low 32 = 0xffcfffb8.
    if (direct && !service && (raw == observed || raw == int64_t(uint32_t(observed))))
        return StopResult::ReturnedRefusal;
    return StopResult::Unknown;
}
}
