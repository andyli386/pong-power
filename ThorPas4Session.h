// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "QcomScm.h"

namespace ThorPas4 {
constexpr uint32_t WaitService = 0x24, Ack = 1, Resume = 2, GetContext = 3;
struct Args { uint32_t function, types; uint64_t a, b, c; };
struct Result { int64_t status; uint64_t value, token, flags, a6; };

static inline Args waitCommand(uint32_t op, uint32_t token)
{
    return {qcom_scm_fn(WaitService, op), op == GetContext ? 0U : 1U, token, 0, 0};
}

// PAS AUTH_AND_RESET takes the peripheral id as its only value argument.
// Keep this constructor beside the other mutating session commands so the
// caller cannot accidentally reuse the INIT_IMAGE argument layout.
static inline Args authAndReset(uint32_t peripheral)
{
    return {qcom_scm_fn(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET),
            qcom_scm_args(1, QCOM_SCM_VAL, 0, 0), peripheral, 0, 0};
}

// One PAS4 worker, independently draining IRQ records. Keep an early wake
// until its matching queue is consumed. Firmware context IDs are opaque.
struct WakeQueues {
    struct Slot { uint32_t id, permits; };
    Slot slots[16]{};
    bool signal(uint32_t id, uint32_t flags)
    {
        if (flags != 1 && flags != 2) return false;
        Slot *free = nullptr;
        for (auto &s : slots) {
            if (s.permits && s.id == id) {
                if (flags == 2) s.permits = UINT32_MAX;
                else if (s.permits != UINT32_MAX && s.permits < UINT32_MAX - 1) ++s.permits;
                return true;
            }
            if (!s.permits && !free) free = &s;
        }
        if (!free) return false;
        *free = {id, flags == 2 ? UINT32_MAX : 1U};
        return true;
    }
    bool take(uint32_t id)
    {
        for (auto &s : slots) {
            if (s.permits && s.id == id) {
                if (s.permits != UINT32_MAX) --s.permits;
                return true;
            }
        }
        return false;
    }
};

// Called with the event lock held. Sleep atomically releases and reacquires
// that lock. Sleep can mark failed after its deadline; a timeout never
// consumes a token or grants a wake.
template<class Sleep> static bool waitForWake(WakeQueues &queues, uint32_t id, const bool &failed, Sleep sleep)
{
    bool timedOut = false;
    while (!failed && !queues.take(id))
        timedOut = sleep(timedOut) || timedOut;
    return !failed;
}

// The Qualcomm A6 quirk restores the original argument registers except x0
// and the firmware-supplied x6. Never replay the initial mutating command.
template<class Call>
static Result uninterrupted(Args a, Call call)
{
    uint64_t a6 = 0;
    for (unsigned n = 0; ; ++n) {
        Result r = call(a, a6);
        if (r.status != QCOM_SCM_INTERRUPTED) return r;
        if (n == 1023) return {-2006, r.value, r.token, r.flags, r.a6};
        a.function = QCOM_SCM_INTERRUPTED;
        a6 = r.a6;
    }
}

// A WAITQ wake grants its queue only after the matching ACK returns success.
// EBUSY retries the exact pending SMCCC operation; a live token never causes
// a fresh PAS_INIT_IMAGE. The WAITQ/EBUSY paths run outside the SCM gate.
template<class Invoke, class Wait, class Signal, class Backoff>
static Result transact(Args a, Invoke invoke, Wait wait, Signal signal, Backoff backoff)
{
    bool ackPending = false;
    uint32_t ackQueue = 0, ackFlags = 0;
    unsigned busy = 0;
    for (;;) {
        Result r = invoke(a);
        if (r.status == QCOM_SCM_V2_EBUSY && busy < 20) {
            ++busy;
            backoff();
            continue;
        }
        if (r.status != QCOM_SCM_WAITQ_SLEEP && r.status != QCOM_SCM_WAITQ_WAKE) {
            if (!r.status && ackPending && !signal(ackQueue, ackFlags))
                return {-2001, r.value, r.token, r.flags, 0};
            return r;
        }
        busy = 0;
        if (r.value > UINT32_MAX || r.token > UINT32_MAX) return {-2002,r.value,r.token,r.flags,0};
        ackPending = r.status == QCOM_SCM_WAITQ_WAKE;
        if (ackPending) {
            if (r.flags != 1 && r.flags != 2) return {-2003,r.value,r.token,r.flags,0};
            ackQueue = uint32_t(r.value);
            ackFlags = uint32_t(r.flags);
        } else if (!wait(uint32_t(r.value))) {
            return {-2004,r.value,r.token,r.flags,0};
        }
        a = waitCommand(ackPending ? Ack : Resume, uint32_t(r.token));
    }
}

enum class Stage { InitRejected, MemoryRejected, LoadFailed, SegmentsLoaded };
template<class Command, class Load>
static Stage stageImage(uint64_t metadata, uint64_t base, uint64_t bytes, Command command, Load load)
{
    const uint32_t init = QCOM_SCM_PAS_INIT_IMAGE, setup = QCOM_SCM_PAS_MEM_SETUP;
    if (!command(init, {qcom_scm_fn(QCOM_SCM_SVC_PIL, init),
            qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), 4, metadata, 0}))
        return Stage::InitRejected;
    if (!command(setup, {qcom_scm_fn(QCOM_SCM_SVC_PIL, setup),
            qcom_scm_args(3, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL), 4, base, bytes}))
        return Stage::MemoryRejected;
    return load() ? Stage::SegmentsLoaded : Stage::LoadFailed;
}
}
