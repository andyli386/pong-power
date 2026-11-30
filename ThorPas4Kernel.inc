// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included by the Thor resource-only translation unit.
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/c++/OSData.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include "ThorPas4Session.h"
#include "ThorPasProbe.h"
#include "ThorMssVersion.h"

extern "C" IOReturn armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
using ThorPas4Write = bool (*)(void *, uint64_t, const uint8_t *, uint32_t);
extern "C" int pong_thor_modem_load_firmware(uint64_t, uint64_t, ThorPas4Write, void *) __attribute__((weak_import));

namespace {
using ThorPas4::Args;
using ThorPas4::Result;
constexpr uint64_t pasBase = 0x8bc00000ULL, pasBytes = 0x13200000;
constexpr uint32_t scmIntid = 32 + 0x3a2; // Thor live FDT: SPI 930, rising edge
IOLock *pasEvents;
ThorPas4::WakeQueues pasQueues;
thread_call_t pasIrqWork;
uint32_t pasLaunched;
bool pasQueueError;

static Result pasSmc(Args args, uint64_t a6)
{
    register uint64_t x0 __asm__("x0") = args.function, x1 __asm__("x1") = args.types;
    register uint64_t x2 __asm__("x2") = args.a, x3 __asm__("x3") = args.b;
    register uint64_t x4 __asm__("x4") = args.c, x5 __asm__("x5") = 0;
    register uint64_t x6 __asm__("x6") = a6, x7 __asm__("x7") = 0;
    __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4),
        "+r"(x5), "+r"(x6), "+r"(x7) :: "x8","x9","x10","x11","x12","x13","x14","x15","x16","x17","cc","memory");
    return {static_cast<int64_t>(x0), x1, x2, x3, x6};
}

static Result pasInvoke(Args a)
{
    // Serialize the whole A6 continuation chain. WAITQ sleeps and EBUSY
    // backoff occur in the caller after this shared gate has been released.
    if (!pong_scm_call_lock()) return {-2005,0,0,0,0};
    const auto r = ThorPas4::uninterrupted(a,pasSmc);
    pong_scm_call_unlock();
    return r;
}
static bool pasSignal(uint32_t queue, uint32_t flags)
{
    IOLockLock(pasEvents);
    const bool ok = pasQueues.signal(queue, flags);
    if (!ok) pasQueueError = true;
    IOLockWakeup(pasEvents, &pasQueues, false);
    IOLockUnlock(pasEvents);
    return ok;
}

static void pasDrain(void *, void *)
{
    // The shipping Cape kernel uses a standard SMC for GET_WQ_CTX and
    // drains more_pending in work context, outside the hardware handler.
    for (unsigned n = 0; n < 32; ++n) {
        const Args get = ThorPas4::waitCommand(ThorPas4::GetContext, 0);
        Result r = pasInvoke(get);
        for (unsigned busy = 0; r.status == QCOM_SCM_V2_EBUSY && busy < 20; ++busy) {
            IOSleep(30);
            r = pasInvoke(get);
        }
        if (r.status || r.value > UINT32_MAX || (r.token != 1 && r.token != 2) ||
            !pasSignal(uint32_t(r.value), uint32_t(r.token))) {
            IOLog("THOR PAS4 V187: GET_WQ_CTX status=%lld queue=%llu flags=%llu\n",
                  (long long)r.status,(unsigned long long)r.value,(unsigned long long)r.token);
            return;
        }
        if (!r.flags) return;
    }
    thread_call_enter(pasIrqWork);
}
static void pasIrq(void *) { thread_call_enter(pasIrqWork); }

static bool pasWait(uint32_t queue)
{
    uint64_t deadline;
    clock_interval_to_deadline(2, NSEC_PER_SEC, &deadline);
    IOLockLock(pasEvents);
    const bool ok = ThorPas4::waitForWake(pasQueues,queue,pasQueueError,[&](bool) {
        if (IOLockSleepDeadline(pasEvents, &pasQueues, deadline, THREAD_UNINT) != THREAD_TIMED_OUT)
            return false;
        // Fail safely after the recovery budget. Keep the session and any
        // late queue token owned; never resume or replay the command.
        pasQueueError = true;
        IOLockUnlock(pasEvents);
        IOLog("THOR PAS4 V188: waitq=%u deadline expired, protocol stopped; token retained\n",queue);
        IOLockLock(pasEvents);
        return true;
    });
    IOLockUnlock(pasEvents);
    return ok;
}

static Result pasCommandResult(uint32_t cmd, Args args, bool &direct)
{
    // Retain the v187 stage marker for release provenance; the V188 suffix is
    // reserved for the new bounded-wait and admission states below.
    IOLog("THOR PAS4 V187: state=submit cmd=%u\n",cmd);
    const auto r = ThorPas4::transact(args, [&](Args current) {
        direct = current.function == args.function;
        return pasInvoke(current);
    }, pasWait, pasSignal, [] { IOSleep(30); });
    IOLog("THOR PAS4 V187: cmd=%u smc=%lld service=%lld accepted=%u\n",cmd,(long long)r.status,
          (long long)r.value,unsigned(!r.status && !r.value));
    if (r.status <= -2001 && r.status >= -2006)
        IOLog("THOR PAS4 V188: state=protocol-stopped ctx=%#llx a6=%#llx\n",
              (unsigned long long)r.token,(unsigned long long)r.a6);
    return r;
}

static bool pasCommand(uint32_t cmd, Args args)
{
    bool direct = false;
    const auto r = pasCommandResult(cmd,args,direct);
    return !r.status && !r.value;
}

// Decode the inbound flags together. Host STOP is an independent outbound word.
static void pasLogMss(const char *phase, int host, uint32_t stop, int remote, uint32_t word)
{
    const bool valid = remote == QcomSmemOk;
    IOLog("THOR PAS4 SMP2P: phase=%s host=%d stop=%d remote=%d inbound_word=%#x "
          "fatal=%d ready=%d handover=%d stop_ack=%d shutdown_ack=%d\n",
          phase, host, host == QcomSmemOk ? int(stop) : -1, remote, word,
          valid ? !!(word & QcomMssFatal) : -1, valid ? !!(word & QcomMssReady) : -1,
          valid ? !!(word & QcomMssHandover) : -1, valid ? !!(word & QcomMssStopAck) : -1,
          valid ? !!(word & QcomMssShutdownAck) : -1);
}

static bool pasCheckColdMss(const char *phase)
{
    auto map = thorMapMss();
    if (!map) {
        IOLog("THOR PAS4 SMP2P: phase=%s state=map-failed\n", phase);
        return false;
    }
    int host, remote;
    uint32_t stop, word;
    thorReadMssWords(map, host, stop, remote, word);
    map->release();
    pasLogMss(phase, host, stop, remote, word);
    return host == QcomSmemOk && !stop && remote == QcomSmemMissing;
}

static bool pasWaitReady()
{
    auto map = thorMapMss();
    if (!map) {
        IOLog("THOR PAS4 SMP2P: phase=ready-wait state=map-failed\n");
        return false;
    }
    const uint64_t began = mach_absolute_time();
    uint64_t deadline = 0;
    clock_interval_to_deadline(5, NSEC_PER_SEC, &deadline);
    unsigned samples = 0;
    int lastHost = 0, lastRemote = 0;
    uint32_t lastStop = 0, lastWord = 0;
    const char *state;
    bool accepted = false;
    for (;;) {
        int host, remote;
        uint32_t stop, word;
        thorReadMssWords(map, host, stop, remote, word);
        if (!samples || host != lastHost || remote != lastRemote || stop != lastStop || word != lastWord)
            pasLogMss("ready-wait", host, stop, remote, word);
        ++samples;
        lastHost = host;
        lastRemote = remote;
        lastStop = stop;
        lastWord = word;
        if (remote == QcomSmemOk && (word & QcomMssFatal)) {
            state = "remote-fatal";
            break;
        }
        if (remote == QcomSmemOk && (word & QcomMssReady) && host == QcomSmemOk && !stop) {
            state = "ready";
            accepted = true;
            break;
        }
        if (mach_absolute_time() >= deadline) {
            state = "ready-timeout";
            break;
        }
        IOSleep(20);
    }
    map->release();
    uint64_t elapsed = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &elapsed);
    IOLog("THOR PAS4 SMP2P: phase=ready-wait state=%s elapsed_ms=%llu samples=%u\n",
          state, (unsigned long long)(elapsed / 1000000), samples);
    return accepted;
}
static bool pasProbeRequested()
{
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    auto p = chosen ? OSDynamicCast(OSData, chosen->getProperty("thor-pas4-probe")) : nullptr;
    uint32_t value = 0;
    if (p && p->getLength() == sizeof(value)) memcpy(&value,p->getBytesNoCopy(),sizeof(value));
    if (chosen) chosen->release();
    int arg = 0;
    if (PE_parse_boot_argn("pas4trial", &arg, sizeof(arg))) return arg == 1;
    return value == 1;
}

// No ownership is released after a failed or indeterminate secure call.
// The dedicated test image never restarts the remote or registers a consumer.
#include "ThorMssGlinkObserve.inc"
#include "ThorMssVersionKernel.inc"
#include "ThorMssServe.inc"

// v264: with thor-modem-keep the audio processor starts while the modem's serve loop runs on; the function is defined
// with its session below
static void pasStartAdsp();
static void pasAdspThread(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "thor_adsp");
    pasStartAdsp();
    (void)thread_terminate(current_thread());
}

struct PasProbeOps {
    IOMemoryMap *smemMap, *mutexMap, *ipccMap;
    uint32_t stopOffset;
    PasVersionTrial version{};

    bool graceful{};
    bool changeStop(bool set) {
        QcomSmem smem{reinterpret_cast<volatile uint8_t *>(smemMap->getVirtualAddress()),0x200000};
        auto *mutex = reinterpret_cast<volatile uint32_t *>(mutexMap->getVirtualAddress());
        int rc = QcomSmemUnstable;
        if (pong_smem_lock(mutex)) {
            uint32_t word = 0;
            rc = set ? qcom_smem_mss_inbound(&smem,&word) : QcomSmemOk;
            if (!rc && set && (word & (QcomMssStopAck | QcomMssShutdownAck | QcomMssFatal))) rc = QcomSmemInvalidSignal;
            if (!rc) rc = qcom_smem_mss_owned_stop(&smem,&stopOffset,set ? 1 : 0);
            if (!rc) {
                auto *send = reinterpret_cast<volatile uint32_t *>(ipccMap->getVirtualAddress() + QCOM_IPCC_SEND);
                __asm__ volatile("dsb oshst" ::: "memory");
                *send = qcom_ipcc_id(2, QCOM_IPCC_SIGNAL_SMP2P);
                __asm__ volatile("dsb oshst" ::: "memory");
            }
            pong_smem_unlock(mutex);
        }
        IOLog("THOR PAS4 PROBE: stop=%s rc=%d\n",set?"assert":"clear",rc);
        return rc == QcomSmemOk;
    }
    bool authenticate() { return pasCommand(QCOM_SCM_PAS_AUTH_AND_RESET,ThorPas4::authAndReset(4)); }
    bool observeReady() {
        const bool ready = pasWaitReady();
        if (ready) pasGlinkPhase(GlinkPhase::Ready);
        // v228: with thor-rmtfs-serve the AP answers the modem's QRTR HELLO with the
        // two services it waits for (locator, rmtfs) and keeps it up to finish its
        // initialization. Either way the caller continues to the unchanged stop path.
        // v264: with thor-modem-keep the serve loop does not end while the modem lives: the modem is asked to
        // go online, and the audio processor starts on a thread of its own once its services are up.
        if (ready && pasGlinkFlag("thor-rmtfs-serve")) {
            ThorServe::gKeep = pasGlinkFlag("thor-modem-keep");   // /chosen thor-modem-keep = 1
            if (ThorServe::gKeep) ThorServe::gSettled = [] {
                thread_t t = THREAD_NULL;
                if (kernel_thread_start(pasAdspThread, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t);
                else IOLog("THOR SERVE V264: the audio processor's thread could not be made\n");
            };
            ThorServe::run(smemMap,mutexMap,ipccMap); return true;
        }
        return ready && (!version.enabled || version.run(smemMap,ipccMap));
    }
    bool requestStop() { pasGlinkPhase(GlinkPhase::StopRequested); return changeStop(true); }
    bool clearStop() { const bool cleared=changeStop(false); graceful=graceful && cleared; return cleared; }
    void waitStopAck() {
        uint64_t deadline = 0; clock_interval_to_deadline(5,NSEC_PER_SEC,&deadline);
        int host, remote; uint32_t stop, word;
        do {
            thorReadMssWords(smemMap,host,stop,remote,word);
            if (host != QcomSmemOk || !stop || remote != QcomSmemOk || (word & (QcomMssFatal|QcomMssStopAck))) break;
            IOSleep(20);
        } while (mach_absolute_time() < deadline);
        graceful=host==QcomSmemOk && stop && remote==QcomSmemOk &&
                 (word&QcomMssStopAck) && !(word&QcomMssFatal);
        pasLogMss("probe-stop",host,stop,remote,word);
    }
    bool shutdown() {
        pasGlinkPhase(GlinkPhase::Shutdown);
        const Args args{qcom_scm_fn(QCOM_SCM_SVC_PIL,QCOM_SCM_PAS_SHUTDOWN),
                        qcom_scm_args(1,QCOM_SCM_VAL,0,0),4,0,0};
        return ThorPasProbe::stopOwned([&](unsigned attempt) {
            bool direct = false;
            const auto r = pasCommandResult(QCOM_SCM_PAS_SHUTDOWN,args,direct);
            const auto classification = ThorPasProbe::classifyShutdown(direct,r.status,r.value);
            IOLog("THOR PAS4 STOP V207: attempt=%u direct=%u x0=%#llx x1=%#llx result=%s\n",
                  attempt,unsigned(direct),(unsigned long long)r.status,(unsigned long long)r.value,
                  classification == ThorPasProbe::StopResult::Confirmed ? "confirmed" :
                  classification == ThorPasProbe::StopResult::ReturnedRefusal ? "returned-refusal" : "unknown");
            return classification;
        }, [](unsigned ms) { IOSleep(ms); });
    }
    bool loadOff() {
        constexpr char off[64] = "{class: image, res: load_state, name: modem, val: off}";
        bool published = false;
        auto failure = thorAossRequest(off, published);
        IOLog("THOR PAS4 PROBE: aoss-off=%s published=%u\n",failure ? failure : "acked",unsigned(published));
        return !failure && published;
    }
};

static bool pasRunProbe()
{
    auto r = thorModemIccSnapshot();
    const auto offset = __atomic_load_n(&pasFreshStop,__ATOMIC_ACQUIRE);
    unsigned heldRails = 0;
    if (powerLock) {
        IOLockLock(powerLock);
        heldRails = modemArc.retainedMask();
        IOLockUnlock(powerLock);
    }
    const bool absent = r.diagnosticOnly && !r.authAllowed && r.baselineSources == 0 &&
                        !__atomic_load_n(&modemIccHeld,__ATOMIC_ACQUIRE);
    ThorPasProbe::Admission admission{true, bool(__atomic_load_n(&pasMethodsAvailable,__ATOMIC_ACQUIRE)), bool(offset),
        r.description == ThorIccDescriptionState::Complete && r.validatedPlans == 3,
        heldRails == ThorModemArc::allRetained, absent};
    IOLog("THOR PAS4 PROBE: methods=%u fresh_stop=%u routes=%u rails=%u provider_absent=%u held_mask=%#x\n",
          unsigned(admission.methods),unsigned(admission.newOutbound),unsigned(admission.routes),unsigned(heldRails == ThorModemArc::allRetained),unsigned(absent),heldRails);
    if (!admission.allowed()) return false;
    bool closed=false;
    auto smem = thorMapModemRange(0x80900000,0x200000);
    auto mutex = smem ? thorMapModemRange(0x1f43000,0x1000) : nullptr;
    auto ipcc = mutex ? thorMapModemRange(0x0ed18000,0x1000) : nullptr;
    if (ipcc && pasCheckColdMss("probe-pre-auth")) {
        PasProbeOps ops{smem,mutex,ipcc,offset};
        ops.version.enabled=!pasGlinkFlag("thor-rmtfs-serve") && pasVersionSelected();
        pasGlinkBegin(smem);
        auto outcome = ThorPasProbe::run(ops);
        closed = outcome==ThorPasProbe::End::Stopped && ops.graceful;
        pasGlinkReport();
        ops.version.report();
        IOLog("THOR PAS4 PROBE: final=%s rails=boot-retained carveout=boot-retained auth-retry=none shutdown-policy=cape-bounded\n",
              outcome == ThorPasProbe::End::Stopped ? "shutdown-accepted-load-off" :
              outcome == ThorPasProbe::End::AuthUnknown ? "auth-not-confirmed" :
              outcome == ThorPasProbe::End::ShutdownUnknown ? "shutdown-not-confirmed" :
              outcome == ThorPasProbe::End::StopBitUnconfirmed ? "shutdown-accepted-stop-bit-unconfirmed" : "shutdown-accepted-load-off-unconfirmed");
    } else IOLog("THOR PAS4 PROBE: state=stop-transport-or-cold-owner-unavailable\n");
    if (ipcc) ipcc->release();
    if (mutex) mutex->release();
    if (smem) smem->release();
    return closed;
}

struct PasWindow {
    IOMemoryMap *map;
    uint64_t offset, bytes, file, zero;
    uint64_t base=pasBase, capacity=pasBytes;
};
static bool pasStore(void *context, uint64_t offset, const uint8_t *source, uint32_t length)
{
    auto &w = *static_cast<PasWindow *>(context);
    if (!length || offset >= w.capacity || length > w.capacity - offset) return false;
    if (!w.map || offset < w.offset || offset + length > w.offset + w.bytes) {
        if (w.map) { __asm__ volatile("dsb sy" ::: "memory"); w.map->release(); w.map = nullptr; }
        w.offset = offset & ~uint64_t(4095);
        // Amortize mappings across small contiguous FAT clusters without
        // reserving a contiguous 306 MiB VA window. Store only actual spans.
        const uint64_t left = w.capacity - w.offset;
        w.bytes = left < 0x100000 ? left : 0x100000;
        IODeviceMemory *memory = IODeviceMemory::withRange(w.base + w.offset, w.bytes);
        if (!memory) return false;
        w.map = memory->map(kIOMapAnywhere | kIOMapWriteCombineCache);
        memory->release();
        if (!w.map || !w.map->getVirtualAddress() || w.map->getLength() != w.bytes ||
            offset + length > w.offset + w.bytes) return false;
    }
    uint8_t *target = reinterpret_cast<uint8_t *>(w.map->getVirtualAddress()) + (offset - w.offset);
    if (source) { memcpy(target, source, length); w.file += length; }
    else { bzero(target,length); w.zero += length; }
    return true;
}

static bool pasEdgeConfigured()
{
    // armcpu_spi_attach's route word echoes the requested trigger type.
    // Read the actual distributor configuration on the FDT-validated board.
    IODeviceMemory *memory = IODeviceMemory::withRange(0x17100000,4096);
    if (!memory) return false;
    IOMemoryMap *map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
    memory->release();
    if (!map) return false;
    const auto addr = map->getVirtualAddress();
    const uint32_t cfg = addr && map->getLength() == 4096 ?
        *reinterpret_cast<volatile uint32_t *>(addr + 0xc00 + 4 * (scmIntid / 16)) : 0;
    __asm__ volatile("dmb oshld" ::: "memory");
    map->release();
    return ((cfg >> (2 * (scmIntid % 16))) & 2) != 0;
}

static bool pasBoardWindow()
{
    // The kernel's metadata lease already verified that all four FDT
    // carveouts are disjoint from VM. Check the exact MPSS range being mapped.
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    auto data = chosen ? OSDynamicCast(OSData, chosen->getProperty("thor-cellular-profile")) : nullptr;
    uint32_t words[28]{};
    const bool found = data && data->getLength() == sizeof(words);
    if (found) memcpy(words, data->getBytesNoCopy(), sizeof(words));
    if (chosen) chosen->release();
    return found && words[2] == 0xc141accf && words[10] == pasBase && words[11] == pasBytes;
}

#include "ThorPas1Kernel.inc"

static void pasWorker(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(),"thor_pas4");
    uint64_t metadata = 0;
    uint32_t stop = 0, ready = 0;
    int host = 0, remote = 0;
    if (!armcpu_spi_attach || !pong_thor_modem_load_firmware || !PongLowDma::modemMetadataAddress(metadata) ||
        !metadata || (metadata & 4095) || metadata > 0x100000000ULL - PongLowDma::ModemMetadataBytes ||
        !pasBoardWindow() || thorReadMss(host,stop,remote,ready) || host != QcomSmemOk ||
        stop || remote != QcomSmemMissing) {
        IOLog("THOR PAS4 V187: state=memory-or-cold-owner-unavailable\n");
        return;
    }
    pasEvents = IOLockAlloc();
    if (!pasEvents) { IOLog("THOR PAS4 V187: state=wait-lock-allocation-failed\n"); return; }
    pasIrqWork = thread_call_allocate_with_options(pasDrain,nullptr,THREAD_CALL_PRIORITY_KERNEL,THREAD_CALL_OPTIONS_ONCE);
    if (!pasIrqWork) { IOLockFree(pasEvents); IOLog("THOR PAS4 V187: state=irq-work-allocation-failed\n"); return; }
    uint32_t route = 0;
    uint64_t affinity = 0;
    const IOReturn irq = armcpu_spi_attach(scmIntid,true,pasIrq,nullptr,&route,&affinity);
    IOLog("THOR PAS4 V187: irq=%u rc=%#x route=%#x\n",scmIntid,unsigned(irq),route);
    if (irq != kIOReturnSuccess) { thread_call_free(pasIrqWork); IOLockFree(pasEvents); return; }
    if ((route & 7) != 7 || !pasEdgeConfigured()) {
        IOLog("THOR PAS4 V187: state=irq-edge-readback-failed\n");
        return; // The registered IRQ still owns its callback.
    }
    PasWindow window{};
    int rc = 0;
    const auto stage = ThorPas4::stageImage(metadata,pasBase,pasBytes,pasCommand,[&] {
        rc = pong_thor_modem_load_firmware(pasBase,pasBytes,pasStore,&window);
        __asm__ volatile("dsb sy" ::: "memory");
        if (window.map) window.map->release();
        return rc == 0;
    });
    if (stage == ThorPas4::Stage::InitRejected) return;
    if (stage == ThorPas4::Stage::MemoryRejected) {
        IOLog("THOR PAS4 V187: state=init-owned memory-unconfigured\n");
        return;
    }
    // An initialized but unstarted PAS session keeps its metadata and its
    // carveout for this boot, including on error. Cape SHUTDOWN is a stop
    // for a running owned session. Never authenticate partial segments.
    if (rc) {
        IOLog("THOR PAS4 V188: state=load-failed-owned file=%llu zero=%llu rc=%d auth-reset=not-issued\n",
            (unsigned long long)window.file,(unsigned long long)window.zero,rc);
        return;
    }
    IOLog("THOR PAS4 V188: state=segments-loaded-owned file=%llu zero=%llu rc=0 "
          "icc=deferred-no-inherited-baseline\n",
        (unsigned long long)window.file,(unsigned long long)window.zero);
    if (pasProbeRequested()) {
        thorLogStagedBcm();
        if (pasRunProbe()) pasStartAdsp();
        return;
    }
    if (!thorModemIccHeld()) {
        // Do not authenticate a modem while the shared APSS ICC baseline is
        // unknown. Keep the PAS session, metadata and carveout owned for this
        // boot; a later owner-aware implementation may resume this phase.
        pasCheckColdMss("auth-gate");
        IOLog("THOR PAS4 V188: state=auth-gated icc=baseline-unknown "
              "auth-reset=not-issued\n");
        return;
    }
    // Staging the signed segments can take several seconds. The AP STOP
    // request and inbound MSS item may have changed since the initial check.
    if (!pasCheckColdMss("pre-auth")) {
        IOLog("THOR PAS4 SMP2P: phase=pre-auth state=cold-owner-unconfirmed session=retained\n");
        return;
    }
    if (!pasCommand(QCOM_SCM_PAS_AUTH_AND_RESET, ThorPas4::authAndReset(4))) {
        IOLog("THOR PAS4 V188: state=auth-reset-failed ready=not-observed stop=not-observed "
              "fatal=not-probed\n");
        return;
    }
    IOLog("THOR PAS4 V188: state=auth-reset-accepted ready=pending stop=pending fatal=not-probed\n");
    if (!pasWaitReady()) {
        IOLog("THOR PAS4 V188: state=auth-reset-no-ready session=retained\n");
        return;
    }
    IOLog("THOR PAS4 V188: state=modem-ready auth-reset=accepted icc=held\n");
}
}

extern "C" void pong_thor_pas4_resources_ready(void)
{
    if (__atomic_exchange_n(&pasLaunched,1U,__ATOMIC_ACQ_REL)) return;
    thread_t t = THREAD_NULL;
    const int rc = kernel_thread_start(pasWorker,nullptr,&t);
    if (rc == KERN_SUCCESS) thread_deallocate(t);
    else IOLog("THOR PAS4 V187: state=worker-unavailable rc=%d\n",rc);
}
