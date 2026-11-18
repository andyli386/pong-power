// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included by the Thor resource-only translation unit.
#include <IOKit/IORegistryEntry.h>
#include <libkern/c++/OSData.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include "ThorPas4Session.h"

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
    const bool ok = ThorPas4::waitForWake(pasQueues,queue,pasQueueError,[&](bool timedOut) {
        if (timedOut) {
            IOLockSleep(pasEvents, &pasQueues, THREAD_UNINT);
            return false;
        }
        if (IOLockSleepDeadline(pasEvents, &pasQueues, deadline, THREAD_UNINT) != THREAD_TIMED_OUT)
            return false;
        IOLockUnlock(pasEvents);
        IOLog("THOR PAS4 V187: waitq=%u stalled, retaining token for late wake\n",queue);
        IOLockLock(pasEvents);
        return true;
    });
    IOLockUnlock(pasEvents);
    return ok;
}

static bool pasCommand(uint32_t cmd, Args args)
{
    IOLog("THOR PAS4 V187: state=submit cmd=%u\n",cmd);
    const auto r = ThorPas4::transact(args, pasInvoke, pasWait, pasSignal, [] { IOSleep(30); });
    IOLog("THOR PAS4 V187: cmd=%u smc=%lld service=%lld accepted=%u\n",cmd,(long long)r.status,
          (long long)r.value,unsigned(!r.status && !r.value));
    if (r.status < -2000)
        IOLog("THOR PAS4 V187: state=protocol-stopped ctx=%#llx a6=%#llx\n",
              (unsigned long long)r.token,(unsigned long long)r.a6);
    return !r.status && !r.value;
}
struct PasWindow {
    IOMemoryMap *map;
    uint64_t offset, bytes, file, zero;
};
static bool pasStore(void *context, uint64_t offset, const uint8_t *source, uint32_t length)
{
    auto &w = *static_cast<PasWindow *>(context);
    if (!length || offset >= pasBytes || length > pasBytes - offset) return false;
    if (!w.map || offset < w.offset || offset + length > w.offset + w.bytes) {
        if (w.map) { __asm__ volatile("dsb sy" ::: "memory"); w.map->release(); w.map = nullptr; }
        w.offset = offset & ~uint64_t(4095);
        // Amortize mappings across small contiguous FAT clusters without
        // reserving a contiguous 306 MiB VA window. Store only actual spans.
        const uint64_t left = pasBytes - w.offset;
        w.bytes = left < 0x100000 ? left : 0x100000;
        IODeviceMemory *memory = IODeviceMemory::withRange(pasBase + w.offset, w.bytes);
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
    IOLog("THOR PAS4 V187: state=%s file=%llu zero=%llu rc=%d auth-reset=not-issued\n",
        rc ? "load-failed-owned" : "segments-loaded-owned",
        (unsigned long long)window.file,(unsigned long long)window.zero,rc);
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
