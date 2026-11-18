/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Shared Pong APPSS resources. Audio must not depend on the Wi-Fi driver
 * being selected. GPU retains its separate active TCS3 ownership. */
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "PongLowDma.h"
#include "PongPlatformResources.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "ThorModemIcc.h"
#include "ThorModemArc.h"
#include "ThorModemDdrStats.h"
#include "ThorModemAoss.h"
#include "ThorModemAossChannel.h"

extern "C" void pong_thor_pas4_resources_ready(void);

namespace {
static void thorModemDdrSample();
static void thorModemRequestLoadState(ThorAossPrerequisite);
IOLock *aossLock;
IOLock *smemLock, *powerLock, *smmuLeaseLock, *scmCallLock;
ThorModemArc modemArc{};
ThorModemCmdDb modemArcInputs{};
IOMemoryMap *rscMap;
volatile uint8_t *rsc;

void initLock(IOLock **slot) {
    if (__atomic_load_n(slot, __ATOMIC_ACQUIRE)) return;
    IOLock *lock = IOLockAlloc(), *empty = nullptr;
    if (lock && !__atomic_compare_exchange_n(slot, &empty, lock, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) IOLockFree(lock);
}
uint64_t now() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000;
}
uint32_t rd(unsigned off) {
    uint32_t value = *reinterpret_cast<volatile uint32_t *>(rsc + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return value;
}
void wr(unsigned off, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(rsc + off) = value;
    __asm__ volatile("dsb oshst" ::: "memory");
}
bool mapped() {
    if (rsc) return true;
    auto memory = IODeviceMemory::withRange(0x17a20000, 0x10000);
    if (!memory) return false;
    rscMap = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
    memory->release();
    if (rscMap) rsc = reinterpret_cast<volatile uint8_t *>(rscMap->getVirtualAddress());
    return rsc != nullptr;
}
bool fail(const char *message) {
    IOLog("Pong resources: %s\n", message);
    return false;
}
bool rawVote(uint32_t addr, uint32_t value) {
    constexpr unsigned b = 0xd00 + 4 * 0x2a0, other = 0xd00 + 3 * 0x2a0;
    unsigned caps = rd(0xc), count = (caps >> 12) & 63, ncpt = (caps >> 27) & 31;
    if (((rd(0) >> 16) & 255) >= 3 || count < 8 || ncpt < 1 || !rd(b + 0x18))
        return fail("active TCS4 unavailable");
    if (!rd(other + 0x18)) {
        unsigned mask = rd(other + 0x1c);
        for (unsigned i = 0; i < ncpt && i < 16; i++)
            if ((mask & (1u << i)) && rd(other + 0x34 + 20 * i) == addr)
                return fail("conflicting RPMh transaction");
    }
    wr(0xd00, rd(0xd00) & ~(1u << 4));
    wr(b + 0x14, rd(b + 0x14) & ~((1u << 24) | (1u << 16)));
    wr(b + 0x1c, 0); wr(0xd08, 1u << 4);
    uint64_t end = now() + 10;
    while (rd(0xd04) & (1u << 4)) {
        if (now() >= end) return fail("TCS4 completion did not clear");
        IOSleep(1);
    }
    wr(b + 0x30, 0x10108); wr(b + 0x34, addr); wr(b + 0x38, value);
    wr(b + 0x10, 1); wr(b + 0x1c, 1); wr(b + 0x14, 1u << 16);
    wr(b + 0x14, (1u << 16) | (1u << 24));
    bool progressed = false, done = false;
    end = now() + 100;
    do {
        unsigned st = rd(b + 0x3c), idle = rd(b + 0x18);
        if ((st & 0x10100) != 0x10100 || !idle) progressed = true;
        if ((st & 0x10100) == 0x10100 && idle && (progressed || (rd(0xd04) & (1u << 4)))) {
            done = true; break;
        }
        IODelay(10);
    } while (now() < end);
    if (!done) return fail("RPMh response timeout; transaction retained");
    wr(b + 0x1c, 0); wr(0xd08, 1u << 4); wr(b + 0x14, rd(b + 0x14) & ~(1u << 24));
    return true;
}
}

static const char *mss_smp2p_state(int status)
{
    switch (status) {
    case QcomSmemOk: return "published";
    case QcomSmemNoTable: return "no-toc";
    case QcomSmemNoPartition: return "no-apps-mss-partition";
    case QcomSmemMissing: return "item-missing";
    case QcomSmemUnpublished: return "not-published";
    case QcomSmemNoSignal: return "entry-missing";
    case QcomSmemUnstable: return "unstable-snapshot";
    default: return "invalid-layout";
    }
}

/* Snapshot existing MSS state after IOKit mapping is ready. This does not
 * negotiate SMP2P, ring an IPCC doorbell, or start the remote processor. */
static const char *thorReadMss(int &hostStatus, uint32_t &stop, int &status, uint32_t &ready)
{
    constexpr uint64_t address = 0x80900000;
    constexpr uint32_t size = 0x200000;
    auto memory = IODeviceMemory::withRange(address, size);
    if (!memory) {
        return "descriptor-failed";
    }
    auto map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
    memory->release();
    if (!map || !map->getVirtualAddress() || map->getLength() != size) {
        if (map) {
            map->release();
        }
        return "map-failed";
    }
    QcomSmem smem{reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()), size};
    status = qcom_smem_mss_ready(&smem, &ready);
    hostStatus = qcom_smem_mss_host_stop(&smem, &stop);
    map->release();
    return nullptr;
}

static void thorSampleMssPhase(const char *phase)
{
    const uint64_t sampleMs = now();
    int hostStatus = 0, status = 0;
    uint32_t stop = 0, ready = 0;
    if (const char *failure = thorReadMss(hostStatus, stop, status, ready)) {
        IOLog("THOR SMP2P V184: phase=%s sample_ms=%llu state=%s\n",
              phase, (unsigned long long)sampleMs, failure);
        return;
    }
    IOLog("THOR SMP2P V184: phase=%s sample_ms=%llu item428=%s status428=%d stop_bit=%d "
          "item435=%s status435=%d ready_bit=%d\n", phase, (unsigned long long)sampleMs,
          mss_smp2p_state(hostStatus), hostStatus, hostStatus == QcomSmemOk ? (int)stop : -1,
          mss_smp2p_state(status), status, status == QcomSmemOk ? (int)ready : -1);
}

extern "C" void pong_thor_mss_after_metadata(void)
{
    thorSampleMssPhase("metadata-staged");
    thorModemDdrSample();
    thorModemRequestLoadState(kThorMssMetadata);
}

extern "C" void pong_thor_mss_probe(void)
{
    uint32_t ready = 0, stop = 0;
    int status, hostStatus;
    if (const char *failure = thorReadMss(hostStatus, stop, status, ready)) {
        IOLog("THOR MODEM V159: observation-only state=%s\n", failure);
        return;
    }
    IOLog("THOR SMP2P V174: direction=apss-to-mss item=428 entry=master-kernel state=%s status=%d stop_bit=%d\n",
        mss_smp2p_state(hostStatus), hostStatus, hostStatus == QcomSmemOk ? static_cast<int>(stop) : -1);
    IOLog("THOR SMP2P V174: direction=mss-to-apss item=435 entry=slave-kernel state=%s status=%d ready_bit=%d\n",
        mss_smp2p_state(status), status, status == QcomSmemOk ? static_cast<int>(ready) : -1);
    if (status == QcomSmemOk) {
        IOLog("THOR MODEM V159: observation-only state=bit-observed item=435 ready_bit=%u\n", ready);
        return;
    }
    const char *state = "invalid-layout";
    switch (status) {
    case QcomSmemNoTable: state = "no-toc"; break;
    case QcomSmemNoPartition: state = "no-apps-mss-partition"; break;
    case QcomSmemMissing: state = "item-missing"; break;
    case QcomSmemUnpublished: state = "inbound-not-published"; break;
    case QcomSmemNoSignal: state = "slave-kernel-missing"; break;
    case QcomSmemUnstable: state = "unstable-snapshot"; break;
    }
    IOLog("THOR MODEM V159: observation-only state=%s item=435 status=%d\n", state, status);
}

/* Published only after CP authorization and a real nonsecure fence. The
 * accessor reads the backend status pointer without touching GPU MMIO. */
class NativeAdrenoStatus;
extern "C" const NativeAdrenoStatus *pong_adreno_native_status(void)
    __attribute__((weak_import));

namespace {
struct ThorPas4ScmResult {
    int64_t status;
    uint64_t value;
};

/* Only one value argument is needed. Keep the Qualcomm A6 resume token
 * across an interrupted call and report other transport results directly. */
ThorPas4ScmResult thorPas4ScmQuery(uint32_t function, uint32_t argument)
{
    const uint64_t began = now();
    uint64_t next = function, session = 0;
    for (unsigned resumes = 0; ; ++resumes) {
        register uint64_t x0 __asm__("x0") = next;
        register uint64_t x1 __asm__("x1") = qcom_scm_args(1, QCOM_SCM_VAL, 0, 0);
        register uint64_t x2 __asm__("x2") = argument, x3 __asm__("x3") = 0;
        register uint64_t x4 __asm__("x4") = 0, x5 __asm__("x5") = 0;
        register uint64_t x6 __asm__("x6") = session, x7 __asm__("x7") = 0;
        __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3),
            "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
            :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
        if (x0 != QCOM_SCM_INTERRUPTED || resumes == 9999 || now() - began >= 1000) {
            return {static_cast<int64_t>(x0), x1};
        }
        next = QCOM_SCM_INTERRUPTED;
        session = x6;
    }
}

bool thorPasQueryTrue(ThorPas4ScmResult result)
{
    return result.status == 0 && result.value != 0;
}

bool thorPasQueryPending(ThorPas4ScmResult result)
{
    return result.status == QCOM_SCM_INTERRUPTED ||
        result.status == QCOM_SCM_WAITQ_SLEEP || result.status == QCOM_SCM_WAITQ_WAKE;
}

const char *thorPasQueryState(ThorPas4ScmResult result, const char *yes, const char *no)
{
    switch (result.status) {
    case QCOM_SCM_INTERRUPTED: return "resume-budget-exhausted";
    case QCOM_SCM_WAITQ_SLEEP:
    case QCOM_SCM_WAITQ_WAKE: return "waitq-owner-missing";
    case QCOM_SCM_V2_EBUSY: return "busy";
    case 0: return result.value ? yes : no;
    default: return "transport-error";
    }
}


/* The same static firmware CMD DB address is already read on Thor in the
 * Adreno path. Snapshot it via read-only word loads; no RPMh or AOP traffic. */
void thorModemPowerPreflight()
{
    constexpr uint64_t address = 0x80860000;
    const auto *state = "descriptor-failed";
    auto memory = IODeviceMemory::withRange(address, kThorCmdDbBytes);
    if (memory) {
        auto map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
        memory->release();
        if (map && map->getVirtualAddress() && map->getLength() == kThorCmdDbBytes) {
            state = "allocation-failed";
            auto *snapshot = static_cast<uint8_t *>(IOMallocData(kThorCmdDbBytes));
            if (snapshot) {
                auto *words = reinterpret_cast<volatile const uint32_t *>(map->getVirtualAddress());
                for (size_t offset = 0; offset < kThorCmdDbBytes; offset += sizeof(uint32_t)) {
                    const uint32_t word = words[offset / sizeof(uint32_t)];
                    memcpy(snapshot + offset, &word, sizeof(word));
                }
                __asm__ volatile("dmb oshld" ::: "memory");
                ThorModemCmdDb records{};
                const auto status = thorModemCmdDbRead(snapshot, kThorCmdDbBytes, records);
                if (status == kThorCmdOk) {
                    pong_rpmh_init();
                    if (powerLock) {
                        IOLockLock(powerLock);
                        modemArcInputs = records;
                        IOLockUnlock(powerLock);
                    }
                }
                ThorModemBcmPaths paths{};
                const auto bcmStatus = thorModemReadBcmPaths(snapshot, kThorCmdDbBytes, paths);
                IOFreeData(snapshot, kThorCmdDbBytes);
                map->release();
                IOLog("THOR MODEM POWER V175: cmd-db-status=%u version=%u "
                    "cx=0x%x cx-level-index=%d mss=0x%x mss-level-index=%d xo=0x%x aop=unprobed\n",
                    status, records.version, records.cx.address, records.cx.corner,
                    records.mss.address, records.mss.corner, records.xo.address);
                IOLog("THOR MODEM ICC V184: cmd-db-status=%u resolved=0x%x "
                      "rproc_ddr=%u crypto_ddr=%u mode=lookup\n", bcmStatus, paths.present,
                      (unsigned)((paths.present & kThorRprocDdrMask) == kThorRprocDdrMask),
                      (unsigned)(paths.present == kThorCryptoDdrMask));
                for (unsigned i = 0; i < sizeof(paths.resources) / sizeof(paths.resources[0]); ++i) {
                    if (!(paths.present & (1u << i))) continue;
                    const auto &bcm = paths.resources[i];
                    IOLog("THOR MODEM ICC V184: bcm=%s addr=0x%x unit=%u width=%u vcd=%u\n",
                          kThorModemBcmNames[i], bcm.address, bcm.unit, bcm.width, bcm.vcd);
                }
                const unsigned modemPaths[] = {kThorRprocDdrMask, kThorCryptoDdrMask};
                for (unsigned mask : modemPaths) {
                    ThorIccPlan plan{};
                    const char *name = mask == kThorRprocDdrMask ? "rproc_ddr" : "crypto_ddr";
                    if (!thorIccPlan(paths, mask, plan)) {
                        IOLog("THOR MODEM ICC V185: path=%s state=plan-rejected\n", name);
                        continue;
                    }
                    IOLog("THOR MODEM ICC V185: path=%s state=modem-demand commands=%u commit_slots=0x%x "
                          "peak_kBps=%u words=%x/%x/%x/%x/%x/%x tx=deferred-no-inherited-baseline\n",
                          name, plan.count, plan.commitSlots, UINT32_MAX,
                          plan.commands[0].data, plan.commands[1].data, plan.commands[2].data,
                          plan.commands[3].data, plan.commands[4].data, plan.commands[5].data);
                }
                return;
            }
        } else {
            state = "map-failed";
        }
        if (map) {
            map->release();
        }
    }
    IOLog("THOR MODEM POWER V175: state=%s aop=unprobed\n", state);
}

/* This Thor range is the AOSS mailbox RAM in the stock live FDT.
 * Snapshot only its descriptor, before any owner tries to open it. */
void thorModemAossPreflight()
{
    constexpr uint64_t address = 0x0c300000;
    ThorAossStatus status{"descriptor-failed", 0, 0, 0, 0, 0};
    auto memory = IODeviceMemory::withRange(address, kThorAossRamBytes);
    if (memory) {
        auto map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
        memory->release();
        status.state = "map-failed";
        if (map && map->getVirtualAddress() && map->getLength() == kThorAossRamBytes) {
            const auto *regs = reinterpret_cast<volatile const uint32_t *>(map->getVirtualAddress());
            ThorAossSnapshot snapshots[2]{};
            for (auto &sample : snapshots) {
                for (unsigned i = 0; i < sizeof(sample.words) / sizeof(sample.words[0]); ++i) {
                    sample.words[i] = regs[i];
                }
                __asm__ volatile("dmb oshld" ::: "memory");
            }
            status = thorAossStatus(snapshots[0], snapshots[1]);
        }
        if (map) {
            map->release();
        }
    }
    IOLog("THOR MODEM AOSS V176: state=%s version=%u ap-box=0x%x ap-box-bytes=0x%x "
        "aop-up=0x%x ap-up=0x%x mode=read-only\n",
        status.state, status.version, status.box, status.boxBytes, status.aopUp, status.appsUp);
}

IOMemoryMap *thorMapModemRange(uint64_t address, uint32_t bytes)
{
    auto memory = IODeviceMemory::withRange(address, bytes);
    if (!memory) {
        return nullptr;
    }
    auto mapping = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
    memory->release();
    if (mapping && (!mapping->getVirtualAddress() || mapping->getLength() != bytes)) {
        mapping->release();
        return nullptr;
    }
    return mapping;
}

// A profile requesting ADSP firmware boot reserves the mailbox for its ADSP
// owner. Thor uses the standalone resource driver without this boot argument.
static bool thorAossUsesAdspOwner()
{
    unsigned mode = 0;
    return PE_parse_boot_argn("pong_adsp", &mode, sizeof(mode)) && mode >= 2;
}

bool thorAossLock()
{
    initLock(&aossLock);
    IOLock *lock = __atomic_load_n(&aossLock, __ATOMIC_ACQUIRE);
    if (!lock) return false;
    IOLockLock(lock);
    return true;
}

void thorAossUnlock()
{
    IOLockUnlock(__atomic_load_n(&aossLock, __ATOMIC_RELAXED));
}

// A single Thor mailbox transaction owns publication through peer consumption.
// Both producers below are in the resource-only Thor archive.
template <unsigned N>
static const char *thorAossRequestLocked(const char (&packet)[N], bool &published)
{
    auto aoss = thorMapModemRange(0x0c300000, kThorAossRamBytes);
    auto ipcc = aoss ? thorMapModemRange(0x0ed18000, 0x1000) : nullptr;
    if (!ipcc) {
        if (aoss) aoss->release();
        return "transport-map-failed";
    }
    auto *ram = reinterpret_cast<volatile uint32_t *>(aoss->getVirtualAddress());
    auto *send = reinterpret_cast<volatile uint32_t *>(ipcc->getVirtualAddress() + QCOM_IPCC_SEND);
    auto read = [ram](unsigned i) {
        const uint32_t value = ram[i];
        __asm__ volatile("dmb oshld" ::: "memory");
        return value;
    };
    auto write = [ram](unsigned i, uint32_t value) {
        ram[i] = value;
        __asm__ volatile("dsb oshst" ::: "memory");
    };
    auto kick = [send]() {
        *send = qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP);
        __asm__ volatile("dsb oshst" ::: "memory");
    };
    uint64_t deadline = 0;
    clock_interval_to_deadline(1000, kMillisecondScale, &deadline);
    auto wait = [deadline]() {
        if (mach_absolute_time() >= deadline) return false;
        IOSleep(1);
        return mach_absolute_time() < deadline;
    };
    const char *result = thorAossSend(packet, read, write, kick, wait, published);
    ipcc->release();
    aoss->release();
    return result;
}

template <unsigned N>
static const char *thorAossRequest(const char (&packet)[N], bool &published)
{
    published = false;
    if (thorAossUsesAdspOwner()) return "adsp-mailbox-owner";
    if (!thorAossLock()) return "owner-allocation-failed";
    const char *result = thorAossRequestLocked(packet, published);
    thorAossUnlock();
    return result;
}

static void thorModemDdrSample()
{
    static unsigned attempted;
    if (__atomic_exchange_n(&attempted, 1u, __ATOMIC_ACQ_REL)) return;
    auto memory = IODeviceMemory::withRange(kThorDdrPageBase, kThorDdrPageBytes);
    auto stats = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly) : nullptr;
    if (memory) memory->release();
    const bool mapped = stats && stats->getVirtualAddress() && stats->getLength() == kThorDdrPageBytes;
    const auto *page = mapped ? reinterpret_cast<volatile const uint32_t *>(stats->getVirtualAddress()) : nullptr;
    auto readStats = [page](unsigned i) {
        const uint32_t value = page[i];
        __asm__ volatile("dmb oshld" ::: "memory");
        return value;
    };
    ThorDdrVotes before{}, after{};
    const char *prior = mapped ? thorDdrVotes(readStats, before) : "stats-map-failed";
    bool published = false;
    const char *query = thorAossRequest(kThorDdrPacket, published);
    const char *result = query ? "no-ack" : (mapped ? thorDdrVotes(readStats, after) : "stats-map-failed");
    if (stats) stats->release();
    if (result) {
        IOLog("THOR MODEM DDR V185: query=%s stats=%s\n", query ? query : "acked", result);
        return;
    }
    unsigned absent = 0, invalid = 0, changed = 0;
    const bool comparable = !prior && before.offset == after.offset && before.modes == after.modes;
    for (unsigned i = 0; i < kThorDdrDrivers; ++i) {
        if (after.rows[i] == kThorDdrAbsent) absent |= 1u << i;
        if (after.rows[i] == kThorDdrInvalid) invalid |= 1u << i;
        if (comparable && after.rows[i] != before.rows[i]) changed |= 1u << i;
    }
    IOLog("THOR MODEM DDR V185: query=acked stats=stable offset=%#x modes=%u drivers=%u "
          "absent=%#x invalid=%#x comparable=%u changed=%#x\n", after.offset, after.modes,
          kThorDdrDrivers, absent, invalid, unsigned(comparable), changed);
    for (unsigned i = 0; i < kThorDdrDrivers; i += 6)
        IOLog("THOR MODEM DDR V185: first_drv=%u raw=%08x,%08x,%08x,%08x,%08x,%08x\n",
              i, after.rows[i], after.rows[i + 1], after.rows[i + 2], after.rows[i + 3],
              after.rows[i + 4], after.rows[i + 5]);
}

// Acquire a boot-lifetime minimum only for the three Cape ARC resources.
// The crypto/rproc BCM path has different packing/aggregation and ownership.
static bool thorModemAcquireRails()
{
    pong_rpmh_init();
    if (!powerLock) {
        IOLog("THOR MODEM ARC V187: state=owner-unavailable\n");
        return false;
    }
    IOLockLock(powerLock);
    const auto demand = modemArcInputs;
    auto result = modemArc.acquire(demand, [](uint32_t address, uint32_t level) {
        return mapped() && rawVote(address, level);
    });
    IOLockUnlock(powerLock);
    IOLog("THOR MODEM ARC V187: state=%s prior_ack=%#x write_attempt=%#x satisfied=%#x "
          "cx=%u mss=%u xo=%u modem_min=%d/%d/%d\n", result.state, result.inherited, result.sent,
          result.acknowledged, result.level[0], result.level[1], result.level[2],
          demand.cx.corner, demand.mss.corner, demand.xo.corner);
    return result.acknowledged == 7;
}

// A signed metadata readback and a usable AP/MSS control link precede this
// boot's one modem load vote. AOP clearing the mailbox is a transport ACK;
// the PAS owner will still need rails, segment loading, authentication and READY.
static void thorModemRequestLoadState(ThorAossPrerequisite event)
{
    static unsigned prerequisites;
    if (!thorModemMayRequest(prerequisites, event)) return;
    int hostStatus = 0, remoteStatus = 0;
    uint32_t stop = 0, ready = 0;
    const char *failure = thorReadMss(hostStatus, stop, remoteStatus, ready);
    if (!failure) {
        if (hostStatus != QcomSmemOk) failure = "host-signal-unavailable";
        else if (stop) failure = "host-stop-asserted";
        else if (remoteStatus == QcomSmemOk)
            failure = ready ? "remote-ready" : "existing-remote-ready-clear-owner-unknown";
        else if (remoteStatus != QcomSmemMissing) failure = "remote-snapshot-unverified";
    }
    if (failure) {
        IOLog("THOR MODEM LOAD V186: request=not-sent state=%s host=%d stop=%d remote=%d ready=%d\n",
              failure, hostStatus, hostStatus == QcomSmemOk ? int(stop) : -1,
              remoteStatus, remoteStatus == QcomSmemOk ? int(ready) : -1);
        return;
    }
    bool published = false;
    const uint64_t begin = mach_absolute_time();
    const char *result = thorAossRequest(kThorModemOnPacket, published);
    uint64_t elapsedNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - begin, &elapsedNs);
    IOLog("THOR MODEM LOAD V186: request=on bytes=%u published=%u ack=%u result=%s attempt=1 elapsed_us=%llu\n",
          unsigned(sizeof(kThorModemOnPacket)), unsigned(published), unsigned(!result),
          result ? result : "aop-consumed", (unsigned long long)(elapsedNs / 1000));
    if (!result && thorModemAcquireRails()) pong_thor_pas4_resources_ready();
}

/* Revalidate the AP/MSS partition under hardware mutex 3. Ring the stock
 * (MSS, SMP2P) send doorbell only for a newly published and verified item. */
void thorPublishMssStop()
{
    auto *smemMap = thorMapModemRange(0x80900000, 0x200000);
    auto *lockMap = smemMap ? thorMapModemRange(0x1f43000, 0x1000) : nullptr;
    auto *ipccMap = lockMap ? thorMapModemRange(0x0ed18000, 0x1000) : nullptr;
    const char *state = "map-failed";
    int status = kIOReturnNotReady;
    uint32_t stop = UINT32_MAX;
    if (ipccMap) {
        QcomSmem smem{reinterpret_cast<volatile uint8_t *>(smemMap->getVirtualAddress()), 0x200000};
        auto *mutex = reinterpret_cast<volatile uint32_t *>(lockMap->getVirtualAddress());
        state = "mutex-unavailable";
        if (pong_smem_lock(mutex)) {
            status = qcom_smem_mss_publish_stop(&smem);
            state = status == QcomSmemExists ? "existing" : "allocation-refused";
            if (status == QcomSmemOk) {
                status = qcom_smem_mss_host_stop(&smem, &stop);
                state = "readback-failed";
                if (status == QcomSmemOk && stop == 0) {
                    auto *send = reinterpret_cast<volatile uint32_t *>(ipccMap->getVirtualAddress() + QCOM_IPCC_SEND);
                    __asm__ volatile("dsb oshst" ::: "memory");
                    *send = qcom_ipcc_id(2, QCOM_IPCC_SIGNAL_SMP2P);
                    __asm__ volatile("dsb oshst" ::: "memory");
                    state = "published-and-notified";
                }
            }
            pong_smem_unlock(mutex);
        }
    }
    if (ipccMap) ipccMap->release();
    if (lockMap) lockMap->release();
    if (smemMap) smemMap->release();
    IOLog("THOR SMP2P V183: item=428 state=%s status=%d stop_bit=%d\n",
          state, status, status == QcomSmemOk && stop != UINT32_MAX ? (int)stop : -1);
    if (status == QcomSmemExists || (status == QcomSmemOk && stop == 0)) {
        thorSampleMssPhase("after-publish");
    }
}

/* Thor's stock FDT routes AOSS messages to IPCC (0,0). Poll the shared
 * descriptor for ACKs, so this owner does not mask or clear receiver IRQs. */
void thorModemAossOpenChannel()
{
    static unsigned attempted;
    unsigned idle = 0;
    if (!__atomic_compare_exchange_n(&attempted, &idle, 1u, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    if (thorAossUsesAdspOwner()) {
        IOLog("THOR MODEM LOAD V186: request=not-sent state=adsp-mailbox-owner\n");
        return;
    }
    constexpr uint64_t aossAddress = 0x0c300000;
    constexpr uint64_t ipccAddress = 0x0ed18000;
    constexpr uint32_t ipccBytes = 0x1000;
    auto aossMap = thorMapModemRange(aossAddress, kThorAossRamBytes);
    auto ipccMap = aossMap ? thorMapModemRange(ipccAddress, ipccBytes) : nullptr;
    ThorAossChannelResult result{"map-failed", 0, 0};
    uint64_t ackMs = 0;
    if (aossMap && ipccMap) {
        auto *regs = reinterpret_cast<volatile uint32_t *>(aossMap->getVirtualAddress());
        auto *send = reinterpret_cast<volatile uint32_t *>(ipccMap->getVirtualAddress() + QCOM_IPCC_SEND);
        const auto read = [regs](ThorAossSnapshot &out) {
            ThorAossSnapshot samples[2]{};
            for (auto &sample : samples) {
                for (unsigned i = 0; i < sizeof(sample.words) / sizeof(sample.words[0]); ++i) {
                    sample.words[i] = regs[i];
                }
                __asm__ volatile("dmb oshld" ::: "memory");
            }
            out = samples[1];
            for (unsigned i = 0; i < sizeof(out.words) / sizeof(out.words[0]); ++i) {
                if (samples[0].words[i] != out.words[i]) {
                    return false;
                }
            }
            return true;
        };
        const auto write = [regs](unsigned word, uint32_t value) {regs[word] = value;};
        const auto kick = [send]() {
            __asm__ volatile("dsb sy" ::: "memory");
            *send = qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP);
            __asm__ volatile("dsb oshst" ::: "memory");
        };
        uint64_t deadline = 0;
        const auto wait = [&deadline]() {
            if (mach_absolute_time() >= deadline) {
                return false;
            }
            IOSleep(1);
            return mach_absolute_time() < deadline;
        };
        if (thorAossLock()) {
            clock_interval_to_deadline(250, kMillisecondScale, &deadline);
            result = thorAossOpenChannel(read, write, kick, wait);
            thorAossUnlock();
        } else {
            result.state = "owner-allocation-failed";
        }
        if (result.freshAck) ackMs = now();
        ipccMap->release();
    }
    if (aossMap) {
        aossMap->release();
    }
    IOLog("THOR MODEM AOSS V177: state=%s ap-channel=0x%x ap-ack=0x%x mode=handshake-only\n",
          result.state, result.apChannel, result.apAck);
    if (result.freshAck) {
        uint32_t ready = 0, stop = 0;
        int status, hostStatus;
        if (const char *failure = thorReadMss(hostStatus, stop, status, ready)) {
            IOLog("THOR SMP2P V182: post-aoss-ack ack_ms=%llu sample_ms=%llu state=%s\n",
                  (unsigned long long)ackMs, (unsigned long long)now(), failure);
        } else {
            IOLog("THOR SMP2P V182: post-aoss-ack ack_ms=%llu sample_ms=%llu "
                  "item428=%s status428=%d stop_bit=%d item435=%s status435=%d ready_bit=%d\n",
                  (unsigned long long)ackMs, (unsigned long long)now(),
                  mss_smp2p_state(hostStatus), hostStatus, hostStatus == QcomSmemOk ? (int)stop : -1,
                  mss_smp2p_state(status), status, status == QcomSmemOk ? (int)ready : -1);
            if (hostStatus == QcomSmemMissing && status == QcomSmemMissing)
                thorPublishMssStop();
        }
    } else if (!strcmp(result.state, "existing-open")) {
        // Both endpoints already completed this handshake. The locked check
        // preserves inherited items and only publishes into an empty link.
        thorPublishMssStop();
    }
    if (result.freshAck || !strcmp(result.state, "existing-open"))
        thorModemRequestLoadState(kThorMssChannel);
    else
        IOLog("THOR MODEM LOAD V186: request=not-sent state=aoss-channel-unavailable\n");
}

void thorPas4Probe()
{
    if (!pong_scm_call_lock()) {
        IOLog("THOR PAS4 V163: state=lock-unavailable\n");
        return;
    }
    const auto pil = [](uint32_t cmd) { return qcom_scm_fn(QCOM_SCM_SVC_PIL, cmd); };
    const auto availableCall = [](uint32_t target) {
        /* INFO receives the SiP owner and service/function identifier. The
         * SMCCC width bit is used only for the actual call. */
        return thorPas4ScmQuery(qcom_scm_fn(QCOM_SCM_SVC_INFO, QCOM_SCM_INFO_IS_CALL_AVAIL),
            target & ~QCOM_SCM_SMC64);
    };
    const uint32_t supportFn = pil(QCOM_SCM_PAS_IS_SUPPORTED);
    const auto availability = availableCall(supportFn);
    const bool checkSupport = thorPasQueryTrue(availability);
    auto last = availability;
    ThorPas4ScmResult modem{}, zap{};
    bool zapChecked = false;
    if (checkSupport) {
        last = modem = thorPas4ScmQuery(supportFn, 4);
        /* Thor has already used PAS13 for Adreno ZAP by this preflight. Its
         * support bit is a control for the PAS_IS_SUPPORTED result on PAS4. */
        if (!thorPasQueryPending(last)) {
            last = zap = thorPas4ScmQuery(supportFn, 13);
            zapChecked = true;
        }
    }
    const uint32_t commands[] = {
        QCOM_SCM_PAS_INIT_IMAGE, QCOM_SCM_PAS_MEM_SETUP,
        QCOM_SCM_PAS_AUTH_AND_RESET, QCOM_SCM_PAS_SHUTDOWN
    };
    ThorPas4ScmResult commandResults[sizeof(commands) / sizeof(commands[0])]{};
    unsigned checked = 0;
    /* Probe registration only. An interrupted or WAITQ result leaves a
     * secure session pending. This driver has no waitqueue IRQ owner. */
    for (uint32_t cmd : commands) {
        if (thorPasQueryPending(last)) {
            break;
        }
        last = commandResults[checked++] = availableCall(pil(cmd));
    }
    pong_scm_call_unlock();

    IOLog("THOR PAS4 V163: phase=availability x0=%lld x1=%llu state=%s\n",
        static_cast<long long>(availability.status), static_cast<unsigned long long>(availability.value),
        thorPasQueryState(availability, "available", "unavailable"));
    if (checkSupport) {
        IOLog("THOR PAS4 V163: phase=support x0=%lld x1=%llu state=%s\n",
            static_cast<long long>(modem.status), static_cast<unsigned long long>(modem.value),
            thorPasQueryState(modem, "bit-set", "bit-clear"));
    }
    if (zapChecked) {
        IOLog("THOR PAS V164: phase=support-control pas=13 x0=%lld x1=%llu state=%s\n",
            static_cast<long long>(zap.status), static_cast<unsigned long long>(zap.value),
            thorPasQueryState(zap, "bit-set", "bit-clear"));
    }
    for (unsigned i = 0; i < checked; ++i) {
        const auto result = commandResults[i];
        IOLog("THOR PAS V164: phase=method-availability svc=2 cmd=%u x0=%lld x1=%llu state=%s\n",
            commands[i], static_cast<long long>(result.status), static_cast<unsigned long long>(result.value),
            thorPasQueryState(result, "available", "unavailable"));
    }

    /* PAS13 authentication is a control for the support query, not for
     * admission of PAS4. Xiaomi's cape driver starts from its compatible
     * descriptor and the resource sequence, then actual PAS return codes. */
    const bool zapAuthenticated = pong_adreno_native_status && pong_adreno_native_status();
    const char *zapControl = !zapChecked ? "unqueried" :
        zapAuthenticated ? thorPasQueryState(zap, "authenticated-bit-set", "authenticated-bit-clear") :
        thorPasQueryState(zap, "bit-set-auth-unobserved", "bit-clear-auth-unobserved");
    bool allMethods = checked == sizeof(commands) / sizeof(commands[0]);
    for (unsigned i = 0; i < checked; ++i) {
        allMethods = allMethods && thorPasQueryTrue(commandResults[i]);
    }
    IOLog("THOR PAS V174: pas=4 support-indicator=%s pas13-control=%s "
        "methods=%s auth=not-attempted\n",
        checkSupport ? thorPasQueryState(modem, "bit-set", "bit-clear") : "unqueried",
        zapControl, allMethods ? "registered" : "incomplete");
}
}

extern "C" int pong_ufs_factory_nv(unsigned, uint64_t, void *, uint32_t, uint64_t *)
    __attribute__((weak_import));

/* Verify the addresses a modem consumer would use without mapping or
 * sharing them. Probe one block at either end of every factory NV slot.
 * The same partition-sized query and read ABI feeds Pong's RAM shadow. */
extern "C" void pong_thor_rmtfs_preflight(void)
{
    uint64_t metadata = 0, rmtfs = 0;
    const bool metadataReady = PongLowDma::modemMetadataAddress(metadata);
    const bool rmtfsReady = PongLowDma::rmtfsAddress(rmtfs);
    if (!metadataReady || !rmtfsReady) {
        IOLog("THOR RMTFS V162: state=dma-unavailable metadata=%u rmtfs=%u\n",
            unsigned(metadataReady), unsigned(rmtfsReady));
        return;
    }
    IOLog("THOR RMTFS V162: state=dma-admitted metadata=0x%llx rmtfs=0x%llx\n",
        static_cast<unsigned long long>(metadata), static_cast<unsigned long long>(rmtfs));
    if (!pong_ufs_factory_nv) {
        IOLog("THOR RMTFS V162: state=ufs-unavailable\n");
        return;
    }
    constexpr uint64_t MiB = 1024 * 1024;
    constexpr uint64_t expected[] = {8 * MiB, 8 * MiB, 8 * MiB, MiB};
    constexpr uint32_t blockBytes = 4096;
    auto *scratch = static_cast<uint8_t *>(IOMallocData(blockBytes));
    if (!scratch) {
        IOLog("THOR RMTFS V162: state=allocation-failed\n");
        return;
    }

    unsigned complete = 0;
    for (unsigned slot = 0; slot < sizeof(expected) / sizeof(expected[0]); ++slot) {
        uint64_t bytes = 0;
        const int geometry = pong_ufs_factory_nv(slot, 0, nullptr, 0, &bytes);
        if (geometry || bytes != expected[slot]) {
            IOLog("THOR RMTFS V162: state=geometry-failed slot=%u status=%d bytes=%llu\n",
                slot, geometry, static_cast<unsigned long long>(bytes));
            break;
        }

        const uint64_t offsets[] = {0, bytes - blockBytes};
        bool readable = true;
        for (const uint64_t offset : offsets) {
            uint64_t observed = 0;
            const int status = pong_ufs_factory_nv(slot, offset, scratch, blockBytes, &observed);
            bzero(scratch, blockBytes);
            if (status || observed != bytes) {
                IOLog("THOR RMTFS V162: state=read-failed slot=%u offset=%llu status=%d bytes=%llu\n",
                    slot, static_cast<unsigned long long>(offset), status,
                    static_cast<unsigned long long>(observed));
                readable = false;
                break;
            }
        }
        if (!readable) {
            break;
        }
        ++complete;
        IOLog("THOR RMTFS V162: state=slot-verified slot=%u bytes=%llu sample_bytes=%u\n",
            slot, static_cast<unsigned long long>(bytes), 2 * blockBytes);
    }
    IOFreeData(scratch, blockBytes);
    if (complete == sizeof(expected) / sizeof(expected[0])) {
        IOLog("THOR RMTFS V162: state=read-only-preflight-pass slots=%u\n", complete);
        thorPas4Probe();
        thorModemPowerPreflight();
        thorModemAossPreflight();
        thorModemAossOpenChannel();
    }
}

/* Qualcomm hardware uses the same APPS token for all AP threads. */
extern "C" bool pong_smem_lock(volatile uint32_t *mutex)
{
    initLock(&smemLock);
    IOLock *local = __atomic_load_n(&smemLock, __ATOMIC_ACQUIRE);
    if (!local || !mutex) return false;
    IOLockLock(local);
    for (unsigned i = 0; i < 1000; ++i) {
        if (*mutex == 0) {
            *mutex = 1;
            __asm__ volatile("dsb sy" ::: "memory");
            if (*mutex == 1) {
                __asm__ volatile("dmb osh" ::: "memory");
                return true;
            }
        }
        IODelay(10);
    }
    IOLockUnlock(local);
    return false;
}

extern "C" void pong_smem_unlock(volatile uint32_t *mutex)
{
    __asm__ volatile("dsb osh" ::: "memory");
    *mutex = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    IOLockUnlock(smemLock);
}

extern "C" void pong_rpmh_init(void) {
    initLock(&powerLock); initLock(&smmuLeaseLock);
}
extern "C" bool pong_rpmh_vote(uint32_t address, uint32_t value) {
    pong_rpmh_init();
    if (!powerLock) return false;
    IOLockLock(powerLock);
    bool ok = modemArc.legacy(address, value, [](uint32_t addr, uint32_t level) {
        return mapped() && rawVote(addr, level);
    });
    IOLockUnlock(powerLock);
    return ok;
}
extern "C" bool pong_smmu_lease_lock(void) {
    pong_rpmh_init();
    if (!smmuLeaseLock) return false;
    IOLockLock(smmuLeaseLock);
    return true;
}
extern "C" void pong_smmu_lease_unlock(void) {
    if (smmuLeaseLock) IOLockUnlock(smmuLeaseLock);
}

/* A suspended/interrupted secure transaction owns its session across
 * resumes. Serialize the complete GPU/ADSP call, never individual SMCs. */
extern "C" bool pong_scm_call_lock(void) {
    initLock(&scmCallLock);if(!scmCallLock)return false;
    IOLockLock(scmCallLock);return true;
}
extern "C" void pong_scm_call_unlock(void) {
    if(scmCallLock)IOLockUnlock(scmCallLock);
}

#include "ThorPas4Kernel.inc"
