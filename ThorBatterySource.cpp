// SPDX-License-Identifier: BSD-2-Clause-Patent
// Thor's APSS/ADSP private SMEM edge, as described by cape-adsp-pas in the shipping DT.
// A bounded, nonblocking boot probe never loads firmware or resets an existing AP edge.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/c++/OSDictionary.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include "PongPlatformResources.h"
#include "QcomGlink.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "ThorBatteryReading.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void ThorBatteryStaticInit();
extern "C" void thor_wifi_power_source(void);
using ThorGauge::Cycle;

class ThorBatterySource : public IOPMPowerSource {
    OSDeclareDefaultStructors(ThorBatterySource)
    void clearOptional(const OSSymbol *key) {
        if (!properties->getObject(key)) return;
        properties->removeObject(key);
        removeProperty(key);
        settingsChangedSinceUpdate = true;
    }
public:
    void apply(const Cycle &s) {
        setBatteryInstalled(true);
        setMaxCapacity(100);
        setCurrentCapacity(s.percent());
        if (s.has(ThorGauge::Status) && s.values[ThorGauge::Status] != 0)
            setIsCharging(s.values[ThorGauge::Status] == 1);
        else clearOptional(chargingKey);
        // Thor can charge wirelessly. USB online=0 cannot establish that every
        // charging input is absent. Charging itself proves a connected supply.
        if ((s.has(ThorGauge::UsbOnline) && s.values[ThorGauge::UsbOnline]) ||
            (s.has(ThorGauge::Status) && s.values[ThorGauge::Status]==1)) setExternalConnected(true);
        else clearOptional(externalConnectedKey);
        updateStatus();
    }
};
OSDefineMetaClassAndStructors(ThorBatterySource, IOPMPowerSource)

namespace {
constexpr uint32_t smemBytes = 0x200000;
uint32_t prepared, coldReleased;
QcomAdspColdOwner coldOwner{};
IOMemoryMap *coldMap;
QcomSmem coldSmem{};
struct Edge {
    QcomSmem smem{};
    QcomGlink link{};
    QcomGlinkChannel *channel = nullptr;
    uint8_t intents[4*1024] = {};
    IOMemoryMap *smemMap = nullptr, *ipccMap = nullptr;
    ThorBatterySource *battery = nullptr;
    bool down = false;
    Cycle cycle{};
    uint32_t peerBits = 0, found = 0;
    bool checkedGlink = false;
    QcomGlinkChannel *audio = nullptr;
    uint8_t audioIntents[20*512] = {};
    unsigned audioPackets = 0;
    uint64_t audioUpAtUs = 0, audioFirstUs = 0;
} edge;

// v230: diagnostic only. Once its audio services are up, the ADSP opens
// adsp_apps (GPR: SPF, APM, PRM) towards the AP. Listen on the same edge with
// the channel's own intents (0x200 x 0x14 in the stock DT) and record when the
// service appears and what it sends first. Nothing is answered, so no graph,
// clock or DMA request is ever made.
static uint64_t audioUs() { uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000; }
void audioState(void *, QcomGlinkChannel *, int up) {
    const uint64_t at = audioUs();
    if (up && !edge.audioUpAtUs) edge.audioUpAtUs = at;
    IOLog("THOR AUDIO V230: adsp_apps %s at_us=%llu since_up_us=%llu packets=%u\n",
          up ? "up" : "down", (unsigned long long)at,
          (unsigned long long)(edge.audioUpAtUs ? at - edge.audioUpAtUs : 0), edge.audioPackets);
}
void audioReceive(void *, QcomGlinkChannel *, const uint8_t *p, uint32_t bytes) {
    ++edge.audioPackets;
    if (!edge.audioFirstUs) edge.audioFirstUs = audioUs();
    if (edge.audioPackets > 16) return;
    char hex[3 * 32 + 1] = "";
    unsigned n = 0;
    for (unsigned i = 0; i < bytes && i < 32; ++i) n += snprintf(hex + n, sizeof hex - n, "%02x", p[i]);
    IOLog("THOR AUDIO V230: packet=%u bytes=%u since_up_us=%llu data=%s\n", edge.audioPackets, bytes,
          (unsigned long long)(audioUs() - edge.audioUpAtUs), hex);
}

IOMemoryMap *map(uint64_t pa, uint32_t bytes) {
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, bytes);
    if (!mem) return nullptr;
    auto result = mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    mem->release();
    return result;
}
bool item(const QcomSmemPartition &p, uint16_t id, uint32_t &offset, uint32_t &bytes) {
    if (qcom_smem_find_stable(&edge.smem, &p, id, &offset, &bytes)) return false;
    return !(offset & 3) && offset >= p.offset && offset < smemBytes &&
        bytes <= smemBytes-offset && offset-p.offset <= p.size && bytes <= p.size-(offset-p.offset);
}
bool inbound(const QcomSmemPartition &p) {
    uint32_t at, bytes;
    if (!item(p,443,at,bytes) || bytes < 20) return false;
    QcomSmp2p peer{};
    peer.in = reinterpret_cast<volatile uint32_t *>(edge.smem.base + at);
    if (qcom_smp2p_check_in(peer.in,0,2) || (peer.in[3] & 0xffffu) > (bytes-20)/20) return false;
    const int idx = qcom_smp2p_find_in(&peer,"slave-kernel");
    if (idx < 0) return false;
    edge.peerBits = qcom_smp2p_in_value(&peer,idx);
    return (edge.peerBits & 0x8b) == 2; // READY and no fatal/stop/shutdown ACK
}
void doorbell(void *) {
    auto regs = reinterpret_cast<volatile uint32_t *>(edge.ipccMap->getVirtualAddress());
    regs[QCOM_IPCC_SEND/4] = qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS,QCOM_IPCC_SIGNAL_GLINK_QMP);
    __asm__ volatile("dsb oshst" ::: "memory");
}
void state(void *, QcomGlinkChannel *, int up) { if (!up) edge.down = true; }
void receive(void *, QcomGlinkChannel *, const uint8_t *p, uint32_t bytes) { edge.cycle.answer(p,bytes); }

bool firstFrame(uint32_t descAt, uint32_t rxAt, uint32_t rxBytes) {
    volatile uint32_t *words = reinterpret_cast<volatile uint32_t *>(edge.smem.base+descAt);
    const uint32_t d[4] = {words[0],words[1],words[2],words[3]};
    __asm__ volatile("dmb oshld" ::: "memory");
    return ThorGauge::initialVersion(d,0x4000,rxBytes,qcom_smem_read32(&edge.smem,rxAt));
}
// The descriptor and inbound FIFO are established by the ready peer on
// some boots. The outbound 16 KiB FIFO is AP-owned. Allocate only when the
// remote has actually offered a fresh VERSION and no AP indices are in use.
bool ensureTx(const QcomSmemPartition &p, uint32_t descAt, uint32_t rxAt, uint32_t &txAt) {
    IOMemoryMap *lockMap = map(0x1f43000,0x1000); // Thor TCSR mutex 3
    if (!lockMap) return false;
    auto mutex = reinterpret_cast<volatile uint32_t *>(lockMap->getVirtualAddress());
    uint32_t bytes = 0;
    bool ok = false;
    if (pong_smem_lock(mutex)) {
        QcomSmemPartition locked{};
        uint32_t desc = 0, rx = 0, descBytes = 0, rxBytes = 0;
        const bool same = !qcom_smem_partition(&edge.smem,0,2,&locked) &&
            locked.offset == p.offset && locked.size == p.size && inbound(locked) &&
            item(locked,478,desc,descBytes) && desc == descAt && descBytes >= 16 &&
            item(locked,480,rx,rxBytes) && rx == rxAt && rxBytes == 0x4000 &&
            firstFrame(desc,rx,rxBytes);
        if (same) {
            int rc = qcom_smem_find_stable(&edge.smem,&locked,479,&txAt,&bytes);
            if (rc == QcomSmemMissing)
                rc = qcom_smem_alloc(&edge.smem,&locked,479,0x4000);
            if (!rc || rc == QcomSmemExists)
                ok = item(locked,479,txAt,bytes) && bytes == 0x4000;
        }
        pong_smem_unlock(mutex);
    }
    lockMap->release();
    return ok;
}
bool connect(const QcomSmemPartition &p) {
    uint32_t pos[3] = {}, bytes[3] = {};
    edge.checkedGlink = true;
    edge.found = 0;
    for (unsigned i=0; i<3; ++i)
        if (item(p,uint16_t(478+i),pos[i],bytes[i])) edge.found |= 1u << i;
    uint32_t preparation=__atomic_load_n(&prepared,__ATOMIC_ACQUIRE);
    if (preparation==1) return false;
    const bool owned = preparation==2;
    if (owned) {
        if (!__atomic_load_n(&coldReleased,__ATOMIC_ACQUIRE) ||
            (edge.found & 3)!=3 || pos[0]!=coldOwner.items[1] || pos[1]!=coldOwner.items[2] ||
            qcom_smem_adsp_edge_state(&coldSmem,&coldOwner)!=1 || bytes[0]!=32 ||
            bytes[1]!=0x4000 || ((edge.found&4) && bytes[2]!=0x4000)) return false;
        volatile uint32_t *cur=reinterpret_cast<volatile uint32_t *>(edge.smem.base+pos[0]);
        if (cur[0] || cur[1] || cur[2] || cur[3]>=0x4000 || (cur[3]&7)) return false;
    } else {
        if ((edge.found & 5) != 5 || bytes[0] < 16 || bytes[2]!=0x4000 ||
            !firstFrame(pos[0],pos[2],bytes[2])) return false;
        if (!(edge.found & 2)) {
            if (!ensureTx(p,pos[0],pos[2],pos[1])) return false;
            bytes[1] = 0x4000;
            edge.found |= 2;
        }
        if (bytes[1]!=0x4000 || !firstFrame(pos[0],pos[2],bytes[2])) return false;
    }
    edge.ipccMap = map(0xed18000,0x1000);
    if (!edge.ipccMap) return false;
    auto desc = reinterpret_cast<volatile uint32_t *>(edge.smem.base + pos[0]);
    QcomGlinkFifo tx{desc+1,desc,edge.smem.base+pos[1],bytes[1]};
    QcomGlinkFifo rx{desc+3,desc+2,(edge.found&4) ? edge.smem.base+pos[2] : nullptr,bytes[2]};
    qcom_glink_init(&edge.link,tx,rx,doorbell,nullptr);
    const QcomGlinkClient client{state,receive};
    edge.channel = qcom_glink_channel(&edge.link,"PMIC_RTR_ADSP_APPS",1024,4,edge.intents,&client,nullptr,0);
    if (!edge.channel) return false;
    static const QcomGlinkClient audioClient{audioState,audioReceive};
    edge.audio = qcom_glink_channel(&edge.link,"adsp_apps",512,20,edge.audioIntents,&audioClient,nullptr,0);
    IOLog("THOR AUDIO V230: adsp_apps listener %s\n", edge.audio ? "armed" : "unavailable");
    return true;
}
bool startClass() {
    void *module = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!module) return false;
    ThorBatteryStaticInit();
    return OSMetaClass::postModLoad(module) == 0;
}
void withdraw() {
    if (!edge.battery) return;
    edge.battery->terminate();
    edge.battery->release();
    edge.battery = nullptr;
}
bool publish() {
    if (!edge.cycle.measured()) { withdraw(); return false; }
    const bool first = !edge.battery;
    if (first) {
        static bool initialized, ready;
        if (!initialized) { ready = startClass(); initialized = true; }
        if (!ready) return false;
        auto *b = OSTypeAlloc(ThorBatterySource);
        auto *provider = IOService::getPlatform();
        if (!b || !provider || !b->init() || !b->attach(provider)) {
            if (b) b->release();
            return false;
        }
        edge.battery = b;
        b->setName("ThorBattery");
    }
    edge.battery->apply(edge.cycle);
    if (first) {
        edge.battery->registerService();
        IOLog("THOR BATTERY V226: published source=pmic-glink percent=%u\n",edge.cycle.percent());
        thor_wifi_power_source();   // v240: wifid starts after this
    }
    return true;
}
void runSession() {
    edge.smemMap = map(0x80900000,smemBytes);
    if (!edge.smemMap) { IOLog("THOR BATTERY V226: no SMEM mapping\n"); return; }
    edge.smem = {reinterpret_cast<volatile uint8_t *>(edge.smemMap->getVirtualAddress()),smemBytes};
    QcomSmemPartition p{};
    bool connected = false;
    int partition = 0;
    for (unsigned i=0; i<31 && !connected; ++i) {
        partition = qcom_smem_partition(&edge.smem,0,2,&p);
        if (!partition && inbound(p)) connected = connect(p);
        if (!connected && i!=30) IOSleep(1000);
    }
    IOLog("THOR BATTERY V226: edge=%u partition=%d slave=%#x glink_checked=%u glink_items=%#x\n",
          unsigned(connected),partition,edge.peerBits,unsigned(edge.checkedGlink),edge.found);
    const char *reason = "no-adsp-edge";
    unsigned idle = 0, disabled = 0;
    // No transaction ID in this PMIC protocol. After a timeout, close the
    // session on a mandatory timeout. Retire an unanswered optional field for
    // this channel lifetime: its distinct opcode/property can never match again.
    while (connected && !edge.down && inbound(p)) {
        if (!edge.link.rx.data) {
            uint32_t rx,bytes;
            if (item(p,480,rx,bytes)) {
                if (bytes!=0x4000) { reason="invalid-rx-size"; break; }
                qcom_glink_set_rx(&edge.link,edge.smem.base+rx,bytes);
            }
        }
        if (qcom_glink_poll(&edge.link)<0) { reason="invalid-frame"; break; }
        if (edge.down) { reason="channel-closed"; break; }
        edge.cycle.skipDisabled(disabled);
        if (edge.channel->up && edge.cycle.cursor == ThorGauge::FieldCount) {
            publish();
            edge.cycle = {};
            idle = 0;
            // Keep servicing the link between publishes: the ADSP's open request
            // and GPR packets arrive on this edge at any time.
            bool alive = true;
            for (unsigned k = 0; k < 100 && alive && inbound(p); ++k) {
                if (qcom_glink_poll(&edge.link) < 0 || edge.down) alive = false;
                else IOSleep(100);
            }
            if (!alive) { reason = edge.down ? "channel-closed" : "invalid-frame"; break; }
            continue;
        }
        if (edge.channel->up && !edge.cycle.sent) {
            uint32_t request[6];
            edge.cycle.request(request);
            if (qcom_glink_send(&edge.link,edge.channel,request,sizeof(request)) == QcomGlinkOk) {
                edge.cycle.sent = true;
                idle = 0;
            }
        }
        if (++idle >= 150) {
            if (edge.channel->up && edge.cycle.retireOptional(disabled)) { idle=0; continue; }
            reason="peer-timeout";
            break;
        }
        IOSleep(20);
    }
    withdraw();
    IOLog("THOR BATTERY V226: stop=%s peer=%#x published=0\n",reason,edge.peerBits);
    OSSafeReleaseNULL(edge.ipccMap);
    OSSafeReleaseNULL(edge.smemMap);
}
uint32_t generations, running;
void startWorker();
void worker(void *,wait_result_t) {
    unsigned generation=__atomic_load_n(&generations,__ATOMIC_ACQUIRE);
    runSession();
    bzero(&edge,sizeof(edge));
    __atomic_store_n(&running,0,__ATOMIC_RELEASE);
    if (__atomic_load_n(&generations,__ATOMIC_ACQUIRE)!=generation) startWorker();
}
void startWorker() {
    uint32_t expected=0;
    if (!__atomic_compare_exchange_n(&running,&expected,1,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)) return;
    thread_t thread=nullptr;
    if (kernel_thread_start(worker,nullptr,&thread)==KERN_SUCCESS) thread_deallocate(thread);
    else { __atomic_store_n(&running,0,__ATOMIC_RELEASE); IOLog("THOR BATTERY V226: worker unavailable\n"); }
}
void requestWorker() {
    __atomic_add_fetch(&generations,1,__ATOMIC_ACQ_REL);
    startWorker();
}
}
extern "C" void thor_battery_start() {
    static uint32_t once;
    if (__atomic_exchange_n(&once,1,__ATOMIC_ACQ_REL)) return;
    char board[16]={};
    if (PE_parse_boot_argn("arp0",board,sizeof(board)) && !strcmp(board,"thor")) requestWorker();
}
extern "C" int pong_thor_adsp_prepare_cold() {
    uint32_t expected=0;
    if (!__atomic_compare_exchange_n(&prepared,&expected,1,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)) return -1;
    int rc=QcomSmemBadPartition;
    coldMap=map(0x80900000,smemBytes);
    IOMemoryMap *lockMap=map(0x1f43000,0x1000);
    if (coldMap && lockMap) {
        coldSmem={reinterpret_cast<volatile uint8_t *>(coldMap->getVirtualAddress()),smemBytes};
        auto mutex=reinterpret_cast<volatile uint32_t *>(lockMap->getVirtualAddress());
        if (pong_smem_lock(mutex)) {
            rc=qcom_smem_adsp_prepare_cold(&coldSmem,&coldOwner);
            if (!rc) rc=qcom_smem_adsp_edge_state(&coldSmem,&coldOwner);
            pong_smem_unlock(mutex);
        }
    }
    OSSafeReleaseNULL(lockMap);
    if (rc) OSSafeReleaseNULL(coldMap);
    __atomic_store_n(&prepared,rc ? 3u : 2u,__ATOMIC_RELEASE);
    IOLog("THOR ADSP EDGE V227: present=%#x blocker=%u sizes=%u/%u/%u/%u/%u\n",
          coldOwner.present,coldOwner.blocker,coldOwner.sizes[0],coldOwner.sizes[1],
          coldOwner.sizes[2],coldOwner.sizes[3],coldOwner.sizes[4]);
    IOLog("THOR BATTERY V226: prepared-cold-edge=%d\n",rc);
    return rc;
}
extern "C" int pong_thor_adsp_edge_state() {
    if (__atomic_load_n(&prepared,__ATOMIC_ACQUIRE)!=2) return QcomSmemInvalidSignal;
    return qcom_smem_adsp_edge_state(&coldSmem,&coldOwner);
}
extern "C" bool pong_thor_adsp_proxy_handover() {
    return __atomic_load_n(&prepared,__ATOMIC_ACQUIRE)==2 && qcom_smem_adsp_handover(&coldSmem,&coldOwner);
}
extern "C" void pong_thor_adsp_ready_notify() {
    if (pong_thor_adsp_edge_state()!=1) return;
    __atomic_store_n(&coldReleased,1,__ATOMIC_RELEASE);
    requestWorker();
}
