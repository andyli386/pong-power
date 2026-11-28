// SPDX-License-Identifier: BSD-2-Clause-Patent
// Same PAS thread, secure-call gate, AOSS mailbox and WAITQ/IRQ owner as PAS4.
#include "ThorPas1Boot.h"
extern "C" bool pmap_pong_pa_valid(uint64_t);
extern "C" int pong_thor_adsp_read_metadata(void *,uint32_t) __attribute__((weak_import));
extern "C" int pong_thor_adsp_load_firmware(uint64_t,uint64_t,ThorPas4Write,void *) __attribute__((weak_import));
extern "C" int pong_thor_adsp_prepare_cold(void) __attribute__((weak_import));
extern "C" int pong_thor_adsp_edge_state(void) __attribute__((weak_import));
extern "C" bool pong_thor_adsp_proxy_handover(void) __attribute__((weak_import));
extern "C" void pong_thor_adsp_ready_notify(void) __attribute__((weak_import));
static IOBufferMemoryDescriptor *adspMetadataOwner;
struct PasAdspOps {
    uint64_t metadataPhys{};
    bool loadActive{}, initIssued{}, prepared{}, authConfirmed{}, uncertain{}, waitingHandover{}, proxyReleased{};
    IOBufferMemoryDescriptor *descriptor{};
    IOMemoryMap *ipcc{};
    bool inputs() {
        if (!pasGlinkFlag("thor-adsp-pas1") || adspMetadataOwner || thorAossUsesAdspOwner() || !pasBoardWindow() || !powerLock ||
            !pong_thor_adsp_read_metadata || !pong_thor_adsp_load_firmware ||
            !pong_thor_adsp_prepare_cold || !pong_thor_adsp_edge_state || !pong_thor_adsp_proxy_handover || !pong_thor_adsp_ready_notify) return false;
        // Test every physical page against XNU's actual sparse bank list.
        for (uint64_t off=0;off<ThorPas1::Bytes;off+=4096)
            if (pmap_pong_pa_valid(ThorPas1::Base+off)) return false;
        bool admitted=false;
        IOLockLock(powerLock);
        const auto &a=adspRails[0], &b=adspRails[1];
        // Match both real regulator-specific level tables before any write.
        admitted=a.address && b.address && a.address!=b.address &&
                 !modemArc.find(a.address) && !modemArc.find(b.address) &&
                 a.corner>0 && b.corner>0 && a.highest>=a.corner && a.highest<=15 &&
                 b.highest>=b.corner && b.highest<=15 &&
                 modemArc.retainedMask()==ThorModemArc::allRetained;
        IOLockUnlock(powerLock);
        if (!admitted) return false;
        ipcc=thorMapModemRange(0x0ed18000,0x1000);
        return ipcc && ipcc->getVirtualAddress();
    }
    bool metadata() {
        constexpr unsigned bytes=ThorPas1::AllocationBytes;
        descriptor=IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                    IOOptionBits(kIODirectionInOut)|kIOMemoryHostPhysicallyContiguous,bytes,0xfffff000ULL);
        if (!descriptor || descriptor->prepare()!=kIOReturnSuccess) return false;
        prepared=true;
        IOByteCount length=0;
        metadataPhys=descriptor->getPhysicalSegment(0,&length,kIOMemoryMapperNone);
        void *dst=descriptor->getBytesNoCopy();
        if (!dst || !metadataPhys || (metadataPhys&4095) || length<bytes ||
            metadataPhys>0x100000000ULL-bytes || !pmap_pong_pa_valid(metadataPhys) ||
            !pmap_pong_pa_valid(metadataPhys+bytes-4096)) return false;
        bzero(dst,bytes);
        const int rc=pong_thor_adsp_read_metadata(dst,ThorPas1::MetadataBytes);
        if (rc) { IOLog("THOR PAS1 V226: metadata_errno=%d\n",rc); return false; }
        for (unsigned i=0;i<bytes;i+=64)
            __asm__ volatile("dc cvac,%0"::"r"(static_cast<uint8_t *>(dst)+i):"memory");
        __asm__ volatile("dsb sy" ::: "memory");
        return true;
    }
    bool prepare() { return pong_thor_adsp_prepare_cold()==0 && cold(); }
    bool cold() {
        const bool owned=pong_thor_adsp_edge_state()==0;
        if (!owned && loadActive) uncertain=true; // Remote changed owner before our AUTH.
        return owned;
    }
    bool on() {
        static constexpr char packet[64]="{class: image, res: load_state, name: adsp, val: on}";
        bool sent=false;const char *rc=thorAossRequest(packet,sent);
        if (rc) IOLog("THOR PAS1 V226: load_on=%s published=%u\n",rc,unsigned(sent));
        // An unexpected acknowledgment after publication retains the transaction.
        // Sending OFF here could overtake the pending ON.
        if (rc && sent) uncertain=true;
        loadActive=!rc;return loadActive;
    }
    bool rails() {
        // v228: the order upstream Pong and Fold 2 verify for cape-adsp-pas, and the
        // one the modem's CX/MSS/XO floors already use here: one write per rail with
        // the highest legal ARC row, and no read. v226/v227 first read each rail
        // through a scoped TCS transaction, which may retire only on its TCS interrupt
        // status; only ACTIVE0 has that interrupt enabled on this board, so the read
        // always timed out ("response-timeout-retained"), the entry it left armed
        // quarantined lcx.lvl, and ADSP stopped before PAS_INIT_IMAGE on every boot.
        // LCX/LMX are shared rails: ARC takes the maximum of all voters, so this
        // boot-lifetime vote never lowers anything and nothing needs restoring.
        IOLockLock(powerLock);
        bool held=mapped();
        unsigned corner[2]{},top[2]{};
        for (unsigned i=0;held && i<2;++i) {
            const auto &r=adspRails[i];
            corner[i]=unsigned(r.corner);top[i]=unsigned(r.highest);
            held=rawVote(r.address,top[i]);
        }
        IOLockUnlock(powerLock);
        IOLog("THOR PAS1 V228: rails=%u lcx=%u/%u lmx=%u/%u retained=1 xo=pas4-retained\n",
              unsigned(held),corner[0],top[0],corner[1],top[1]);
        return held;
    }
    void releaseProxy() {
        // No baseline was read, so there is none to put back. A zero vote here would
        // drive the shared LCX/LMX parents below what the GPU and modem already hold.
        proxyReleased=true;
        IOLog("THOR PAS1 V228: proxy_retained=1\n");
    }
    bool command(unsigned id,Args args) {
        const auto r=ThorPas4::transact(args,pasInvoke,pasWait,pasSignal,[]{ IOSleep(30); });
        IOLog("THOR PAS1 V226: cmd=%u smc=%lld service=%lld\n",id,(long long)r.status,(long long)r.value);
        uncertain=r.status!=0;
        return !r.status && !r.value;
    }
    bool init() {
        initIssued=true;adspMetadataOwner=descriptor;
        return command(QCOM_SCM_PAS_INIT_IMAGE,{qcom_scm_fn(QCOM_SCM_SVC_PIL,QCOM_SCM_PAS_INIT_IMAGE),
                       qcom_scm_args(2,QCOM_SCM_VAL,QCOM_SCM_RW,0),1,metadataPhys,0});
    }
    bool setup() {
        return command(QCOM_SCM_PAS_MEM_SETUP,{qcom_scm_fn(QCOM_SCM_SVC_PIL,QCOM_SCM_PAS_MEM_SETUP),
                       qcom_scm_args(3,QCOM_SCM_VAL,QCOM_SCM_VAL,QCOM_SCM_VAL),1,ThorPas1::Base,ThorPas1::Bytes});
    }
    bool load() {
        PasWindow window{};window.base=ThorPas1::Base;window.capacity=ThorPas1::Bytes;
        const int rc=pong_thor_adsp_load_firmware(window.base,window.capacity,pasStore,&window);
        __asm__ volatile("dsb sy" ::: "memory");
        if (window.map) window.map->release();
        IOLog("THOR PAS1 V226: segments_errno=%d file=%llu zero=%llu\n",rc,
              (unsigned long long)window.file,(unsigned long long)window.zero);
        return !rc && window.file && window.zero;
    }
    bool auth() {
        authConfirmed=command(QCOM_SCM_PAS_AUTH_AND_RESET,ThorPas4::authAndReset(1));
        return authConfirmed;
    }
    bool ready() {
        // Notify LPASS of our published SMP2P descriptor. Do not drain IPCC
        // interrupts or consume GLINK VERSION on the battery worker's edge.
        auto send=reinterpret_cast<volatile uint32_t *>(ipcc->getVirtualAddress()+QCOM_IPCC_SEND);
        __asm__ volatile("dsb oshst" ::: "memory");
        *send=qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS,QCOM_IPCC_SIGNAL_SMP2P);
        __asm__ volatile("dsb oshst" ::: "memory");
        uint64_t until=0;clock_interval_to_deadline(5,NSEC_PER_SEC,&until);
        int state;bool handover=false;
        do {
            state=pong_thor_adsp_edge_state();
            handover|=pong_thor_adsp_proxy_handover();
            if (state==1) {
                // A startup proxy may be released only if LPASS took over.
                // If this trial never raised a rail, the inherited AP vote suffices.
                IOLockLock(powerLock);
                const bool raised=adspProxy.raised();
                IOLockUnlock(powerLock);
                if (handover || !raised) return true;
                if (!waitingHandover) {
                    waitingHandover=true;clock_interval_to_deadline(5,NSEC_PER_SEC,&until);
                }
            }
            if (state==2) break;
            IOSleep(20);
        } while(mach_absolute_time()<until);
        IOLog("THOR PAS1 V226: ready_edge=%d handover=%u\n",state,unsigned(handover));
        return false;
    }
    void notify() { releaseProxy();pong_thor_adsp_ready_notify(); }
    void finish(bool live) {
        if (!live && authConfirmed && !uncertain) {
            const bool stopped=command(QCOM_SCM_PAS_SHUTDOWN,
                {qcom_scm_fn(QCOM_SCM_SVC_PIL,QCOM_SCM_PAS_SHUTDOWN),qcom_scm_args(1,QCOM_SCM_VAL,0,0),1,0,0});
            if (stopped) authConfirmed=false;
            IOLog("THOR PAS1 V226: shutdown_confirmed=%u\n",unsigned(stopped));
        }
        if (!live && !uncertain && !authConfirmed && loadActive) {
            releaseProxy();
            static constexpr char off[64]="{class: image, res: load_state, name: adsp, val: off}";
            bool sent=false;const char *rc=thorAossRequest(off,sent);
            IOLog("THOR PAS1 V226: rollback_load=%s published=%u\n",rc?rc:"off",unsigned(sent));
        }
        if (!initIssued && descriptor) {
            if (prepared) descriptor->complete();
            descriptor->release();
        }
        if (!live && (uncertain || authConfirmed))
            IOLog("THOR PAS1 V226: cleanup=retained uncertain=%u auth_confirmed=%u\n",
                  unsigned(uncertain),unsigned(authConfirmed));
        if (ipcc) ipcc->release();
    }
};
static void pasStartAdsp()
{
    PasAdspOps ops{};
    const auto stage=ThorPas1::start(ops);
    static const char *const states[]={"inputs","metadata","cold-prepare","load-on","rails","cold-pre-init",
                                       "init","setup","segments","cold-pre-auth","auth","ready-timeout-or-fatal","ready"};
    IOLog("THOR PAS1 V226: final=%s\n",states[unsigned(stage)]);
    ops.finish(stage==ThorPas1::Stage::Live);
}
