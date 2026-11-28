// SPDX-License-Identifier: BSD-2-Clause-Patent
// The one-shot PAS owner has a separate worker for sampling. The owner's
// READY/STOP/SHUTDOWN path only publishes a phase and never waits for it.
enum class GlinkPhase : unsigned { BeforeReady, Ready, StopRequested, Shutdown };
struct GlinkObservation {
    uint64_t ticks;
    GlinkPhase phase;
    int rc;
    QcomMssGlinkSample data;
};
static GlinkObservation glinkCold, glinkLive[2];
static unsigned glinkPublished;
static unsigned glinkObservedPhase;
static bool glinkWorkerStarted;

static void pasGlinkPhase(GlinkPhase stage)
{
    __atomic_store_n(&glinkObservedPhase,unsigned(stage),__ATOMIC_RELEASE);
}
static GlinkPhase pasReadGlinkPhase()
{
    return static_cast<GlinkPhase>(__atomic_load_n(&glinkObservedPhase,__ATOMIC_ACQUIRE));
}
static GlinkObservation pasGlinkTake(IOMemoryMap *map,GlinkPhase stage)
{
    GlinkObservation record{};
    record.phase = stage;
    record.ticks = mach_absolute_time();
    const QcomSmem s{reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()),0x200000};
    record.rc = qcom_smem_mss_glink_snapshot(&s,&record.data);
    return record;
}
static void pasGlinkObserve(void *arg,wait_result_t)
{
    auto map = static_cast<IOMemoryMap *>(arg);
    uint64_t deadline;
    clock_interval_to_deadline(10,NSEC_PER_SEC,&deadline);
    unsigned captured = 0;
    while (captured < 2 && mach_absolute_time() < deadline) {
        const auto stage = pasReadGlinkPhase();
        if (stage == GlinkPhase::Shutdown) break;
        if (stage != GlinkPhase::BeforeReady) {
            auto record = pasGlinkTake(map,stage);
            if (stage == pasReadGlinkPhase()) {
                glinkLive[captured++] = record;
                __atomic_store_n(&glinkPublished,captured,__ATOMIC_RELEASE);
            }
        }
        if (captured < 2) IOSleep(5);
    }
    map->release();
}
static void pasGlinkBegin(IOMemoryMap *map)
{
    glinkCold = pasGlinkTake(map,GlinkPhase::BeforeReady);
    map->retain();
    thread_t thread;
    glinkWorkerStarted = kernel_thread_start(pasGlinkObserve,map,&thread) == KERN_SUCCESS;
    if (glinkWorkerStarted) thread_deallocate(thread);
    else map->release();
}
static void pasGlinkLog(const GlinkObservation &o)
{
    const auto &x = o.data;
    const char *phase = o.phase == GlinkPhase::Ready ? "ready" :
                        o.phase == GlinkPhase::StopRequested ? "stop-path" : "pre-auth";
    if (o.rc) {
        IOLog("THOR MSS GLINK OBS: phase=%s ticks=%llu rc=%d\n",phase,o.ticks,o.rc);
        return;
    }
    IOLog("THOR MSS GLINK OBS: phase=%s ticks=%llu rc=0 present=%#x sizes=%u/%u/%u "
          "part_off=%#x part_size=%u desc_off=%#x rx_off=%#x tx_tail=%u tx_head=%u rx_tail=%u rx_head=%u "
          "version_seen=%u version=%u features=%#x "
          "ipcrtr_open_request=%u remote_cid=%u\n",phase,o.ticks,x.present,
          x.size[0],x.size[1],x.size[2],x.part_offset,x.part_size,x.desc_offset,x.rx_offset,x.cursor[0],x.cursor[1],x.cursor[2],x.cursor[3],
          x.version_seen,x.version,x.features,x.ipcrtr_open_request,x.remote_cid);
}
static void pasGlinkReport()
{
    pasGlinkPhase(GlinkPhase::Shutdown);
    const unsigned count = __atomic_load_n(&glinkPublished,__ATOMIC_ACQUIRE);
    pasGlinkLog(glinkCold);
    for (unsigned i=0; i<count; ++i) pasGlinkLog(glinkLive[i]);
    IOLog("THOR MSS GLINK OBS: worker=%u live_samples=%u\n",unsigned(glinkWorkerStarted),count);
}
