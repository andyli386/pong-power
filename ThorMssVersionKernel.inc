// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included by Thor's PAS4 worker. No other worker writes these rings.
#include "ThorMssChannel.h"
static unsigned glinkVersionClaimed;
static uint32_t pasGlinkValue(const char *name,uint32_t fallback)
{
    IORegistryEntry *chosen=IORegistryEntry::fromPath("/chosen",gIODTPlane);
    auto data=chosen ? OSDynamicCast(OSData,chosen->getProperty(name)) : nullptr;
    uint32_t value=fallback;
    if (data && data->getLength()==sizeof(value)) memcpy(&value,data->getBytesNoCopy(),sizeof(value));
    if (chosen) chosen->release();
    return value;
}
static bool pasGlinkFlag(const char *name) { return pasGlinkValue(name,0)==1; }
static bool pasVersionSelected() { return pasGlinkFlag("thor-glink-version"); }
struct PasVersionPort {
    QcomSmem smem;
    volatile uint32_t *doorbell;
    uint64_t deadline;
    bool live() const {
        uint32_t stop=0,word=0;
        return !qcom_smem_mss_host_stop(&smem,&stop) && !stop &&
               !qcom_smem_mss_inbound(&smem,&word) && (word&QcomMssReady) &&
               !(word&(QcomMssFatal|QcomMssStopAck|QcomMssShutdownAck));
    }
    bool inTime() const { return mach_absolute_time()<deadline; }
    int snapshot(QcomMssGlinkSample &s) const { return qcom_smem_mss_glink_snapshot(&smem,&s); }
    uint32_t read(uint32_t at) const { return qcom_smem_read32(&smem,at); }
    void write(uint32_t at,uint32_t v) const { qcom_smem_write32(&smem,at,v); }
    void beforeConsume() const { __asm__ volatile("dmb osh" ::: "memory"); }
    void beforePublish() const { __asm__ volatile("dmb oshst" ::: "memory"); }
    void kick() const {
        __asm__ volatile("dsb oshst" ::: "memory");
        *doorbell=qcom_ipcc_id(2,QCOM_IPCC_SIGNAL_GLINK_QMP);
        __asm__ volatile("dsb oshst" ::: "memory");
    }
};
struct PasVersionTrial {
    bool enabled{};
    const bool channelRequested=pasGlinkFlag("thor-glink-ipcrtr");
    // Only the successful cold, one-shot VERSION owner may publish this
    // pointer. Keep directory payloads and their wire receipts off its stack.
    ThorMssChannel::Session *ownedChannel{};
    ThorMssChannel::Result channelResult=ThorMssChannel::Result::NoVersion;
    void runChannel(PasVersionPort &port) {
        using Result=ThorMssChannel::Result;
        static ThorMssChannel::Session channel{};
        if (!begin(channel,session,final)) return;
        ownedChannel=&channel;
        channel.one.selected=pasGlinkFlag("thor-qrtr-rx-one");
        channel.localNode=pasGlinkValue("thor-qrtr-ap-node",ThorQrtrProbe::Broadcast);
        channel.followup.selected=channel.one.selected && channel.localNode!=ThorQrtrProbe::Broadcast &&
                                  pasGlinkFlag("thor-qrtr-rx-followup");
        channel.serviceWindow=channel.followup.selected && pasGlinkFlag("thor-qrtr-service-window");
        uint64_t receiveDeadline=0;
        channel.fields.enabled=channel.serviceWindow && pasGlinkFlag("thor-qrtr-ssctl-fields");
        channel.fields.pdState=channel.serviceWindow && pasGlinkFlag("thor-qrtr-pd-state");
        channel.fields.enabled|=channel.fields.pdState;
        channel.postReplySelected=channel.fields.enabled;
        channel.uim.enabled=channel.fields.pdState;
        channel.locator.enabled=channel.fields.pdState;
        uint64_t directoryStart=0, withdrawDeadline=0;
        bool postReplyWindow=false;
        clock_interval_to_deadline(channel.fields.enabled ? 600 : 150,NSEC_PER_MSEC,&receiveDeadline);
        clock_interval_to_deadline(channel.fields.enabled ? 750 : 250,NSEC_PER_MSEC,&port.deadline);
        channelResult=Result::Timeout;
        for (unsigned polls=0; polls<(directoryStart ? 2800u : postReplyWindow ? 1024u : channel.fields.enabled ? 512u : 128u) && port.inTime(); ++polls) {
            if (channel.one.selected && mach_absolute_time()>=receiveDeadline) channel.one.stop=true;
            if(channel.locator.deleteEnd && !channel.locator.deleteDone) {
                if(!withdrawDeadline) clock_interval_to_deadline(30,NSEC_PER_MSEC,&withdrawDeadline);
                channel.locator.forceClose=mach_absolute_time()>=withdrawDeadline;
            }
            const auto result=step(channel,session,port);
            if (result!=Result::Waiting) {channelResult=result;break;}
            if (channel.postReplySelected && !postReplyWindow && channel.fields.responseIntent && !channel.one.stop) {
                postReplyWindow=true;
                const bool waitForUim=channel.uim.enabled && ThorUimStatus::rootUp(channel.fields);
                if (waitForUim) directoryStart=mach_absolute_time();
                const unsigned ms=waitForUim ? 5000u : 1200u;
                clock_interval_to_deadline(ms,NSEC_PER_MSEC,&receiveDeadline);
                clock_interval_to_deadline(ms+150,NSEC_PER_MSEC,&port.deadline);
            }
            IOSleep(2);
        }
        if (directoryStart) {
            uint64_t elapsed=0;
            absolutetime_to_nanoseconds(mach_absolute_time()-directoryStart,&elapsed);
            channel.directoryMs=unsigned(elapsed/NSEC_PER_MSEC);
        }
    }
    void reportChannel() const {
        if (!channelRequested) return;
        if (!ownedChannel) {
            IOLog("THOR IPCRTR V212: final=version-unconfirmed established=0 rcid=0 local_ack=0 remote_close=0 close_ack=0 blocked_cmd=65535 tx_head=0 tx_tail=0 rx_tail=0 rx_head=0\n");
            return;
        }
        const auto &channel=*ownedChannel;
        using Result=ThorMssChannel::Result;
        const char *name="timeout";
        switch(channelResult) {
        case Result::Closed:name="closed";break;
        case Result::EarlyClose:name="peer-closed-early";break;
        case Result::Blocked:name="blocked";break;
        case Result::Invalid:name="invalid";break;
        case Result::Epoch:name="epoch";break;
        case Result::NoVersion:name="version-unconfirmed";break;
        default:break;
        }
        for(unsigned i=0;i<channel.count;i++) {
            const auto &event=channel.log[i];
            if (event.qmi) {
                IOLog("THOR IPCRTR V222: frame=%u op=%s cmd=%u cid=%u value=%u chunk=%u left=%u tx_head=%u rx_tail=%u\n",
                      i+1,event.tx?"tx":"rx",event.cmd,event.cid,event.value,event.intentCount,event.intentPackets,
                      event.txHead,event.rxTail);
                continue;
            }
            if(event.locator!=ThorPdLocator::Transfer::None) {
                IOLog("THOR LOCATOR: frame=%u op=%s cmd=%u cid=%u action=%u credit=%u bytes=%u tx_head=%u rx_tail=%u\n",
                      i+1,event.tx?"tx":"rx",event.cmd,event.cid,unsigned(event.locator),
                      event.value,event.intentCount,event.txHead,event.rxTail);
                continue;
            }
            if (event.serviceIntent) {
                IOLog("THOR IPCRTR V221: frame=%u op=%s cmd=%u cid=%u value=%u chunk=%u left=%u tx_head=%u rx_tail=%u intent=%u grant_tail=%u\n",
                      i+1,event.tx?"tx":"rx",event.cmd,event.cid,event.value,event.intentCount,event.intentPackets,
                      event.txHead,event.rxTail,unsigned(event.serviceIntent),
                      !event.tx && event.cmd==ThorMssChannel::IntentReq ?
                          channel.grantTail[event.serviceIntent-ThorQrtrProbe::FollowupIntent-1] : 0u);
                continue;
            }
            if (event.followup) {
                IOLog("THOR IPCRTR V219: frame=%u op=%s cmd=%u cid=%u value=%u chunk=%u left=%u tx_head=%u rx_tail=%u\n",
                      i+1,event.tx?"tx":"rx",event.cmd,event.cid,event.value,event.intentCount,event.intentPackets,event.txHead,event.rxTail);
                continue;
            }
            if ((event.tx && event.cmd==ThorMssChannel::Data) ||
                (!event.tx && (event.cmd==ThorMssChannel::Done || event.cmd==ThorMssChannel::DoneReuse))) {
                IOLog("THOR IPCRTR V218: frame=%u op=%s cmd=%u cid=%u value=%u chunk=%u left=%u tx_head=%u rx_tail=%u\n",
                      i+1,event.tx?"tx":"rx",event.cmd,event.cid,event.value,event.intentCount,event.intentPackets,event.txHead,event.rxTail);
                continue;
            }
            if ((event.tx && event.cmd==ThorMssChannel::Intent) || event.cmd==ThorMssChannel::Done ||
                event.cmd==ThorMssChannel::Data || event.cmd==ThorMssChannel::DataCont) {
                IOLog("THOR IPCRTR V216: frame=%u op=%s cmd=%u cid=%u value=%u chunk=%u left=%u tx_head=%u rx_tail=%u\n",
                      i+1,event.tx?"tx":"rx",event.cmd,event.cid,event.value,event.intentCount,event.intentPackets,event.txHead,event.rxTail);
                continue;
            }
            if (event.cmd==ThorMssChannel::Intent) {
                IOLog("THOR IPCRTR V214: frame=%u op=retire cmd=5 cid=%u packets=%u intents=%u tx_head=%u rx_tail=%u\n",
                      i+1,event.cid,event.intentPackets,event.intentCount,event.txHead,event.rxTail);
                continue;
            }
            if (event.cmd==ThorMssChannel::IntentReq || event.cmd==ThorMssChannel::IntentReqAck) {
                IOLog("THOR IPCRTR V215: frame=%u op=%s cmd=%u cid=%u value=%u tx_head=%u rx_tail=%u\n",
                      i+1,event.tx?"tx":"rx",event.cmd,event.cid,event.value,event.txHead,event.rxTail);
                continue;
            }
            if (event.held) {
                const auto &held=channel.deferred[event.held-1];
                IOLog("THOR IPCRTR V213: frame=%u op=hold cmd=2 cid=%u len=%u priority=%u name=%s tx_head=%u rx_tail=%u\n",
                      i+1,held.cid,held.length,held.priority,held.name,event.txHead,event.rxTail);
                continue;
            }
            IOLog("THOR IPCRTR V212: frame=%u op=%s cmd=%u cid=%u tx_head=%u rx_tail=%u\n",
                  i+1,event.tx?"tx":"rx",event.cmd,event.cid,event.txHead,event.rxTail);
        }
        if (channel.one.selected) {
            const auto &q=channel.one;
            IOLog("THOR QRTR V216: credit=%u grant_end=%u fragments=%u bytes=%u complete=%u version=%u type=%u length=%u port=%u command=%u control=%u\n",
                  q.size,q.grantEnd,q.fragments,q.used,unsigned(q.completed),q.used>=32?q.word(0):0,
                  q.used>=32?q.word(4):0,q.used>=32?q.word(20):0,q.used>=32?q.word(28):0,
                  q.used>=36?q.word(32):0,q.control());
            // Route and endpoint metadata only after receipt of an entire classified message.
            // HELLO and the other control types carry no server announcement here.
            if (const unsigned kind=q.control()) {
                const bool server=kind==4;
                IOLog("THOR QRTR V217: type=%u src_node=%u src_port=%u dst_node=%u service=%u instance=%u node=%u port=%u\n",
                      kind,q.word(8),q.word(12),q.word(24),server?q.word(36):0,server?q.word(40):0,
                      server?q.word(44):0,server?q.word(48):0);
            }
        }
        if (channel.one.selected && channel.localNode!=ThorQrtrProbe::Broadcast)
            IOLog("THOR QRTR V218: local=%u credit_frame=%u credit_id=%u credit_size=%u tx_end=%u done=%u\n",
                  channel.localNode,channel.creditFrame,channel.peerIntent,channel.peerCapacity,channel.replyEnd,channel.replyDone);
        if (channel.followup.selected) {
            const auto &q=channel.followup;
            const bool hdr=q.used>=32;
            const auto control=q.control();
            const bool server=control==4;
            IOLog("THOR QRTR V219: credit=%u grant_end=%u fragments=%u bytes=%u complete=%u version=%u type=%u length=%u src_node=%u src_port=%u dst_node=%u dst_port=%u confirm=%u command=%u control=%u service=%u instance=%u node=%u port=%u valid_server=%u\n",
                  q.size,q.grantEnd,q.fragments,q.used,unsigned(q.completed),hdr?q.word(0):0,hdr?q.word(4):0,hdr?q.word(20):0,
                  hdr?q.word(8):0,hdr?q.word(12):0,hdr?q.word(24):0,hdr?q.word(28):0,hdr?q.word(16):0,
                  q.used>=36?q.word(32):0,control,server?q.word(36):0,server?q.word(40):0,
                  server?q.word(44):0,server?q.word(48):0,unsigned(channel.replyDone && q.peerServer(channel.localNode,channel.one.word(8))));
        }
        for (unsigned i=0;i<ThorMssChannel::ServiceSlots && channel.services[i].size;++i) {
            const auto &q=channel.services[i];
            const bool hdr=q.used>=32;
            const unsigned control=q.control();
            const bool server=control==4;
            IOLog("THOR QRTR V221: intent=%u credit=%u grant_end=%u fragments=%u bytes=%u complete=%u version=%u type=%u length=%u src_node=%u src_port=%u dst_node=%u dst_port=%u confirm=%u command=%u control=%u service=%u instance=%u node=%u port=%u valid_server=%u\n",
                  ThorQrtrProbe::FollowupIntent+1+i,q.size,q.grantEnd,q.fragments,q.used,unsigned(q.completed),
                  hdr?q.word(0):0,hdr?q.word(4):0,hdr?q.word(20):0,hdr?q.word(8):0,hdr?q.word(12):0,
                  hdr?q.word(24):0,hdr?q.word(28):0,hdr?q.word(16):0,q.used>=36?q.word(32):0,control,
                  server?q.word(36):0,server?q.word(40):0,server?q.word(44):0,server?q.word(48):0,
                  unsigned(channel.replyDone && q.peerServer(channel.localNode,channel.one.word(8))));
        }
        if (channel.fields.enabled) {
            const auto &q=channel.fields;
            if (q.pdState)
                IOLog("THOR QMI V224: source_intent=%u peer_node=%u peer_port=%u local_port=16384 txn=2 msg=33 tx_end=%u send_tail=%u done=%u response_intent=%u body=%u tlvs=%u result=%u error=%u state_valid=%u state=%u\n",
                      q.sourceIntent,q.peerNode,q.peerPort,q.end,q.sendTail,q.done,q.responseIntent,q.bodyLength,q.tlvCount,q.result,q.error,unsigned(q.stateValid),q.state);
            else IOLog("THOR QMI V222: selected=1 source_intent=%u peer_node=%u peer_port=%u local_port=16384 txn=1 msg=31 queried=34 tx_end=%u send_tail=%u done=%u response_intent=%u body=%u tlvs=%u result=%u error=%u\n",
                  q.sourceIntent,q.peerNode,q.peerPort,q.end,q.sendTail,q.done,q.responseIntent,q.bodyLength,q.tlvCount,q.result,q.error);
        }
        if (channel.postReplySelected) {
            const unsigned response=channel.fields.responseIntent;
            unsigned grants=0,announcements=0;
            for (unsigned i=0;response && i<ThorMssChannel::ServiceSlots;++i) {
                const auto &slot=channel.services[i];
                const unsigned id=ThorQrtrProbe::FollowupIntent+1+i;
                if (id>response && slot.size) {
                    ++grants;
                    if (slot.peerServer(channel.localNode,channel.one.word(8))) ++announcements;
                }
            }
            IOLog("THOR QRTR V223: response=%u grants=%u announcements=%u\n",response,grants,announcements);
        }
        if (channel.uim.enabled) {
            const auto &u=channel.uim;
            IOLog("THOR UIM V226: directory_ms=%u announced=%u node=%u port=%u tx_end=%u done=%u response=%u result=%u error=%u status=%u slots=%u present=%u absent=%u fault=%u\n",
                  channel.directoryMs,u.announced,u.peerNode,u.peerPort,u.end,u.done,u.response,
                  u.result,u.error,unsigned(u.statusValid),u.slots,u.present,u.absent,u.fault);
        }
        if(channel.locator.enabled) {
            const auto &l=channel.locator;
            for(unsigned i=0;i<ThorMssChannel::ServiceSlots;++i) {
                const unsigned id=ThorQrtrProbe::FollowupIntent+1+i;
                if(!(l.requestMask&(1u<<id))) continue;
                const auto &request=channel.services[i];
                ThorPdLocator::Wire wire{};
                if(!ThorPdLocator::respond(request,channel.localNode,channel.one.word(8),wire)) continue;
                const auto *q=request.bytes+32;
                IOLog("THOR LOCATOR QUERY: intent=%u node=%u port=%u txn=%u msg=%u total=%u listed=%u error=%u bytes=%u answered=%u\n",
                      id,request.word(8),request.word(12),unsigned(q[1])+(unsigned(q[2])<<8),
                      unsigned(q[3])+(unsigned(q[4])<<8),wire.totalDomains,wire.listedDomains,wire.qmiError,
                      wire.size,unsigned(bool(l.answeredMask&(1u<<id))));
            }
            IOLog("THOR LOCATOR: published=%u requests=%#x replies=%u withdrawal_end=%u withdrawal_done=%u\n",
                  l.published,l.requestMask,l.responses,l.deleteEnd,l.deleteDone);
        }
        if (channel.sawBlockedRequest)
            IOLog("THOR IPCRTR V215: request_head cid=%u size=%u available=%u\n",
                  channel.blockedRequestCid,channel.blockedRequestSize,channel.blockedRequestAvail);
        if (channel.sawBlockedIntent)
            IOLog("THOR IPCRTR V214: intent_head cid=%u count=%u available=%u\n",
                  channel.blockedIntentCid,channel.blockedIntentCount,channel.blockedIntentAvail);
        if (channel.sawBlockedOpen)
            IOLog("THOR IPCRTR V213: held_head cid=%u len=%u priority=%u available=%u\n",
                  channel.blockedId,channel.blockedNameLength,channel.blockedPriority,channel.blockedAvailable);
        IOLog("THOR IPCRTR V212: final=%s established=%u rcid=%u local_ack=%u remote_close=%u close_ack=%u blocked_cmd=%u tx_head=%u tx_tail=%u rx_tail=%u rx_head=%u\n",
              name,unsigned(channel.established),channel.remoteId,unsigned(channel.localAck),unsigned(channel.remoteClose),
              unsigned(channel.localCloseAck),channel.blockedCmd,channel.txHead,channel.prevTxTail,channel.rxTail,channel.prevRxHead);
    }
    ThorMssVersion::Session session{};
    ThorMssVersion::State final=ThorMssVersion::State::Missing;
    bool run(IOMemoryMap *smem,IOMemoryMap *ipcc) {
        using namespace ThorMssVersion;
        PasVersionPort port{{reinterpret_cast<volatile uint8_t *>(smem->getVirtualAddress()),0x200000},
            reinterpret_cast<volatile uint32_t *>(ipcc->getVirtualAddress()+QCOM_IPCC_SEND),0};
        unsigned was=0;
        if (!__atomic_compare_exchange_n(&glinkVersionClaimed,&was,1,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)) {
            final=State::Epoch;
            return port.live();
        }
        if (glinkCold.rc || !coldOk(glinkCold.data)) {
            final=State::NoCold;
            return port.live();
        }
        session.cold=glinkCold.data;
        // A separate, explicitly selected trial keeps the remote started
        // only for this bounded interval. Every exit rejoins PAS teardown.
        clock_interval_to_deadline(250,NSEC_PER_MSEC,&port.deadline);
        final=State::Timeout;
        for (unsigned polls=0; polls<128 && port.inTime(); ++polls) {
            const auto next=step(session,port);
            if (next!=State::Wait) { final=next; break; }
            if (port.inTime()) IOSleep(2);
        }
        if (channelRequested && final==State::Agreed) runChannel(port);
        return port.live();
    }
    void report() const {
        if (!enabled) return;
        const auto &s=session;
        using State=ThorMssVersion::State;
        const char *name=final==State::Agreed ? "agreed" : final==State::Epoch ? "epoch" :
            final==State::Blocked ? "blocked" : final==State::Unsupported ? "unsupported" :
            final==State::NoCold ? "no-cold" : final==State::Missing ? "evidence-missing" :
            final==State::Budget ? "budget" : "timeout";
        for (unsigned i=0;i<s.frames;++i) {
            const auto &f=s.log[i];
            IOLog("THOR GLINK V209: frame=%u op=%s cmd=%u version=%u features=%#x tx_head=%u rx_tail=%u\n",
                  i+1,f.tx?"tx":"rx",f.cmd,f.version,f.features,f.txHead,f.rxTail);
        }
        IOLog("THOR GLINK V209: final=%s offer=%u peer_version=%u peer_features=%#x sent_ack=%u matching_ack=%u "
              "frames=%u managed=%u tx_head=%u rx_tail=%u blocked_cmd=%u tx_tail=%u rx_head=%u\n",name,s.offers,s.peerVersion,
              s.peerFeatures,s.sentAck,s.matchingAck,s.frames,unsigned(s.bound),s.txHead,s.rxTail,s.blockedCmd,s.previousTxTail,s.previousRxHead);
        reportChannel();
    }
};
