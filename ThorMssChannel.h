// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "ThorMssVersion.h"
#include "ThorQrtrProbe.h"
#include "ThorUimStatus.h"
#include "ThorPdLocator.h"

namespace ThorMssChannel {
enum Command : uint16_t { Open=2, Close=3, OpenAck=4, Intent=5, IntentReq=7, IntentReqAck=8, Done=6, Data=9, CloseAck=11, DataCont=12, DoneReuse=14 };
enum class Result { Waiting, Closed, EarlyClose, Blocked, Invalid, Epoch, NoVersion, Timeout };
constexpr uint16_t LocalId=1; // First and only channel on this cold, exclusively owned edge.
constexpr unsigned MaxDeferred=4, MaxName=64, MaxIntents=64, MaxIntentRuns=8, MaxRefusals=4;
// Up to three further, peer-initiated announcements within the original receive deadline.
constexpr unsigned MaxServicePackets=3, PostReplyPackets=8;
constexpr unsigned LocatorSlots=4;
constexpr unsigned ServiceSlots=MaxServicePackets+PostReplyPackets+1+LocatorSlots; // Last status reply can follow the last permitted advertisement.
constexpr unsigned BaseRecords=8+MaxDeferred+MaxIntentRuns+2*MaxRefusals+10+2*ThorQrtrProbe::MaxFragments;
constexpr unsigned ServiceRecords=BaseRecords+MaxServicePackets*(4+ThorQrtrProbe::MaxFragments);
constexpr unsigned QueryRecords=ServiceRecords+2; // One QMI request and one peer completion.
constexpr unsigned MaxRecords=QueryRecords+2+(PostReplyPackets+1)*(4+ThorQrtrProbe::MaxFragments)+
    LocatorSlots*(6+ThorQrtrProbe::MaxFragments)+4;
struct DeferredOpen {
    uint16_t cid{}, priority{};
    unsigned length{};
    char name[MaxName]{};
};
struct Record {
    bool tx;
    uint16_t cmd, cid;
    uint32_t txHead, rxTail;
    unsigned held{}, intentPackets{}, intentCount{};
    uint32_t value{};
    bool followup{}, qmi{};
    uint8_t serviceIntent{};
    ThorPdLocator::Transfer locator{};
};
struct Locator {
    using Transfer=ThorPdLocator::Transfer;
    bool enabled{}, published{}, forceClose{};
    unsigned end{}, slot{}, deleteSlot{}, deleteEnd{}, deleteDone{}, acknowledged{};
    unsigned requestMask{}, answeredMask{}, pending{}, responses{};
    Transfer flight{};
    uint32_t capacity[MaxIntents]{};
    ThorPdLocator::Wire reply{};
};
struct Session {
    ThorQrtrProbe::Receiver one{}, followup{}, services[ServiceSlots]{};
    uint32_t grantTail[ServiceSlots]{};
    bool serviceWindow{}, postReplySelected{};
    ThorSsctlFields::Query fields{};
    ThorUimStatus::Query uim{};
    Locator locator{};
    unsigned directoryMs{};
    uint32_t localNode{ThorQrtrProbe::Broadcast};
    uint32_t peerIntent{}, peerCapacity{}, creditFrame{}, replyEnd{};
    unsigned replyDone{};
    uint32_t txHead{}, rxTail{}, prevTxTail{}, prevRxHead{}, openEnd{}, ackEnd{}, closeEnd{};
    uint16_t remoteId{}, blockedCmd{0xffff};
    bool localAck{}, established{}, remoteClose{}, localCloseAck{}, bound{};
    DeferredOpen deferred[MaxDeferred]{};
    unsigned heldCount{};
    bool sawBlockedOpen{};
    uint16_t blockedId{}, blockedNameLength{}, blockedPriority{};
    uint32_t blockedAvailable{};
    uint32_t retiredIds[MaxIntents]{};
    unsigned retiredCount{};
    bool sawBlockedIntent{};
    uint16_t blockedIntentCid{};
    uint32_t blockedIntentCount{}, blockedIntentAvail{};
    unsigned refusals{};
    bool sawBlockedRequest{};
    uint16_t blockedRequestCid{};
    uint32_t blockedRequestSize{}, blockedRequestAvail{};
    Record log[MaxRecords]{};
    unsigned count{};
};
inline bool begin(Session &s,const ThorMssVersion::Session &v,ThorMssVersion::State result) {
    if (s.bound || result!=ThorMssVersion::State::Agreed || !v.bound ||
        !ThorMssVersion::coldOk(v.cold) || !v.offers || v.peerVersion!=1 ||
        !v.sentAck || !v.matchingAck || v.previousTxTail!=v.txHead) return false;
    s.txHead=v.txHead;
    s.rxTail=v.rxTail;
    s.prevTxTail=v.previousTxTail;
    s.prevRxHead=v.previousRxHead;
    s.bound=true;
    return true;
}
struct Packet {
    uint32_t word{}, param{}, body[2*MaxIntents]{};
    uint8_t octet(unsigned i) const { return uint8_t(body[i/4]>>(8*(i%4))); }
    bool validName() const {
        const unsigned n=nameLength();
        if (n<2 || n>MaxName || octet(n-1)) return false;
        for (unsigned i=0;i+1<n;i++) if(octet(i)<33 || octet(i)>126) return false;
        return true;
    }
    bool isRouter() const {
        return nameLength()==7 && body[0]==0x52435049 && (body[1]&0x00ffffff)==0x5254;
    }
    bool mayRetire(const Session &s) const {
        return s.established && (s.closeEnd || s.one.selected) && !s.remoteClose && cid()==s.remoteId &&
               param && param<=MaxIntents-s.retiredCount;
    }
    bool validIntents(const Session &s) const {
        if (!mayRetire(s)) return false;
        for (unsigned i=0;i<param;i++) {
            if (!body[2*i]) return false;
            const uint32_t id=body[2*i+1];
            for (unsigned j=0;j<s.retiredCount;j++) if (s.retiredIds[j]==id) return false;
            for (unsigned j=0;j<i;j++) if (body[2*j+1]==id) return false;
        }
        return true;
    }
    uint32_t length{};
    unsigned nameLength() const { return param & 0xffffu; } // OPEN encodes priority in the upper half.
    unsigned cmd() const { return word & 0xffff; }
    uint16_t cid() const { return uint16_t(word>>16); }
};
inline unsigned locatorCredit(const Session &s,unsigned bytes,unsigned excluded=MaxIntents) {
    unsigned best=MaxIntents;
    for(unsigned i=0;i<s.retiredCount;++i) {
        if(i==excluded || s.retiredIds[i]==s.peerIntent || s.locator.capacity[i]<bytes) continue;
        if(best==MaxIntents || s.locator.capacity[i]<s.locator.capacity[best]) best=i;
    }
    return best;
}
inline unsigned receiveLimit(const Session &s) {
    if (s.uim.end && !s.uim.response) return ThorUimStatus::Capacity;
    if(s.locator.published && !s.locator.deleteEnd) return ThorPdLocator::RxCapacity;
    return s.fields.end && !s.fields.responseIntent ? ThorSsctlFields::ResponseCapacity : ThorQrtrProbe::Capacity;
}
static_assert(ThorUimStatus::Capacity+8<=sizeof(Packet::body),"fragment staging");
static_assert(ThorUimStatus::Capacity<=sizeof(ThorQrtrProbe::Receiver::bytes),"receive staging");
template<class Port> Packet peek(Port &p,const QcomMssGlinkSample &r,const Session &s) {
    Packet packet{};
    const uint32_t avail=r.cursor[3]-r.cursor[2];
    if (avail<8) return packet;
    const uint32_t at=r.rx_offset+r.cursor[2];
    packet.word=p.read(at);
    packet.param=p.read(at+4);
    packet.length=8;
    uint32_t payload=0;
    if (packet.cmd()==Open && packet.nameLength()>=2 && packet.nameLength()<=MaxName)
        payload=(packet.nameLength()+7u)&~7u;
    else if (packet.cmd()==Intent && packet.mayRetire(s))
        payload=packet.param*8; // Little-endian (size, ID) pairs, not a data transfer.
    else if ((packet.cmd()==Data || packet.cmd()==DataCont) && s.one.selected) {
        if (avail<16) { packet.length=0; return packet; }
        const uint32_t n=p.read(at+8);
        // For an impossible length read only the header, and reject it in step.
        payload=8+(n<=receiveLimit(s) ? ((n+7u)&~7u) : 0);
    }
    if (avail<8+payload) { packet.length=0; return packet; }
    packet.length+=payload;
    for (unsigned i=0;i<payload/4;i++) packet.body[i]=p.read(at+8+i*4);
    return packet;
}
inline bool samePacket(const Packet &a,const Packet &b) {
    if (a.word!=b.word || a.param!=b.param || a.length!=b.length) return false;
    for (unsigned i=0;i+8<a.length;i+=4) if (a.body[i/4]!=b.body[i/4]) return false;
    return true;
}
inline bool geometry(const QcomMssGlinkSample &r,const QcomMssGlinkSample &v,const Session &s) {
    if (!ThorMssVersion::sameLocal(r,v) || r.present!=7 || r.rx_offset!=v.rx_offset ||
        r.size[2]!=v.size[2] || r.size[2]!=16384) return false;
    const uint32_t tt=r.cursor[0], th=r.cursor[1], rt=r.cursor[2], rh=r.cursor[3];
    // The VERSION exchange starts at zero and the trial has a fixed TX budget. Treat wrap or a cursor from a different epoch as terminal.
    return !((tt|th|rt|rh)&7) && th<r.size[1] && rh<r.size[2] && tt<=th && rt<=rh &&
           th==s.txHead && rt==s.rxTail && tt>=s.prevTxTail && rh>=s.prevRxHead;
}
template<class Port> Result step(Session &s,const ThorMssVersion::Session &v,Port &p) {
    if (!s.bound) return Result::NoVersion;
    if (!p.live()) return Result::Epoch;
    if (!p.inTime()) return Result::Timeout;
    QcomMssGlinkSample r{};
    int rc=p.snapshot(r);
    if (rc==QcomSmemUnstable) return Result::Waiting;
    if (rc || !geometry(r,v.ring,s)) return Result::Epoch;
    const auto tail=r.cursor[0];
    s.prevTxTail=tail; s.prevRxHead=r.cursor[3];
    // An OPEN_ACK counts only after the remote advanced past our OPEN.
    // Both halves and remote consumption of our ACK must be witnessed.
    if (!s.remoteClose && !s.established && s.localAck && s.ackEnd && tail>=s.ackEnd)
        s.established=true;
    if (s.localCloseAck && s.remoteClose && tail==s.txHead)
        return p.live() ? (s.established ? Result::Closed : Result::EarlyClose) : Result::Epoch;

    uint16_t tx=0, cid=0;
    bool consume=false, defer=false, blockedOpen=false, blockedIntent=false, blockedRequest=false;
    Packet packet{};
    // Revoke promptly even if unrelated messages have arrived since the ACK.
    auto &one=s.one;
    const bool replyWindow=one.completed && one.addressedHello(s.localNode) && s.peerCapacity && !s.replyDone;
    // A second, distinct nonreusable local buffer is available only after
    // the peer has confirmed consumption of our HELLO using its own intent.
    const bool next=s.followup.selected && s.replyDone;
    auto *current=next ? &s.followup : &one;
    unsigned localIntent=next ? ThorQrtrProbe::FollowupIntent : ThorQrtrProbe::LocalIntent;
    // A previously verified on-peer announcement opens only the next bounded
    // receive slot. Every slot owns a distinct, non-reusable local intent.
    if (next && s.serviceWindow) {
        const unsigned response=s.postReplySelected ? s.fields.responseIntent : 0;
        const unsigned last=response ? response+PostReplyPackets+unsigned(s.uim.enabled)+(s.locator.published ? LocatorSlots : 0) :
                            ThorQrtrProbe::FollowupIntent+MaxServicePackets;
        // A verified QMI data response is a valid predecessor for the next
        // control buffer. Unrelated data still terminates this directory pass.
        for (auto &slot : s.services) {
            if (localIntent>=last || (localIntent!=response && localIntent!=s.uim.response && !(s.locator.requestMask&(1u<<localIntent)) && !current->peerServer(s.localNode,one.word(8)))) break;
            current=&slot;
            ++localIntent;
        }
    }
    auto &receiver=*current;
    const bool serviceSlot=localIntent>ThorQrtrProbe::FollowupIntent;
    const auto *server=localIntent==3 ? &s.followup :
                       localIntent>3 ? &s.services[localIntent-4] : nullptr;
    auto &query=s.fields;
    auto &uim=s.uim;
    const bool pendingUimDone=uim.end && !uim.done;
    const bool pendingDone=(query.end && !query.done) || pendingUimDone;
    const auto primaryBytes=query.pdState ? ThorPdrState::PacketBytes : ThorSsctlFields::PacketBytes;
    const bool matchingServer=server && (query.pdState ?
        server->peerServer(s.localNode,one.word(8)) && server->word(36)==ThorPdrState::Service &&
            server->word(40)==ThorPdrState::Instance :
        ThorSsctlFields::endpoint(*server,s.localNode,one.word(8)));
    const bool canQuery=query.enabled && !query.end && server && !receiver.size &&
                        s.replyDone==DoneReuse && s.peerCapacity>=primaryBytes && matchingServer;
    const bool canUim=uim.enabled && uim.announced && !uim.end && !receiver.size &&
                      ThorUimStatus::rootUp(query) && query.done==DoneReuse &&
                      s.peerCapacity>=ThorUimStatus::RequestBytes;
    const unsigned requestBytes=canUim ? ThorUimStatus::RequestBytes : primaryBytes;
    const bool listen=one.selected && !one.stop && (!receiver.completed || replyWindow || pendingDone) &&
                      !s.closeEnd && !s.remoteClose;
    using Transfer=ThorPdLocator::Transfer;
    auto &pd=s.locator;
    Transfer pdTx=Transfer::None,pdDone=Transfer::None;
    unsigned pdSlot=MaxIntents,deleteSlot=MaxIntents;
    if(pd.enabled && !s.closeEnd && !s.remoteClose && !receiver.grantPending &&
       ThorUimStatus::rootUp(query) && query.done==DoneReuse) {
        if(!pd.published && listen && !receiver.size && !canUim) {
            pdSlot=locatorCredit(s,ThorPdLocator::FullListBytes);
            deleteSlot=locatorCredit(s,52,pdSlot);
            if(pdSlot!=MaxIntents && deleteSlot!=MaxIntents) pdTx=Transfer::Publish;
        } else if(pd.pending && pd.flight==Transfer::None && !pd.deleteEnd) {
            pdSlot=locatorCredit(s,pd.reply.size,pd.deleteSlot);
            if(pdSlot!=MaxIntents) pdTx=Transfer::Respond;
            else {pdTx=Transfer::Withdraw;pdSlot=pd.deleteSlot;s.one.stop=true;}
        } else if(pd.published && !pd.deleteEnd && (!listen || pd.responses>=LocatorSlots)) {
            pdTx=Transfer::Withdraw;pdSlot=pd.deleteSlot;
        }
    }
    const unsigned pdBytes=pdTx==Transfer::Respond ? pd.reply.size : 52;
    bool sendPd=false,sendQuery=false,finishQuery=false;
    // A peer can pipeline its next service allocation behind the SSCTL record.
    // Retain that request in the FIFO and service it on the next step.
    bool pendingRequest=false;
    if (listen && (canQuery || canUim) && r.cursor[2]!=r.cursor[3]) {
        packet=peek(p,r,s);
        pendingRequest=packet.length==8 && packet.cmd()==IntentReq && packet.cid()==s.remoteId &&
                       packet.param>0 && packet.param<=(canUim ? ThorQrtrProbe::Capacity : ThorSsctlFields::ResponseCapacity);
        if (pendingRequest && tail<s.txHead) return Result::Waiting;
    }
    // Publications, responses and withdrawal have their own real remote intent.
    // A queued control packet takes precedence except while closing or when it
    // requests another local buffer behind a response already ready to send.
    bool pdCanWrite=pdTx!=Transfer::None && tail==s.txHead;
    if(pdCanWrite && r.cursor[2]!=r.cursor[3]) {
        packet=peek(p,r,s);
        pdCanWrite=packet.length==8 && packet.cmd()==IntentReq && packet.cid()==s.remoteId;
        if(pdCanWrite) pendingRequest=true;
    }
    if(pdCanWrite) {
        sendPd=true;tx=Data;cid=LocalId;
    } else if (receiver.grantPending) {
        tx=IntentReqAck; cid=LocalId;
    } else if (!s.closeEnd && s.openEnd && ((s.established && !listen && (!pd.published || (pd.deleteEnd && (pd.deleteDone || pd.forceClose)))) || s.remoteClose)) {
        tx=Close; cid=LocalId;
    } else if (listen && replyWindow && !s.replyEnd && r.cursor[2]==r.cursor[3]) {
        // Use one of the peer's advertised intents only after it read our RX_DONE.
        if (tail!=s.txHead) return Result::Waiting;
        tx=Data; cid=LocalId;
    } else if (listen && (canQuery || canUim) && (r.cursor[2]==r.cursor[3] || pendingRequest) && tail==s.txHead) {
        sendQuery=true;tx=Data;cid=LocalId;
    } else if (r.cursor[2]!=r.cursor[3]) {
        packet=peek(p,r,s);
        if (!packet.length) return Result::Waiting;
        const uint16_t id=packet.cid();
        switch (packet.cmd()) {
        case Open:
            if (!packet.validName()) { blockedOpen=true;break; }
            for (unsigned i=0;i<s.heldCount;i++) {
                if (s.deferred[i].cid==id) return Result::Invalid;
            }
            if (!packet.isRouter()) {
                if (s.ackEnd && s.remoteId==id) return Result::Invalid;
                if (s.heldCount==MaxDeferred) { blockedOpen=true;break; }
                // Keep the peer's request pending without binding or acknowledging
                // its service. This edge is exclusively owned until PAS teardown.
                defer=true;
                if (!s.openEnd && !s.remoteClose) { tx=Open;cid=LocalId; }
                break;
            }
            if (s.ackEnd || s.closeEnd) return Result::Invalid;
            tx=OpenAck; cid=id; break;
        // OPEN_ACK, CLOSE and CLOSE_ACK identify a channel by param1.
        // Their second word has no receive-side meaning in this transport.
        case Intent:
            // Our CLOSE is on the wire. Retire the peer's credits solely to
            // reach the closing controls. No data is sent or requested.
            blockedIntent=!packet.validIntents(s);
            break;
        case Done: case DoneReuse:
            if(id==s.remoteId && pd.deleteEnd && !pd.deleteDone && packet.param==s.retiredIds[pd.deleteSlot]) {
                if(tail<pd.deleteEnd) return Result::Waiting;
                pdDone=Transfer::Withdraw;break;
            }
            if(id==s.remoteId && pd.flight!=Transfer::None && packet.param==s.retiredIds[pd.slot]) {
                if(tail<pd.end) return Result::Waiting;
                pdDone=pd.flight;break;
            }
            finishQuery=pendingDone && s.replyDone==DoneReuse;
            if (!s.replyEnd || (s.replyDone && !finishQuery) || id!=s.remoteId || packet.param!=s.peerIntent || s.remoteClose) {
                s.blockedCmd=uint16_t(packet.cmd()); return Result::Blocked;
            }
            if (tail<(pendingUimDone ? uim.end : finishQuery ? query.end : s.replyEnd)) return Result::Waiting;
            break;
        case Data: case DataCont:
            if (!one.selected || !receiver.grantEnd || receiver.completed || s.remoteClose || id!=s.remoteId ||
                packet.param!=localIntent || !receiver.fits(packet.cmd(),packet.body[0],packet.body[1])) {
                s.blockedCmd=uint16_t(packet.cmd()); return Result::Blocked;
            }
            if (tail<receiver.grantEnd) return Result::Waiting;
            if (!packet.body[1]) { tx=Done; cid=LocalId; }
            break;
        case IntentReq:
            if (listen && s.established && id==s.remoteId && packet.param && !receiver.size &&
                packet.param<=receiveLimit(s)) {
                // The previous packet was returned without reuse. Observe peer
                // consumption of our RX_DONE before publishing another buffer.
                if (serviceSlot && tail<s.txHead) return Result::Waiting;
                tx=Intent; cid=LocalId; break;
            }
            if (listen && s.established && id==s.remoteId && packet.param) {
                // Re-enter the close path for an oversized or additional request.
                one.stop=true;
                return Result::Waiting;
            }
            // A closing channel offers no receive buffers. Complete a pending
            // same-channel allocation request using our own channel ID.
            if (!s.established || !s.closeEnd || s.remoteClose || s.localCloseAck ||
                id!=s.remoteId || !packet.param || s.refusals==MaxRefusals) {
                blockedRequest=true;
                break;
            }
            if (tail<s.closeEnd) return Result::Waiting;
            tx=IntentReqAck; cid=LocalId; break;
        case OpenAck:
            if (id!=LocalId || !s.openEnd || s.localAck) return Result::Invalid;
            if (tail<s.openEnd) return Result::Waiting;
            break;
        case Close:
            if (!s.ackEnd || id!=s.remoteId || s.remoteClose) return Result::Invalid;
            tx=CloseAck; cid=id; break;
        case CloseAck:
            if (id!=LocalId || !s.closeEnd || s.localCloseAck) return Result::Invalid;
            if (tail<s.closeEnd) return Result::Waiting;
            break;
        default:
            s.blockedCmd=uint16_t(packet.cmd()); return Result::Blocked;
        }
        consume=!blockedOpen && !blockedIntent && !blockedRequest;
    } else if (s.remoteClose && !s.openEnd && tail==s.txHead) {
        // The peer closed its half before we advertised a local channel.
        return Result::EarlyClose;
    } else if (!s.openEnd && !s.remoteClose) {
        tx=Open; cid=LocalId;
    } else return Result::Waiting;
    const uint32_t txBytes=tx==Data ? (sendPd ? 16u+((pdBytes+7u)&~7u) : sendQuery ? 16u+((requestBytes+7u)&~7u) : 72u) : (tx==Open || tx==Intent) ? 16 : (tx ? 8 : 0);
    const bool retire=consume && packet.cmd()==Intent;
    const bool merge=retire && s.count && !s.log[s.count-1].tx && s.log[s.count-1].cmd==Intent;
    const unsigned limit=s.postReplySelected && query.responseIntent ? MaxRecords :
                         query.enabled ? QueryRecords : s.serviceWindow ? ServiceRecords : BaseRecords;
    if (s.count+unsigned(consume && !merge)+unsigned(tx!=0)>limit) return Result::Invalid;
    if (tx && (r.size[1]-(s.txHead-tail)<txBytes+16 || s.txHead+txBytes>=r.size[1]))
        return Result::Waiting;
    QcomMssGlinkSample check{};
    rc=p.snapshot(check);
    if (rc==QcomSmemUnstable) return Result::Waiting;
    if (rc || !geometry(check,v.ring,s)) return Result::Epoch;
    if (!ThorMssVersion::sameSample(r,check)) return Result::Waiting;
    if ((consume || blockedOpen || blockedIntent || blockedRequest || pendingRequest) && !samePacket(packet,peek(p,check,s))) return Result::Epoch;
    if (!p.live()) return Result::Epoch;
    if (!p.inTime()) return Result::Timeout;
    if (blockedRequest) {
        s.blockedCmd=IntentReq;
        s.sawBlockedRequest=true;
        s.blockedRequestCid=packet.cid();
        s.blockedRequestSize=packet.param;
        s.blockedRequestAvail=r.cursor[3]-r.cursor[2];
        return Result::Blocked;
    }
    if (blockedIntent) {
        s.blockedCmd=Intent;
        s.sawBlockedIntent=true;
        s.blockedIntentCid=packet.cid();
        s.blockedIntentCount=packet.param;
        s.blockedIntentAvail=r.cursor[3]-r.cursor[2];
        return Result::Blocked;
    }
    if (blockedOpen) {
        s.blockedCmd=Open;
        s.sawBlockedOpen=true;
        s.blockedId=packet.cid();
        s.blockedNameLength=uint16_t(packet.nameLength());
        s.blockedPriority=uint16_t(packet.param>>16);
        s.blockedAvailable=r.cursor[3]-r.cursor[2];
        return Result::Blocked;
    }
    if (consume) {
        if (defer) {
            auto &held=s.deferred[s.heldCount++];
            held.cid=packet.cid();
            held.priority=uint16_t(packet.param>>16);
            held.length=packet.nameLength();
            for (unsigned i=0;i<held.length;i++) held.name[i]=char(packet.octet(i));
        }
        p.beforeConsume();
        s.rxTail+=packet.length;
        p.write(r.desc_offset+8,s.rxTail);
        if (retire) {
            for (unsigned i=0;i<packet.param;i++) {
                const uint32_t capacity=packet.body[2*i], intent=packet.body[2*i+1];
                if(pd.enabled) pd.capacity[s.retiredCount]=capacity;
                s.retiredIds[s.retiredCount++]=intent;
                if (s.localNode!=ThorQrtrProbe::Broadcast && !s.replyEnd && capacity>=ThorQrtrProbe::HelloBytes &&
                    (!s.peerCapacity || capacity<s.peerCapacity)) {
                    s.peerCapacity=capacity; s.peerIntent=intent; s.creditFrame=s.count+unsigned(!merge);
                }
            }
            if (!merge) s.log[s.count++]={false,Intent,packet.cid(),s.txHead,s.rxTail};
            auto &event=s.log[s.count-1];
            event.rxTail=s.rxTail;
            event.intentPackets++;
            event.intentCount+=packet.param;
        } else {
            s.log[s.count++]={false,uint16_t(packet.cmd()),packet.cid(),s.txHead,s.rxTail,defer?s.heldCount:0};
            auto &event=s.log[s.count-1];
            if (packet.cmd()==IntentReq || packet.cmd()==Done || packet.cmd()==DoneReuse) event.value=packet.param;
            event.qmi=finishQuery;event.locator=pdDone;
            event.followup=next && ((packet.cmd()==IntentReq && tx==Intent) ||
                                    packet.cmd()==Data || packet.cmd()==DataCont);
            if (event.followup && serviceSlot) {
                event.serviceIntent=uint8_t(localIntent);
                if (packet.cmd()==IntentReq) s.grantTail[localIntent-ThorQrtrProbe::FollowupIntent-1]=tail;
            }
            if (packet.cmd()==Data || packet.cmd()==DataCont) {
                event.value=packet.param;
                event.intentCount=packet.body[0];
                event.intentPackets=packet.body[1];
                for (unsigned i=0;i<event.intentCount;i++) receiver.bytes[receiver.used+i]=packet.octet(8+i);
                receiver.used+=event.intentCount;
                receiver.remaining=event.intentPackets;
                ++receiver.fragments;
                receiver.completed=!receiver.remaining;
                if (receiver.completed) {
                    if (serviceSlot) {
                        ThorSsctlFields::match(query,receiver,localIntent,s.localNode);
                        ThorUimStatus::match(uim,receiver,localIntent,s.localNode);
                        if(pd.published && !pd.deleteEnd && __builtin_popcount(pd.requestMask)<LocatorSlots) {
                            ThorPdLocator::Wire decoded{};
                            if(ThorPdLocator::respond(receiver,s.localNode,one.word(8),decoded)) {
                                pd.requestMask |= 1u<<localIntent;
                                if(!pd.pending) {pd.pending=localIntent;pd.reply=decoded;}
                            }
                        }
                    }
                    if (uim.enabled && !uim.announced && ThorUimStatus::endpoint(receiver,s.localNode,one.word(8))) {
                        uim.announced=localIntent;
                        uim.peerNode=receiver.word(44);
                        uim.peerPort=receiver.word(48);
                    }
                }
            }
        }
        if (!defer) switch (packet.cmd()) {
        case Done: case DoneReuse:
            if(pdDone==Transfer::Withdraw) pd.deleteDone=packet.cmd();
            else if(pdDone!=Transfer::None) {
                if(packet.cmd()==Done) pd.capacity[pd.slot]=0;
                pd.acknowledged=packet.cmd();pd.flight=Transfer::None;
            } else if (pendingUimDone) uim.done=packet.cmd();
            else if (finishQuery) query.done=packet.cmd();
            else s.replyDone=packet.cmd();
            break;
        case Open:s.remoteId=packet.cid();break;
        case OpenAck:s.localAck=true;break;
        case Close:s.remoteClose=true;break;
        case CloseAck:s.localCloseAck=true;break;
        }
    }
    if (tx) {
        const auto at=r.tx_offset+s.txHead;
        p.write(at,(uint32_t(cid)<<16)|tx);
        uint32_t param=0;
        if (tx==Open) param=7;
        if (tx==Intent || (tx==IntentReqAck && receiver.grantPending)) param=1;
        if (tx==Done) param=localIntent;
        if (tx==Data) param=sendPd ? s.retiredIds[pdSlot] : s.peerIntent;
        p.write(at+4,param);
        if (tx==Intent) {
            p.write(at+8,packet.param);
            p.write(at+12,localIntent);
        }
        if(sendPd) {
            if(pdTx==Transfer::Respond) pd.reply.write(p,at);
            else {
                ThorPdLocator::Wire control{};
                control.announce(s.localNode,one.word(8),pdTx==Transfer::Publish);
                control.write(p,at);
            }
        } else if (sendQuery) {
            if (canUim) ThorUimStatus::request(p,at,s.localNode,uim);
            else if (query.pdState)
                ThorPdrState::writeRequest(p,at,s.localNode,server->word(44),server->word(48));
            else ThorSsctlFields::writeRequest(p,at,s.localNode,server->word(44),server->word(48));
        } else if (tx==Data) {
            // GLINK chunk/remaining, QRTR v1 header, HELLO command, zeroed union and alignment.
            const uint32_t body[]={ThorQrtrProbe::HelloBytes,0,
                1,2,s.localNode,ThorQrtrProbe::ControlPort,0,20,one.word(8),one.word(12),2,0,0,0,0,0};
            static_assert(sizeof(body)+8==72,"GLINK QRTR frame size");
            for (unsigned i=0;i<sizeof(body)/sizeof(body[0]);++i) p.write(at+8+i*4,body[i]);
        }
        if (tx==Open) {
            // NUL-terminated "IPCRTR", with one zero alignment byte.
            p.write(at+8,0x52435049);p.write(at+12,0x5254);
        }
        p.beforePublish();
        s.txHead+=txBytes;
        p.write(r.desc_offset+4,s.txHead);
        s.log[s.count++]={true,tx,cid,s.txHead,s.rxTail};
        auto &event=s.log[s.count-1];
        event.followup=next && (tx==Done || tx==Intent || (tx==IntentReqAck && receiver.grantPending));
        if (event.followup && serviceSlot) event.serviceIntent=uint8_t(localIntent);
        if (tx==Intent) {
            receiver.size=packet.param;
            receiver.grantPending=true;
            event.value=packet.param;
        }
        if (tx==Done) event.value=param;
        if (tx==Data) {
            event.value=param;
            if(sendPd) {
                event.locator=pdTx;event.intentCount=pdBytes;
                if(pdTx==Transfer::Withdraw) pd.deleteEnd=s.txHead;
                else {
                    pd.flight=pdTx;pd.slot=pdSlot;pd.end=s.txHead;
                    if(pdTx==Transfer::Publish) {pd.published=true;pd.deleteSlot=deleteSlot;}
                    else {
                        pd.answeredMask |= 1u<<pd.pending;pd.pending=0;++pd.responses;
                        const unsigned remaining=pd.requestMask & ~pd.answeredMask;
                        if(remaining) {
                            pd.pending=unsigned(__builtin_ctz(remaining));
                            ThorPdLocator::respond(s.services[pd.pending-3],s.localNode,one.word(8),pd.reply);
                        }
                    }
                }
            } else if (sendQuery) {
                event.qmi=true;event.intentCount=requestBytes;
                if (canUim) uim.end=s.txHead;
                else {
                    query.sourceIntent=localIntent-1;query.peerNode=server->word(44);
                    query.peerPort=server->word(48);query.sendTail=tail;query.end=s.txHead;
                }
            } else {event.intentCount=ThorQrtrProbe::HelloBytes;s.replyEnd=s.txHead;}
        }
        switch(tx) {
        case Open:s.openEnd=s.txHead;break;
        case OpenAck:s.ackEnd=s.txHead;break;
        case Close:s.closeEnd=s.txHead;break;
        case IntentReqAck:
            event.value=param;
            if (receiver.grantPending) { receiver.grantPending=false; receiver.grantEnd=s.txHead; }
            else ++s.refusals;
            break;
        }
        p.kick();
    }
    return Result::Waiting;
}
}
