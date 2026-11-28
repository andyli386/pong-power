// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "ThorQrtrProbe.h"

namespace ThorPdrState {
// QMI SERVREG v1 QUERY_STATE; 0xb4 is the modem root process-domain instance.
constexpr unsigned Service=0x42, Instance=0xb401, Message=0x21, Transaction=2;
constexpr char Domain[]="msm/modem/root_pd";
constexpr unsigned NameBytes=sizeof(Domain)-1, BodyBytes=7+3+NameBytes;
constexpr unsigned PacketBytes=32+((BodyBytes+3)&~3u), FrameBytes=16+((PacketBytes+7)&~7u);
inline bool validState(unsigned value) {
    return value==0x0fffffffu || value==0x1fffffffu || value==0x2fffffffu || value==0x7fffffffu;
}
template<class Port> void writeRequest(Port &p,uint32_t at,uint32_t local,uint32_t peer,uint32_t port) {
    uint32_t words[(FrameBytes-8)/4]={PacketBytes,0,1,1,local,0x4000,0,BodyBytes,peer,port};
    // Emit only a single QMI string TLV; no trailing NUL or adjacent memory.
    const unsigned char prefix[]={0,Transaction,0,Message,0,3+NameBytes,0,1,NameBytes,0};
    for (unsigned i=0;i<BodyBytes;++i) {
        const unsigned byte=i<sizeof(prefix)?prefix[i]:(unsigned char)Domain[i-sizeof(prefix)];
        words[10+i/4]|=uint32_t(byte)<<(8*(i%4));
    }
    for (unsigned i=0;i<sizeof(words)/sizeof(words[0]);++i) p.write(at+8+i*4,words[i]);
}
}
namespace ThorSsctlFields {
// QMI common GET_SUPPORTED_FIELDS asks about SSCTL v2 GET_FAILURE_REASON.
// The latter identifier is data in a capability query, never a request opcode.
constexpr unsigned LocalPort=0x4000, Transaction=1, Message=0x001f, Queried=0x0022;
constexpr unsigned PacketBytes=44, ResponseCapacity=160;
static_assert(sizeof(ThorQrtrProbe::Receiver::bytes)>=ResponseCapacity,"response storage");
struct Query {
    bool enabled{}, pdState{}, stateValid{};
    uint32_t state{};
    unsigned sourceIntent{}, peerNode{}, peerPort{}, end{}, sendTail{}, done{};
    unsigned responseIntent{}, bodyLength{}, tlvCount{}, result{}, error{};
};
inline bool endpoint(const ThorQrtrProbe::Receiver &r,uint32_t local,uint32_t peer) {
    return r.peerServer(local,peer) && r.word(36)==0x2b && (r.word(40)&0xff)==2;
}
template<class Port> void writeRequest(Port &p,uint32_t at,uint32_t local,uint32_t peer,uint32_t port) {
    // GLINK fragment header, QRTR v1 DATA header, QMI request and zero alignment.
    const uint32_t body[]={
        PacketBytes,0, 1,1,local,LocalPort,0,12,peer,port,
        (Message<<24)|(Transaction<<8), 0x01000500, (Queried<<16)|2, 0
    };
    static_assert(sizeof(body)+8==64,"request frame");
    for (unsigned i=0;i<sizeof(body)/sizeof(body[0]);++i) p.write(at+8+i*4,body[i]);
}
inline unsigned le16(const uint8_t *p) { return unsigned(p[0])|(unsigned(p[1])<<8); }
inline bool match(Query &q,const ThorQrtrProbe::Receiver &rx,unsigned intent,uint32_t local) {
    if (!q.end || q.responseIntent || !rx.completed || intent<=q.sourceIntent ||
        rx.used<48 || rx.used>ResponseCapacity || rx.word(0)!=1 || rx.word(4)!=1 ||
        rx.word(8)!=q.peerNode || rx.word(12)!=q.peerPort || rx.word(16)!=0 ||
        rx.word(24)!=local || rx.word(28)!=LocalPort) return false;
    const unsigned body=rx.word(20);
    if (body<14 || body>ResponseCapacity-32 || 32+((body+3)&~3u)!=rx.used) return false;
    const auto *data=rx.bytes+32;
    const unsigned transaction=q.pdState ? ThorPdrState::Transaction : Transaction;
    const unsigned message=q.pdState ? ThorPdrState::Message : Message;
    if (data[0]!=2 || le16(data+1)!=transaction || le16(data+3)!=message ||
        le16(data+5)!=body-7) return false;
    bool found=false,haveState=false;
    uint32_t state=0;
    unsigned result=0,error=0,count=0;
    for (unsigned at=7;at<body;) {
        if (body-at<3) return false;
        const unsigned type=data[at],len=le16(data+at+1);
        at+=3;
        if (len>body-at) return false;
        if (type==2) {
            if (found || len!=4) return false;
            found=true;
            result=le16(data+at);error=le16(data+at+2);
            if (result>1 || (result==0)!=(error==0)) return false;
        }
        if (q.pdState && type==0x10) {
            if (haveState || len!=4) return false;
            state=uint32_t(le16(data+at))|(uint32_t(le16(data+at+2))<<16);
            if (!ThorPdrState::validState(state)) return false;
            haveState=true;
        }
        ++count;
        at+=len;
    }
    if (!found || (result && haveState)) return false;
    q.stateValid=haveState;q.state=state;
    q.responseIntent=intent;q.bodyLength=body;q.tlvCount=count;q.result=result;q.error=error;
    return true;
}
}
