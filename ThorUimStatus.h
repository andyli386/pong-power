// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "ThorSsctlFields.h"

namespace ThorUimStatus {
constexpr unsigned Service=11, Version=1, Transaction=3, Message=0x2f, LocalPort=0x4001;
constexpr unsigned RequestBytes=40, Capacity=504;
struct Query {
    bool enabled{}, statusValid{};
    unsigned announced{}, peerNode{}, peerPort{}, end{}, done{}, response{};
    unsigned result{}, error{}, slots{}, present{}, absent{}, fault{};
};
inline bool rootUp(const ThorSsctlFields::Query &q) {
    return q.pdState && q.stateValid && q.responseIntent && !q.result && q.state==0x1fffffffu;
}
inline bool endpoint(const ThorQrtrProbe::Receiver &r,uint32_t local,uint32_t peer) {
    return r.peerServer(local,peer) && r.word(36)==Service && (r.word(40)&255u)==Version;
}
template<class Port> void request(Port &p,uint32_t at,uint32_t local,const Query &q) {
    const uint32_t payload[]={RequestBytes,0,1,1,local,LocalPort,0,7,q.peerNode,q.peerPort,
                              (Message<<24)|(Transaction<<8),0};
    for(unsigned i=0;i<sizeof(payload)/sizeof(*payload);++i)p.write(at+8+4*i,payload[i]);
}
// Standard UIM card-status TLV. Walk every nested application including its
// length-prefixed AID. Retain only counts of physical card states.
inline bool cards(const uint8_t *p,unsigned bytes,Query &q) {
    if(bytes<9)return false;
    const unsigned count=p[8];
    unsigned at=9,present=0,absent=0,fault=0;
    for(unsigned i=0;i<count;++i) {
        if(bytes-at<6)return false;
        switch(p[at]) {
        case 0:++absent;break;
        case 1:++present;break;
        case 2:++fault;break;
        default:return false;
        }
        const unsigned apps=p[at+5];
        at+=6;
        for(unsigned j=0;j<apps;++j) {
            if(bytes-at<14)return false;
            const unsigned aid=p[at+6];
            if(aid>bytes-at-14)return false;
            at+=14+aid;
        }
    }
    if(at!=bytes)return false;
    q.statusValid=true;q.slots=count;q.present=present;q.absent=absent;q.fault=fault;
    return true;
}
inline bool match(Query &q,const ThorQrtrProbe::Receiver &r,unsigned id,uint32_t local) {
    if(!q.end || q.response || !r.completed || r.used<48 || r.used>Capacity ||
       r.word(0)!=1 || r.word(4)!=1 || r.word(8)!=q.peerNode || r.word(12)!=q.peerPort ||
       r.word(16) || r.word(24)!=local || r.word(28)!=LocalPort)return false;
    const auto body=r.word(20);
    if(body<14 || body>Capacity-32 || r.used!=32+((body+3)&~3u))return false;
    const auto *data=r.bytes+32;
    using ThorSsctlFields::le16;
    if(data[0]!=2 || le16(data+1)!=Transaction || le16(data+3)!=Message || le16(data+5)!=body-7)return false;
    Query parsed=q;
    bool haveResult=false;
    for(unsigned at=7;at<body;) {
        if(body-at<3)return false;
        const unsigned type=data[at],len=le16(data+at+1);
        at+=3;
        if(len>body-at)return false;
        if(type==2) {
            if(haveResult || len!=4)return false;
            parsed.result=le16(data+at);parsed.error=le16(data+at+2);
            if(parsed.result>1 || (parsed.result==0)!=(parsed.error==0))return false;
            haveResult=true;
        } else if(type==0x10 && (parsed.statusValid || !cards(data+at,len,parsed)))return false;
        at+=len;
    }
    if(!haveResult || (parsed.result && parsed.statusValid))return false;
    parsed.response=id;q=parsed;return true;
}
}
