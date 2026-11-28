// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "QcomSmem.h"

namespace ThorMssVersion {
enum class State { Wait, Agreed, Epoch, Blocked, Unsupported, NoCold, Missing, Budget, Timeout };
struct Frame { bool tx; uint32_t cmd, version, features, txHead, rxTail; };
struct Session {
    QcomMssGlinkSample cold{}, ring{};
    uint32_t txHead{}, rxTail{}, previousTxTail{}, previousRxHead{}, lastOfferHead{};
    uint32_t offers{}, peerVersion{}, peerFeatures{}, sentAck{}, matchingAck{};
    uint32_t frames{}, blockedCmd{65535};
    bool bound{};
    Frame log[16]{};
    void record(bool tx,uint32_t cmd,uint32_t version,uint32_t features) {
        log[frames++] = {tx,cmd,version,features,txHead,rxTail};
    }
};
inline bool inside(uint32_t addr,uint32_t n,const QcomMssGlinkSample &s) {
    const uint64_t end=uint64_t(s.part_offset)+s.part_size;
    return !(addr&7u) && s.part_size<=0x200000 && end<=0x200000 &&
           addr>=uint64_t(s.part_offset)+32 && uint64_t(addr)+n<=end;
}
inline bool separate(uint32_t a,uint32_t n,uint32_t b,uint32_t m) {
    return uint64_t(a)+n<=b || uint64_t(b)+m<=a;
}
inline bool coldOk(const QcomMssGlinkSample &c) {
    return c.present==3 && c.size[0]==32 && c.size[1]==16384 && !c.size[2] &&
           inside(c.desc_offset,32,c) && inside(c.tx_offset,16384,c) &&
           separate(c.desc_offset,32,c.tx_offset,16384) && !c.rx_offset &&
           !(c.cursor[0]|c.cursor[1]|c.cursor[2]|c.cursor[3]);
}
inline bool sameLocal(const QcomMssGlinkSample &a,const QcomMssGlinkSample &b) {
    return a.part_offset==b.part_offset && a.part_size==b.part_size &&
           a.desc_offset==b.desc_offset && a.tx_offset==b.tx_offset &&
           a.size[0]==b.size[0] && a.size[1]==b.size[1];
}
inline bool sameSample(const QcomMssGlinkSample &a,const QcomMssGlinkSample &b) {
    if (!sameLocal(a,b) || a.present!=b.present || a.rx_offset!=b.rx_offset || a.size[2]!=b.size[2]) return false;
    for (unsigned i=0;i<4;++i) if (a.cursor[i]!=b.cursor[i]) return false;
    return true;
}
template<class Port> State step(Session &s,Port &port) {
    if (!coldOk(s.cold)) return State::NoCold;
    if (!port.live()) return State::Epoch;
    QcomMssGlinkSample r{};
    int rc=port.snapshot(r);
    if (rc==QcomSmemUnstable) return State::Wait;
    if (rc || !sameLocal(s.cold,r)) return State::Epoch;
    if (r.present==3 && !s.bound) return State::Wait;
    if (r.present!=7 || r.size[2]!=16384 || !inside(r.rx_offset,r.size[2],r) ||
        !separate(r.rx_offset,r.size[2],r.desc_offset,32) ||
        !separate(r.rx_offset,r.size[2],r.tx_offset,r.size[1])) return State::Epoch;
    if (s.bound && r.rx_offset!=s.ring.rx_offset) return State::Epoch;
    const uint32_t txTail=r.cursor[0],txHead=r.cursor[1],rxTail=r.cursor[2],rxHead=r.cursor[3];
    if ((txTail|txHead|rxTail|rxHead)&7u || txHead>=r.size[1] || rxHead>=r.size[2] ||
        txHead!=s.txHead || rxTail!=s.rxTail || txTail>txHead || rxHead<rxTail ||
        txTail<s.previousTxTail || rxHead<s.previousRxHead) return State::Epoch;
    s.previousTxTail=txTail; s.previousRxHead=rxHead;
    if (s.offers && s.peerVersion==1 && s.sentAck && s.matchingAck) {
        if (txTail!=txHead) return State::Wait;
        if (!port.inTime()) return State::Timeout;
        return port.live() ? State::Agreed : State::Epoch;
    }
    if (rxTail==rxHead) return State::Wait;
    const auto a=port.read(r.rx_offset+rxTail), features=port.read(r.rx_offset+rxTail+4);
    const uint32_t cmd=a&0xffff, version=a>>16;
    // A fresh baseline plus exactly one unsolicited peer VERSION excludes
    // any pre-existing ACK from satisfying our own offer.
    if (!s.bound && (rxTail || rxHead!=8 || cmd || version!=1)) return State::Missing;
    if (cmd>1) { s.blockedCmd=cmd; return State::Blocked; }
    if (version!=1) return State::Unsupported;
    const bool initial=!s.bound;
    const bool peerOffer=!initial && cmd==0;
    if (cmd==1 && txTail<s.lastOfferHead) return State::Wait;
    const bool counter=!initial && cmd==1 && features;
    const bool tx=initial || peerOffer || counter;
    const uint32_t txCmd=peerOffer ? 1u : 0u;
    if ((!initial && !peerOffer && s.matchingAck) || (counter && s.offers>=3) ||
        (peerOffer && s.sentAck>=3) || s.frames+unsigned(!initial)+unsigned(tx)>16) return State::Budget;
    // All cursors start at zero. At most sixteen 8-byte control records
    // are permitted, so no local producer or consumer can wrap this FIFO.
    if (tx && (r.size[1]-(txHead-txTail)<24 || txHead+8>=r.size[1])) return State::Wait;
    QcomMssGlinkSample checked{};
    rc=port.snapshot(checked);
    if (rc==QcomSmemUnstable) return State::Wait;
    if (rc || !sameLocal(r,checked) || checked.present!=7 ||
        checked.rx_offset!=r.rx_offset || checked.size[2]!=r.size[2] ||
        checked.cursor[1]!=txHead || checked.cursor[2]!=rxTail ||
        checked.cursor[0]<txTail || checked.cursor[3]<rxHead || !port.live()) return State::Epoch;
    if (!sameSample(r,checked)) return State::Wait;
    if (port.read(r.rx_offset+rxTail)!=a || port.read(r.rx_offset+rxTail+4)!=features) return State::Epoch;
    if (!port.inTime()) return State::Timeout;
    if (initial) { s.bound=true; s.ring=r; }
    if (!initial) {
        port.beforeConsume();
        port.write(r.desc_offset+8,rxTail+8);
        s.rxTail+=8;
        s.record(false,cmd,version,features);
        if (peerOffer) { s.peerVersion=version; s.peerFeatures=features; }
        else if (!features) s.matchingAck=1;
    }
    // Publish RX consumption and TX payload before advertising a new TX
    // head. The doorbell follows publication and never rewinds a cursor.
    if (tx) {
        port.write(r.tx_offset+txHead,(1u<<16)|txCmd);
        port.write(r.tx_offset+txHead+4,0);
        port.beforePublish();
        port.write(r.desc_offset+4,txHead+8);
        s.txHead+=8;
        s.record(true,txCmd,1,0);
        if (txCmd) ++s.sentAck; else { ++s.offers; s.lastOfferHead=s.txHead; }
        port.kick();
    }
    return State::Wait;
}
}
