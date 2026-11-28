// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
#include <string.h>

namespace ThorPdLocator {
constexpr uint32_t Port = 0x4002, Service = 0x40, Instance = 0x101;
constexpr uint32_t Control = 0xfffffffeu;
constexpr unsigned MaxWire = 256, FullListBytes = 252, RxCapacity = 128;
enum class Transfer : uint8_t { None, Publish, Respond, Withdraw };
struct Domain { const char *name; uint32_t instance; };
// These are the service-registry directories in Thor's stock modem_a FAT.
// A directory entry describes a provider, irrespective of its current UP state.
constexpr Domain domains[] = {
    {"msm/modem/root_pd",180}, {"msm/adsp/root_pd",74},
    {"msm/adsp/audio_pd",74}, {"msm/adsp/charger_pd",74},
    {"msm/cdsp/root_pd",76}, {"msm/slpi/root_pd",90}, {"msm/slpi/sensor_pd",90}
};
constexpr uint8_t All = (1u << 7) - 1;
inline uint32_t get32(const uint8_t *p) {
    return uint32_t(p[0]) | uint32_t(p[1])<<8 | uint32_t(p[2])<<16 | uint32_t(p[3])<<24;
}
inline void put16(uint8_t *p, uint32_t n) { p[0]=uint8_t(n); p[1]=uint8_t(n>>8); }
inline void put32(uint8_t *p, uint32_t n) { put16(p,n); put16(p+2,n>>16); }
inline bool named(const uint8_t *s, unsigned len, const char *name) {
    return s && len==strlen(name) && memcmp(s,name,len)==0;
}
inline uint8_t providers(const uint8_t *name, unsigned len) {
    if (named(name,len,"tms/servreg")) return All;
    if (named(name,len,"gps/gps_service")) return 1;
    if (named(name,len,"avs/audio")) return 1u<<2;
    return 0;
}
struct Wire {
    uint8_t bytes[MaxWire]{};
    unsigned size=0, totalDomains=0, listedDomains=0, qmiError=0;
    void header(uint32_t type, uint32_t local, uint32_t src, uint32_t peer, uint32_t dst, unsigned body) {
        put32(bytes,1); put32(bytes+4,type); put32(bytes+8,local); put32(bytes+12,src);
        put32(bytes+16,0); put32(bytes+20,body); put32(bytes+24,peer); put32(bytes+28,dst);
        size=32+((body+3)&~3u);
    }
    void announce(uint32_t local, uint32_t peer, bool publish) {
        const unsigned type=publish ? 4u : 5u;
        header(type,local,Control,peer,Control,20);
        put32(bytes+32,type); put32(bytes+36,Service); put32(bytes+40,Instance);
        put32(bytes+44,local); put32(bytes+48,Port);
    }
    template<class P> void write(P &p, unsigned at) const {
        p.write(at+8,size); p.write(at+12,0);
        for(unsigned i=0;i<((size+7)&~7u);i+=4)
            p.write(at+16+i,i<size ? get32(bytes+i) : 0);
    }
};
// Build a reply only for a complete request on this edge and private port.
// All seven directory entries fit a single real credit >= MaxWire.
template<class R>
bool respond(const R &r, uint32_t local, uint32_t peer, Wire &w) {
    if (!r.completed || r.used<40 || r.word(0)!=1 || r.word(4)!=1 || r.word(8)!=peer ||
        !r.word(12) || r.word(12)>=Control || r.word(16) || r.word(24)!=local || r.word(28)!=Port)
        return false;
    const uint32_t n=r.word(20);
    if (n<7 || n>RxCapacity-32 || 32+((n+3)&~3u)!=r.used) return false;
    const uint8_t *q=r.bytes+32;
    if (q[0]!=0 || (q[5]|(unsigned(q[6])<<8))!=n-7) return false;
    const unsigned msg=q[3]|(unsigned(q[4])<<8);
    const uint8_t *name=nullptr;
    unsigned length=0;
    uint32_t offset=0;
    bool offsetSeen=false;
    unsigned error=msg==0x21 ? 0u : 94u; // QMI_ERR_NOT_SUPPORTED_V01.
    for(unsigned at=7; !error && at<n;) {
        if(n-at<3) {error=1; break;}
        unsigned tag=q[at], len=q[at+1]|(unsigned(q[at+2])<<8);
        at+=3;
        if(len>n-at) {error=1; break;}
        if(tag==1) {
            if(name || !len || len>64 || memchr(q+at,0,len)) {error=1; break;}
            name=q+at; length=len;
        } else if(tag==0x10) {
            if(offsetSeen || len!=4) {error=1; break;}
            offsetSeen=true; offset=get32(q+at);
        } else if(tag<0x10) {error=1; break;}
        at+=len;
    }
    if(!error && !name) error=1;
    uint8_t *b=w.bytes+32;
    b[0]=2; memcpy(b+1,q+1,4);
    unsigned at=7;
    b[at++]=2; put16(b+at,4); at+=2; put16(b+at,error?1:0); at+=2; put16(b+at,error); at+=2;
    w.qmiError=error;w.totalDomains=0;w.listedDomains=0;
    if(!error) {
        const uint8_t mask=providers(name,length);
        unsigned total=0;
        for(unsigned i=0;i<7;++i) if(mask&(1u<<i)) ++total;
        w.totalDomains=total;
        b[at++]=0x10; put16(b+at,2); at+=2; put16(b+at,total); at+=2;
        b[at++]=0x11; put16(b+at,2); at+=2; put16(b+at,1); at+=2;
        if(mask) {
            b[at++]=0x12;
            const unsigned lenAt=at; at+=2;
            const unsigned countAt=at++; unsigned count=0,index=0;
            for(unsigned i=0;i<7;++i) {
                if(!(mask&(1u<<i)) || index++<offset) continue;
                const unsigned chars=unsigned(strlen(domains[i].name));
                if(at+chars+10>MaxWire-32) return false;
                b[at++]=uint8_t(chars); memcpy(b+at,domains[i].name,chars); at+=chars;
                put32(b+at,domains[i].instance); at+=4;
                b[at++]=0; put32(b+at,0); at+=4; ++count;
            }
            w.listedDomains=count;
            b[countAt]=uint8_t(count); put16(b+lenAt,at-countAt);
        }
    }
    put16(b+5,at-7);
    w.header(1,local,Port,peer,r.word(12),at);
    for(unsigned i=32+at;i<w.size;++i)w.bytes[i]=0;
    return true;
}
}


