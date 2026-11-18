// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>
#include <utility>
#include "../ThorModemArc.h"

using Command = std::pair<uint32_t, uint32_t>;

static void le16(uint8_t *p, unsigned v) {
    p[0] = uint8_t(v); p[1] = uint8_t(v >> 8);
}

static void le32(uint8_t *p, unsigned v) {
    le16(p, v); le16(p + 2, v >> 16);
}

int main()
{
    // Full 32-byte AUX entries from Thor Recovery cmd-db debugfs.
    const uint16_t levels[3][16] = {
        {0,16,64,128,192,256,384,416,432,448},
        {0,56,64,128,192,256,320,384},
        {0,32,80,128}
    };
    const char *name[] = {"cx.lvl","mss.lvl","xo.lvl"};
    const uint32_t address[] = {0x30000,0x30060,0x300b0};
    std::vector<uint8_t> cmd(kThorCmdDbBytes);
    le32(cmd.data(),1); le32(cmd.data()+4,0x0c0330db);
    le16(cmd.data()+8,3); le16(cmd.data()+12,72); le16(cmd.data()+14,3);
    for (unsigned i=0;i<3;++i) {
        uint8_t *entry = cmd.data()+144+i*24;
        std::memcpy(entry,name[i],std::strlen(name[i]));
        le32(entry+16,address[i]); le16(entry+20,32); le16(entry+22,i*32);
        for(unsigned j=0;j<16;++j) le16(cmd.data()+216+i*32+j*2,levels[i][j]);
    }
    ThorModemCmdDb db{};
    assert(thorModemCmdDbRead(cmd.data(),cmd.size(),db)==kThorCmdOk);
    assert(db.cx.corner==6 && db.cx.highest==9 && db.mss.corner==7 && db.mss.highest==7);
    assert(db.xo.corner==3 && db.xo.highest==3);
    std::vector<Command> log;
    auto write=[&](uint32_t a,uint32_t v){log.emplace_back(a,v);return true;};
    ThorModemArc arc{};
    assert(std::strcmp(arc.acquire(db,write).state,"baseline-unknown")==0 && log.empty());
    assert(arc.legacy(address[0],9,write));
    auto r = arc.acquire(db,write);
    assert(r.acknowledged==7 && r.inherited==1 && r.sent==6);
    assert((log==std::vector<Command>{{address[0],9},{address[1],7},{address[2],3}}));
    log.clear();
    auto previous=arc.acquire(db,write);
    assert(previous.acknowledged==7 && previous.inherited==7 && !previous.sent && log.empty());
    assert(arc.legacy(address[0],1,write) && log.back().second==9);
    assert(arc.legacy(address[1],0,write) && log.back().second==7);
    assert(arc.legacy(address[2],1,write) && log.back().second==3);
    assert(arc.legacy(0x50000,1,write) && log.back()==Command(0x50000,1));

    // No extra high floor is invented when the AP has already established
    // a lower baseline. The active modem minimum is applied to a later
    // low request, while a higher vote is delivered at its requested level.
    ThorModemArc low{};
    assert(low.legacy(address[0],4,write));
    auto raised=low.acquire(db,write);
    assert(raised.acknowledged==7 && raised.level[0]==6 && !raised.inherited);
    assert(low.legacy(address[0],7,write) && log.back().second==7);
    assert(low.legacy(address[0],2,write) && log.back().second==6);
    ThorModemArc retry{};
    assert(retry.legacy(address[0],9,write)); log.clear();
    auto refuseXo=[&](uint32_t a,uint32_t v){log.emplace_back(a,v);return a!=address[2];};
    r=retry.acquire(db,refuseXo);
    assert(r.acknowledged==3 && r.sent==6 && std::strcmp(r.state,"vote-failed")==0);
    assert(!retry.votes[2].known && retry.votes[2].retainedFloor==3);
    r=retry.acquire(db,write);
    assert(r.acknowledged==7 && r.inherited==3 && r.sent==4);
    for(unsigned i=0;i<3;++i) {
        auto changed=db;
        changed.mss.highest += (i==0);
        if(i==1) changed.xo.address+=16;
        if(i==2) changed.xo.corner=4;
        ThorModemArc fresh{};
        assert(fresh.legacy(address[0],9,write)); log.clear();
        assert(!fresh.acquire(changed,write).acknowledged && log.empty());
    }
    // A failed external CX request invalidates prior knowledge. Never
    // reuse its previous successful value when the completion is ambiguous.
    ThorModemArc unknown{};
    assert(unknown.legacy(address[0],9,write));
    assert(!unknown.legacy(address[0],5,[](uint32_t,uint32_t){return false;})); log.clear();
    assert(!unknown.acquire(db,write).acknowledged && log.empty());

    // Model the driver's single sleepable lock over the request and its ACK.
    // A legacy client runs against the active modem floor after acquisition.
    std::mutex lock;
    for(unsigned i=0;i<64;++i) {
        ThorModemArc concurrent{};
        assert(concurrent.legacy(address[0],9,write)); log.clear();
        std::thread modem([&]{std::lock_guard<std::mutex> guard(lock); assert(concurrent.acquire(db,write).acknowledged==7);});
        std::thread client([&]{std::lock_guard<std::mutex> guard(lock); assert(concurrent.legacy(address[0],9,write));});
        modem.join(); client.join();
        for(const auto &command: log) if(command.first==address[0]) assert(command.second==9);
    }
}
