// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../ThorPas4Session.h"
#include <cassert>
#include <cstdio>
using namespace ThorPas4;

int main()
{
    WakeQueues q{};
    assert(!q.take(0) && !q.signal(17,7));
    assert(q.signal(0x12345,1) && !q.take(1) && q.take(0x12345) && !q.take(0x12345));
    assert(q.signal(77,1) && q.signal(77,1) && q.take(77) && q.take(77) && !q.take(77));
    assert(q.signal(9,2) && q.take(9) && q.take(9));
    for (unsigned i=0;i<15;i++) assert(q.signal(100+i,1));
    assert(!q.signal(99,1) && q.take(104) && q.signal(99,1));
    WakeQueues late{};
    bool failed = false;
    unsigned sleeps = 0;
    assert(waitForWake(late,42,failed,[&](bool expired) {
        if (sleeps++==0) { assert(!expired); return true; }
        assert(expired);
        if (sleeps==2) assert(late.signal(41,1));
        else assert(late.signal(42,1));
        return false;
    }));
    assert(sleeps==3 && late.take(41) && !late.take(42));
    assert(late.signal(42,1));
    assert(waitForWake(late,42,failed,[](bool){assert(false);return false;}));
    assert(!waitForWake(late,42,failed,[&](bool){failed=true;return false;}));
    const Args init{0x42000201,0x82,4,0xfed14000,0};
    unsigned n=0;
    auto r = uninterrupted(init,[&](Args a,uint64_t a6) -> Result {
        assert(a.a==4 && a.b==0xfed14000 && a.types==0x82);
        assert(!n ? a.function==init.function && !a6 : a.function==1 && a6==0xabc+n);
        return n++<3 ? Result{1,0,0,0,0xabc+n} : Result{0,0,0,0,0};
    });
    assert(n==4 && !r.status);
    n=0;
    r=uninterrupted(init,[&](Args,uint64_t) -> Result {return {1,0,0,0,++n};});
    assert(r.status<0 && n==1024 && r.a6==1024);
    WakeQueues wake{};
    unsigned step=0,delay=0,wait=0,signal=0;
    r=transact(init,[&](Args a) -> Result {
        switch(step++) {
        case 0: assert(a.function==init.function); return {2,0x57,0x456,0,0};
        case 1: assert(a.function==0x42002402 && a.types==1 && a.a==0x456); return {-12,0,0,0,0};
        case 2: assert(a.function==0x42002402 && a.a==0x456); return {3,0xca,0x789,1,0};
        default: assert(a.function==0x42002401 && a.a==0x789 && !signal); return {0,0,0,0,0};
        }
    },[&](uint32_t id){++wait; assert(!wake.take(id)); assert(wake.signal(id,1)); return wake.take(id);},
    [&](uint32_t id,uint32_t flags){++signal; return wake.signal(id,flags);},[&]{++delay;});
    assert(!r.status && step==4 && wait==1 && delay==1 && signal==1 && wake.take(0xca));
    auto signalNo=[](uint32_t,uint32_t){assert(false);return false;};
    auto waitNo=[](uint32_t){return false;};
    auto delayNo=[](){assert(false);};
    for (int which=0;which<4;which++) {
        unsigned calls=0;
        r=transact(init,[&](Args) -> Result {
            ++calls;
            if (which==0) return {2,3,9,0,0};
            if (which==1) return {3,3,9,7,0};
            if (which==2) return {2,uint64_t(1)<<40,9,0,0};
            return calls==1 ? Result{3,3,9,1,0} : Result{-1,0,0,0,0};
        },waitNo,signalNo,delayNo);
        assert(r.status<0 && calls==(which==3 ? 2U:1U));
    }
    delay=0;
    r=transact(init,[](Args)->Result{return {-12,0,0,0,0};},waitNo,signalNo,[&]{++delay;});
    assert(r.status==-12 && delay==20);
    auto get=waitCommand(GetContext,0);
    assert(get.function==0x42002403 && !get.types && !get.a && !get.b && !get.c);
    for(int fail=0;fail<4;fail++){
        unsigned commands=0,loads=0;
        const auto stage=stageImage(0xfed14000,0x8bc00000,0x13200000,[&](uint32_t cmd,Args a){
            ++commands;
            assert(a.a==4 && a.function==qcom_scm_fn(2,cmd));
            if (cmd==1) assert(commands==1 && a.b==0xfed14000 && !a.c && a.types==0x82);
            else assert(cmd==2 && commands==2 && a.b==0x8bc00000 && a.c==0x13200000 && a.types==3);
            return (cmd==1 && fail!=0) || (cmd==2 && fail!=1);
        },[&]{++loads;return fail==3;});
        assert(stage==static_cast<Stage>(fail) && commands==(fail ? 2U:1U) && loads==(fail>=2));
    }
    puts("PASS Thor PAS4 session, early/late notifications, A6, EBUSY, ACK, signed loader ordering");
}
