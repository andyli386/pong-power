// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
namespace ThorQrtrProbe {
constexpr uint32_t Broadcast=0xffffffffu, ControlPort=0xfffffffeu;
constexpr unsigned HelloBytes=52;
// Socket address is configured from Thor's stock AF_QIPCRTR getsockname result.
constexpr unsigned Capacity=64, MaxFragments=4, LocalIntent=1, FollowupIntent=2;
struct Receiver {
    bool selected{}, stop{}, grantPending{}, completed{};
    unsigned size{}, grantEnd{}, used{}, remaining{}, fragments{};
    uint8_t bytes[504]{}; // Larger grants are confined to a pending UIM transaction.
    uint32_t word(unsigned off) const {
        return uint32_t(bytes[off]) | (uint32_t(bytes[off+1])<<8) |
               (uint32_t(bytes[off+2])<<16) | (uint32_t(bytes[off+3])<<24);
    }
    // Accept a complete v1 control record with an independently matching
    // payload command. Unrecognized or data packets remain unclassified.
    unsigned control() const {
        if (!completed || used!=52 || word(0)!=1 || word(20)!=20 ||
            (word(28)!=0xfffffffe && word(28)!=0xffff) || word(4)!=word(32)) return 0;
        const unsigned cmd=word(4);
        return cmd>=2 && cmd<=11 ? cmd : 0;
    }
    bool addressedHello(uint32_t local) const {
        return local!=Broadcast && local!=ControlPort && control()==2 && word(8)!=Broadcast &&
               word(8)!=local && word(8)!=ControlPort && word(12)==ControlPort && word(28)==ControlPort &&
               (word(24)==local || word(24)==Broadcast) && word(16)==0;
    }
    // Accept only an announcement for an endpoint on the directly identified peer.
    bool peerServer(uint32_t local,uint32_t peer) const {
        return control()==4 && local!=Broadcast && local!=ControlPort && peer!=local &&
               peer!=Broadcast && peer!=ControlPort && word(8)==peer && word(12)==ControlPort &&
               (word(24)==local || word(24)==Broadcast) && word(28)==ControlPort &&
               word(16)==0 && word(36)!=0 && word(44)==peer && word(48)!=0 && word(48)<ControlPort;
    }
    bool fits(unsigned cmd,unsigned n,unsigned left) const {
        if (!n || n>size-used || left>size-used-n || fragments>=MaxFragments ||
            (left && fragments+1==MaxFragments)) return false;
        return fragments ? cmd==12 && n+left==remaining : cmd==9;
    }
};
}
