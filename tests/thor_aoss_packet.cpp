// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../ThorModemAossPacket.h"
#include <array>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <thread>

int main()
{
    constexpr unsigned box = 0x128 / 4;
    std::array<uint32_t, kThorAossRamBytes / 4> ram{};
    unsigned writes = 0, kicks = 0;
    bool published = false;
    auto open = [&] {
        ram.fill(0xbabebabe);
        ram[0] = 0x4d41494c; ram[1] = 1;
        for (unsigned i = 0; i < 4; ++i) ram[3 + i] = ram[9 + i] = kThorAossUp;
        ram[13] = 0x2d8; ram[14] = 0x128;
        ram[box] = 0;
        writes = kicks = 0;
    };
    auto read = [&](unsigned i) {return ram.at(i);};
    auto write = [&](unsigned i, uint32_t value) {
        // The AP publishes only payload words plus its own length, and last
        // publishes the length. It never clears a timed-out packet.
        assert(i == box + 1 + writes || i == box);
        if (i == box) assert(value == writes * 4);
        ++writes;
        ram.at(i) = value;
    };
    auto stop = [] {return false;};
    auto noAck = [&] {++kicks;};
    auto on = [&](auto rd, auto kick, auto wait) {
        return thorAossSend(kThorModemOnPacket, rd, write, kick, wait, published);
    };
    const char expected[64] = "{class: image, res: load_state, name: modem, val: on}";
    open();
    auto modemAck = [&] {
        assert(ram[box] == 64 && writes == 17 && ram[box + 17] == 0xbabebabe);
        assert(std::memcmp(&ram[box + 1], expected, sizeof(expected)) == 0);
        ++kicks; ram[box] = 0;
    };
    assert(!on(read, modemAck, stop) && published && kicks == 1);
    open();
    auto ddrAck = [&] {
        assert(ram[box] == 36 && writes == 10 && ram[box + 10] == 0xbabebabe);
        const char ddr[36] = "{class: ddr, res: drvs_ddr_votes}";
        assert(!std::memcmp(&ram[box + 1], ddr, sizeof(ddr)));
        ++kicks; ram[box] = 0;
    };
    assert(!thorAossSend(kThorDdrPacket, read, write, ddrAck, stop, published) && published);
    open(); ram[box] = 36;
    assert(!std::strcmp(on(read, noAck, stop), "mailbox-busy") && !published && !writes && !kicks);
    open(); ram[14] += 4;
    assert(!std::strcmp(on(read, noAck, stop), "channel-unavailable") && !published && !writes);
    open();
    assert(!std::strcmp(on(read, noAck, stop), "ack-timeout") && published && ram[box] == 64);
    assert(!std::strcmp(on(read, noAck, stop), "mailbox-busy") && !published && writes == 17 && kicks == 1);
    open();
    auto corrupt = [&](unsigned i) {return i == box && writes ? 20u : read(i);};
    assert(!std::strcmp(on(corrupt, noAck, stop), "publication-changed") && published && !kicks);
    open();
    auto unverifiable = [&](unsigned i) {return i == box && writes ? 0u : read(i);};
    assert(!std::strcmp(on(unverifiable, noAck, stop), "cleared-before-doorbell") && published && kicks == 1);
    open();
    assert(!std::strcmp(on(read, [&] {ram[box] = 36;}, stop), "mailbox-changed") && published);
    open();
    assert(!std::strcmp(on(read, [&] {ram[12] = 0; ram[box] = 0;}, stop), "channel-changed") && published);
    open();
    auto lateAck = [&] {ram[box] = 0; return true;};
    assert(!on(read, noAck, lateAck) && published && kicks == 1);
    for (auto first : {kThorMssChannel, kThorMssMetadata}) {
        unsigned state = 0;
        auto second = first == kThorMssChannel ? kThorMssMetadata : kThorMssChannel;
        assert(!thorModemMayRequest(state, first) && !thorModemMayRequest(state, first));
        assert(thorModemMayRequest(state, second));
        assert(!thorModemMayRequest(state, second) && !thorModemMayRequest(state, first));
    }
    for (unsigned run = 0; run < 128; ++run) {
        unsigned state = 0;
        std::atomic<unsigned> fired{0};
        auto producer = [&](ThorAossPrerequisite signal) {
            for (unsigned i = 0; i < 16; ++i)
                if (thorModemMayRequest(state, signal)) ++fired;
        };
        std::thread a(producer, kThorMssMetadata), b(producer, kThorMssChannel);
        a.join(); b.join();
        assert(fired == 1);
    }
    std::puts("PASS modem/DDR wire format, fresh ACK, busy/timeout ownership, peer/layout changes, both prerequisite orders and 128 concurrent replays");
}
