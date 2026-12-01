// SPDX-License-Identifier: BSD-2-Clause-Patent
// v228: the two AP-side services the modem waits for before it finishes booting.
//
// Up to v227 the modem was brought to READY, its QRTR HELLO was answered by a
// bounded recorder, two of its services (SSCTL 43, SERVREG 66) were logged and it
// was stopped again. The same two services are all MIX Fold 2 (same SoC family,
// same MPSS generation) sees until an AP-side rmtfs serves the modem's EFS; with
// one, its modem advertises 45 services and stays up in OFFLINE mode.
//
// This runs on the QcomGlink transport that is byte-identical in Pong, Fold 2 and
// Thor. Protocol handling follows Fold 2's verified ZizhanMpss.cpp/ZizhanRmtfs.h:
//   * QRTR HELLO is answered and the AP announces a SERVREG locator (service 0x40,
//     instance 0x101, from Thor's own modem_a directory) and rmtfs (service 14,
//     instance 1).
//   * rmtfs answers OPEN/CLOSE/RW_IOVEC/ALLOC_BUFF/GET_DEV_ERROR. Each EFS
//     partition (modemst1, modemst2, fsg, fsc) is read once into a RAM shadow;
//     modem writes land in the shadow only, so nothing on the phone's storage
//     changes. The shared buffer is Thor's reserved RMTFS lease, lent to the modem
//     with the secure-world MP_ASSIGN call first.
//   * After 20 s two read-only QMI requests are sent when the modem advertises
//     the services: DMS Get Operating Mode (0x2d) and UIM Get Card Status (0x2f).
// Nothing here sends a state-changing QMI message, so no radio transmit.
//
// The worker returns to the unchanged stop path (SMP2P stop, PAS shutdown, AOSS
// load off). Every exit leaves the partitions and the phone's storage untouched.
#include "QcomGlink.h"
#include "ThorPdLocator.h"
#include "ThorUimStatus.h"

namespace ThorServe {
constexpr uint32_t kControl = 0xfffffffeu, kApps = 1, kModem = 0;
// v237: the modem's SMEM host id is 1 (every other partition lookup in QcomSmem.c uses it);
// kModem is its QRTR node id (0).  The APPS-to-modem partition was looked up with 0 and never found.
constexpr uint32_t kSmemModemHost = 1;
constexpr uint32_t kPdmPort = 0x4002, kRmtfsPort = 0x4001, kDmsPort = 0x4003, kUimPort = 0x4004, kNasPort = 0x4005;
constexpr uint32_t kTftpPort = 0x4006;   // v273: the file service of the modem (TFTP over QRTR), a probe
// v273: the TFTP service of linux-msm/tqftpserv is QRTR service 4096, instance 1: what a Linux phone runs for its modem
// beside rmtfs, and what the modem is never offered here.  The modem refuses to go online for want of its radio
// software's start (DMS error 52 with the parameter 1); on Linux that software gets its configuration files through
// that service (mcfg).  So it is announced, and every packet that comes to it is said in the log; nothing is served yet: a
// request is answered with an error packet, which ends it.
constexpr uint32_t kTftpService = 4096, kTftpInstance = 1;
unsigned gTftpRequests, gTftpLogged, gTftpReported;
constexpr uint32_t kIntentBytes = 0x4400, kIntents = 4, kSector = 512, kFifoBytes = 0x4000;
constexpr unsigned kMaxReply = 384, kMaxChunk = 128 * 1024, kMaxPart = 16 * 1024 * 1024;
constexpr uint32_t kVmidHlos = 3, kVmidMssMsa = 15, kPermRw = 0x6;
// v237: the audio processor and the battery service start after this trial, so it is held to 24 s
// (was 60 s; the read-only queries go out at 12 s instead of 20 s).
constexpr unsigned kWatchMs = 24000, kEarlyMs = 25000, kQueryMs = 12000;
constexpr unsigned kDmsService = 2, kNasService = 3, kWdsService = 1, kUimService = 11;
// BSD errno values; this translation unit does not include <sys/errno.h>.
constexpr int kErrIo = 5, kErrTooBig = 7, kErrNoMemory = 12, kErrNotSupported = 45;

QcomGlink gGlink;
QcomGlinkChannel *gIpcrtr;
uint8_t gStore[kIntents * kIntentBytes];
volatile uint8_t *gSmem;
volatile uint32_t *gDoorbell;
IOMemoryMap *gBufMap, *gArgsMap;
volatile uint8_t *gBuf, *gArgs;
uint64_t gBufPhys, gBufBytes;
bool gOn, gHello, gHelloQueued, gAnnounced, gAssigned, gRfsReady, gDmsAsked;
// v264: thor-modem-keep. The modem is not stopped after the watch: the loop runs on, the modem is asked to go
// online once (DMS Set Operating Mode: the first request of this file that changes the modem's state; with a
// SIM it registers on the network as any phone does), and its mode, the SIM and the network are asked again.
// Nothing else is sent. gSettled is called once the modem's services are up (the audio processor starts then).
bool gKeep, gSettledCalled, gOnlineSeen;
unsigned gNasAnswered, gOnlineAsks, gOnlineAt, gOnlineReads, gCardReads, gNasAsks, gByes, gDelServers, gHellos;
uint32_t gNasPeer;
uint64_t gNextCard, gNextNas, gNextMode, gNextOnline;
char gDmsModeHex[3 * 48 + 1];         // v267: the parameters of the last Get Operating Mode answer that were logged
unsigned gDmsModeShown;
uint16_t gTxn;
void (*gSettled)();
uint32_t gDmsPeer, gUimPeer, gServiceMask, gDmsAnswered, gUimAnswered;
struct Part { const char *path; uint8_t *shadow; uint64_t bytes, allocated; bool open; };
Part gParts[4] = {{"/boot/modem_fs1", nullptr, 0, 0, false}, {"/boot/modem_fs2", nullptr, 0, 0, false},
                  {"/boot/modem_fsg", nullptr, 0, 0, false}, {"/boot/modem_fsc", nullptr, 0, 0, false}};
QcomSmemPartition gPart{};
// Packets the remote could not take yet (no free intent, no FIFO room), oldest first.
struct Pending { bool valid; uint32_t type, node, port, from; uint16_t bytes; uint8_t data[kMaxReply]; } gPending[4];
unsigned gCtlLogged, gDataLogged, gServers, gPdmRequests, gReqs, gReads, gWrites, gRefused, gDropped, gCorrupt;
unsigned gWordReads, gWordSkipped;   // v237: modem entry samples read, and skipped as unstable or unpublished
uint64_t gReadBytes, gWriteBytes, gMaxIoBytes;
int gSmemPart;

static uint64_t elapsedMs(uint64_t since)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - since, &ns);
    return ns / 1000000;
}
static void kick(void *)
{
    __asm__ volatile("dsb oshst" ::: "memory");
    *gDoorbell = qcom_ipcc_id(2, QCOM_IPCC_SIGNAL_GLINK_QMP);
    __asm__ volatile("dsb oshst" ::: "memory");
}
static uint32_t get32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static uint16_t get16(const uint8_t *p) { return uint16_t(p[0] | (p[1] << 8)); }
static void put16(uint8_t *p, uint32_t n) { p[0] = uint8_t(n); p[1] = uint8_t(n >> 8); }

/* One QRTR packet: header (version, type, source, confirm, length, destination), then a 4-byte aligned body. */
static bool sendNow(uint32_t type, uint32_t dstNode, uint32_t dstPort, uint32_t srcPort, const uint8_t *payload, uint32_t len)
{
    static uint8_t pkt[32 + kMaxReply];
    if (len > kMaxReply) return false;
    const uint32_t h[8] = {1, type, kApps, srcPort, 0, len, dstNode, dstPort};
    memcpy(pkt, h, 32);
    memcpy(pkt + 32, payload, len);
    const uint32_t total = (32 + len + 3) & ~3u;
    for (uint32_t i = 32 + len; i < total; ++i) pkt[i] = 0;
    return qcom_glink_send(&gGlink, gIpcrtr, pkt, total) == QcomGlinkOk;
}
/* A packet that cannot go out yet is kept, in order, and retried after every poll. */
static bool send(uint32_t type, uint32_t node, uint32_t port, uint32_t from, const uint8_t *payload, uint32_t len)
{
    if (gIpcrtr && gIpcrtr->up && sendNow(type, node, port, from, payload, len)) return true;
    unsigned slot = 4;
    for (unsigned i = 0; i < 4; ++i) if (!gPending[i].valid) { slot = i; break; }
    if (slot == 4 || len > kMaxReply) { ++gDropped; return false; }
    gPending[slot] = {};
    gPending[slot].valid = true; gPending[slot].type = type; gPending[slot].node = node;
    gPending[slot].port = port; gPending[slot].from = from; gPending[slot].bytes = uint16_t(len);
    memcpy(gPending[slot].data, payload, len);
    return false;
}
static unsigned pending()
{
    unsigned n = 0;
    for (const auto &p : gPending) n += p.valid;
    return n;
}
static void flush()
{
    unsigned i = 0;
    while (i < 4 && gPending[i].valid) {
        if (!(gIpcrtr && gIpcrtr->up)) return;
        Pending &p = gPending[i];
        if (sendNow(p.type, p.node, p.port, p.from, p.data, p.bytes)) {
            if (p.type == 2) gHello = true;   // our HELLO finally left
            for (unsigned j = i; j < 3; ++j) gPending[j] = gPending[j + 1];
            gPending[3] = {};
            // Stay here: the next waiting packet has moved into this slot.
        } else ++i;
    }
}
static void sendHello()
{
    uint32_t pkt[13] = {};
    pkt[0] = 1; pkt[1] = 2;                 // version 1, HELLO
    pkt[2] = kApps; pkt[3] = kControl;      // from APPS' control port
    pkt[5] = 20;                            // 16-byte node mask after the command
    pkt[6] = 0xffffffffu; pkt[7] = kControl;
    pkt[8] = 2;                             // QRTR_TYPE_HELLO
    // The QRTR header is built by sendNow(); the HELLO body is the command and its node mask.
    gHello = send(2, 0xffffffffu, kControl, kControl, reinterpret_cast<const uint8_t *>(pkt + 8), sizeof pkt - 8 * sizeof pkt[0]);
    gHelloQueued = true;
    IOLog("THOR SERVE V228: qrtr hello sent=%u\n", unsigned(gHello));
}
static void announce()
{
    const uint32_t pdm[5] = {4, ThorPdLocator::Service, ThorPdLocator::Instance, kApps, kPdmPort};
    const uint32_t rfs[5] = {4, 14, 0x1, kApps, kRmtfsPort};
    const uint32_t tftp[5] = {4, kTftpService, kTftpInstance, kApps, kTftpPort};
    const bool a = send(4, kModem, kControl, kControl, reinterpret_cast<const uint8_t *>(pdm), sizeof pdm);
    const bool b = gRfsReady && send(4, kModem, kControl, kControl, reinterpret_cast<const uint8_t *>(rfs), sizeof rfs);
    const bool c = send(4, kModem, kControl, kControl, reinterpret_cast<const uint8_t *>(tftp), sizeof tftp);
    IOLog("THOR SERVE V228: announced locator=%u service=%#x instance=%#x port=%#x rmtfs=%u service=14 instance=1 port=%#x "
          "buffer=%#llx+%#llx assigned=%u\n", unsigned(a), ThorPdLocator::Service, ThorPdLocator::Instance, kPdmPort,
          unsigned(b), kRmtfsPort, (unsigned long long)gBufPhys, (unsigned long long)gBufBytes, unsigned(gAssigned));
    IOLog("THOR SERVE V273: tftp announced=%u service=%u instance=%u port=%#x (a probe: a request is said and refused)\n",
          unsigned(c), kTftpService, kTftpInstance, kTftpPort);
}

/* SERVREG locator: which protection domains provide a service. Thor's table is its own modem_a registry. */
static void pdmHandle(uint32_t srcNode, uint32_t srcPort, const uint8_t *q, uint32_t n)
{
    if (n < 7 || q[0] != 0) return;
    const uint16_t txn = get16(q + 1), msg = get16(q + 3), len = get16(q + 5);
    if (7u + len > n) return;
    const uint8_t *named = nullptr;
    unsigned length = 0;
    uint32_t offset = 0;
    bool offsetSeen = false;
    for (uint32_t at = 7; at + 3 <= 7u + len;) {
        const uint8_t t = q[at];
        const uint16_t l = get16(q + at + 1);
        at += 3;
        if (l > 7u + len - at) break;
        if (t == 0x01 && !named && l && l <= 64) { named = q + at; length = l; }
        else if (t == 0x10 && !offsetSeen && l == 4) { offsetSeen = true; offset = get32(q + at); }
        at += l;
    }
    ++gPdmRequests;
    static uint8_t r[32 + kMaxReply];
    uint32_t o = 7;
    auto tlv = [&](uint8_t t, const void *v, uint16_t l) {
        if (o + 3u + l > sizeof r) return;   // v237: the reply never leaves its buffer
        r[o] = t; put16(r + o + 1, l); memcpy(r + o + 3, v, l); o += 3 + l;
    };
    const uint16_t failure = msg == 0x21 ? 0u : 94u;   // QMI_ERR_NOT_SUPPORTED_V01
    const uint8_t answer[4] = {uint8_t(failure != 0), 0, uint8_t(failure), uint8_t(failure >> 8)};
    tlv(0x02, answer, 4);
    const uint8_t mask = !failure && named ? ThorPdLocator::providers(named, length) : 0;
    unsigned total = 0, skipped = 0, listed = 0;
    for (unsigned i = 0; i < 7; ++i) if (mask & (1u << i)) ++total;
    if (!failure) {
        const uint16_t all = uint16_t(total), revision = 1;
        tlv(0x10, &all, 2);
        tlv(0x11, &revision, 2);
        uint8_t list[ThorPdLocator::MaxWire];
        unsigned L = 1;                      // [0] is the number of entries in this reply
        for (unsigned i = 0; i < 7; ++i) {
            if (!(mask & (1u << i)) || (skipped++ < offset)) continue;
            const unsigned chars = unsigned(strlen(ThorPdLocator::domains[i].name));
            if (L + chars + 10 > sizeof list) break;
            list[L++] = uint8_t(chars);
            memcpy(list + L, ThorPdLocator::domains[i].name, chars);
            L += chars;
            const uint32_t instance = ThorPdLocator::domains[i].instance, data = 0;
            memcpy(list + L, &instance, 4); L += 4;
            list[L++] = 0;                    // service_data_valid
            memcpy(list + L, &data, 4); L += 4;
            ++listed;
        }
        list[0] = uint8_t(listed);            // a paged reply carries fewer entries than the total
        tlv(0x12, list, uint16_t(L));
    }
    r[0] = 2; put16(r + 1, txn); put16(r + 3, msg); put16(r + 5, o - 7);
    (void)send(1, srcNode, srcPort, kPdmPort, r, o);
    char name[65] = {};
    if (named) { memcpy(name, named, length); name[length] = 0; }
    IOLog("THOR SERVE V228: locator request msg=%#x txn=%u name='%s' offset=%u from=%u:%#x -> total=%u listed=%u\n",
          msg, txn, name, offset, srcNode, srcPort, total, listed);
}

/* ---- rmtfs ------------------------------------------------------------------------- */
static int openPart(Part &p, unsigned slot)
{
    if (p.open) return 0;
    if (!pong_ufs_factory_nv) return kErrNotSupported;
    uint64_t bytes = 0;
    int rc = pong_ufs_factory_nv(slot, 0, nullptr, 0, &bytes);
    if (rc) return rc;
    if (!bytes || bytes > kMaxPart) return kErrTooBig;
    p.shadow = static_cast<uint8_t *>(IOMallocData(bytes));
    if (!p.shadow) return kErrNoMemory;
    p.allocated = bytes;
    for (uint64_t off = 0; off < bytes && !rc; off += kMaxChunk) {
        const uint32_t count = uint32_t(bytes - off < kMaxChunk ? bytes - off : kMaxChunk);
        uint64_t whole = 0;
        rc = pong_ufs_factory_nv(slot, off, p.shadow + off, count, &whole);
        if (!rc && whole != bytes) rc = kErrIo;
    }
    if (rc) { IOFreeData(p.shadow, p.allocated); p.shadow = nullptr; p.allocated = 0; return rc; }
    p.bytes = bytes;
    p.open = true;
    return 0;
}
static void closeParts()
{
    for (auto &p : gParts) {
        if (p.shadow) IOFreeData(p.shadow, p.allocated);
        p.shadow = nullptr; p.bytes = p.allocated = 0; p.open = false;
    }
}
/* One QMI request to our rmtfs port. Builds the response and sends it. */
static void rfsHandle(uint32_t srcNode, uint32_t srcPort, const uint8_t *q, uint32_t n)
{
    if (n < 7 || q[0] != 0) return;
    const uint16_t txn = get16(q + 1), msg = get16(q + 3), len = get16(q + 5);
    if (7u + len > n) return;
    const uint8_t *tl[8] = {};
    uint16_t tlen[8] = {};
    for (uint32_t at = 7; at + 3 <= 7u + len;) {
        const uint8_t t = q[at];
        const uint16_t l = get16(q + at + 1);
        if (at + 3 + l > 7u + len) break;
        if (t < 8) { tl[t] = q + at + 3; tlen[t] = l; }
        at += 3 + l;
    }
    ++gReqs;
    static uint8_t r[32 + kMaxReply];
    uint32_t o = 7;
    uint16_t result = 0, error = 0;
    uint8_t extraT = 0, extra[8] = {}, extraL = 0;
    switch (msg) {
    case 0x0001: {   // OPEN: path -> caller id
        char path[48] = "";
        if (tl[1]) {
            const uint32_t k = tlen[1] < sizeof path - 1 ? tlen[1] : sizeof path - 1;
            memcpy(path, tl[1], k); path[k] = 0;
        }
        int which = -1;
        for (int i = 0; i < 4; ++i) if (!strcmp(path, gParts[i].path)) which = i;
        const int rc = which >= 0 ? openPart(gParts[which], unsigned(which)) : -1;
        IOLog("THOR SERVE V228: rmtfs open '%s' -> id=%d rc=%d bytes=%llu shadow=%u\n", path, which, rc,
              which >= 0 ? (unsigned long long)gParts[which].bytes : 0ull, which >= 0 && gParts[which].open);
        if (rc) { result = 1; error = 0x10; ++gRefused; }
        else { extraT = 0x10; const uint32_t id = uint32_t(which); memcpy(extra, &id, 4); extraL = 4; }
        break;
    }
    case 0x0002:     // CLOSE
        break;
    case 0x0003: {   // RW_IOVEC: caller id, direction (0 read, 1 write), iovec[] {sector, buffer offset, sectors}
        const uint32_t id = tl[1] && tlen[1] >= 4 ? get32(tl[1]) : 99;
        const uint8_t dir = tl[2] && tlen[2] >= 1 ? tl[2][0] : 0xff;
        bool ok = id < 4 && gParts[id].open && gRfsReady && tl[3] && tlen[3] >= 1 && dir <= 1;
        const uint8_t count = ok ? tl[3][0] : 0;
        ok = ok && 1u + 12u * count <= tlen[3];
        uint64_t moved = 0;
        for (unsigned i = 0; ok && i < count; ++i) {
            const uint8_t *v = tl[3] + 1 + 12 * i;
            // phys_offset is the absolute physical address inside the buffer ALLOC_BUFF handed out.
            const uint64_t sector = get32(v), phys = get32(v + 4), bytes = uint64_t(get32(v + 8)) * kSector;
            if (!bytes || phys < gBufPhys || phys - gBufPhys + bytes > gBufBytes ||
                sector * kSector + bytes > gParts[id].bytes || ((phys - gBufPhys) & 7)) {
                IOLog("THOR SERVE V228: rmtfs iovec out of range id=%u dir=%u sector=%llu phys=%#llx bytes=%llu\n",
                      id, dir, (unsigned long long)sector, (unsigned long long)phys, (unsigned long long)bytes);
                ok = false; break;
            }
            const uint64_t off = phys - gBufPhys;
            uint8_t *shadow = gParts[id].shadow + sector * kSector;
            if (dir == 0) {
                // EFS partition into the modem's buffer.
                for (uint64_t b = 0; b < bytes; b += 8) {
                    uint64_t w; memcpy(&w, shadow + b, 8);
                    *reinterpret_cast<volatile uint64_t *>(gBuf + off + b) = w;
                }
                gReadBytes += bytes; ++gReads;
            } else {
                // The modem's write lands in the RAM shadow only.
                for (uint64_t b = 0; b < bytes; b += 8) {
                    const uint64_t w = *reinterpret_cast<const volatile uint64_t *>(gBuf + off + b);
                    memcpy(shadow + b, &w, 8);
                }
                gWriteBytes += bytes; ++gWrites;
            }
            moved += bytes;
        }
        if (moved > gMaxIoBytes) gMaxIoBytes = moved;
        if (!ok) { result = 1; error = 0x10; ++gRefused;
                  IOLog("THOR SERVE V228: rmtfs rw_iovec refused id=%u dir=%u count=%u\n", id, dir, count); }
        break;
    }
    case 0x0004: {   // ALLOC_BUFF: caller id, size -> physical address
        const uint32_t size = tl[2] && tlen[2] >= 4 ? get32(tl[2]) : 0;
        IOLog("THOR SERVE V228: rmtfs alloc_buff size=%u -> %#llx (assigned=%u)\n", size,
              (unsigned long long)gBufPhys, unsigned(gAssigned));
        if (!size || size > gBufBytes || !gRfsReady) { result = 1; error = 0x10; ++gRefused; }
        else { extraT = 0x10; const uint64_t a = gBufPhys; memcpy(extra, &a, 8); extraL = 8; }
        break;
    }
    case 0x0005:     // GET_DEV_ERROR -> status 0
        extraT = 0x10; extra[0] = 0; extraL = 1;
        break;
    default:
        IOLog("THOR SERVE V228: rmtfs unknown msg=%#x len=%u\n", msg, len);
        result = 1; error = 0x1e;
    }
    r[o] = 0x02; put16(r + o + 1, 4); memcpy(r + o + 3, &result, 2); memcpy(r + o + 5, &error, 2);
    o += 7;
    if (extraT) { r[o] = extraT; put16(r + o + 1, extraL); memcpy(r + o + 3, extra, extraL); o += 3 + extraL; }
    r[0] = 2; put16(r + 1, txn); put16(r + 3, msg); put16(r + 5, o - 7);
    (void)send(1, srcNode, srcPort, kRmtfsPort, r, o);
}

/* Lend the shared buffer to the modem (HLOS RW + MSS_MSA RW), as Linux qcom_scm_assign_mem does for rmtfs. */
static bool assignBuffer(uint64_t argsPhys)
{
    volatile uint8_t *a = gArgs;
    const uint64_t mem[2] = {gBufPhys, gBufBytes};
    const uint32_t src[1] = {kVmidHlos};
    struct Perm { uint32_t vmid, perm; uint64_t ctx; uint32_t ctxSize, unused; } dst[2] = {
        {kVmidHlos, kPermRw, 0, 0, 0}, {kVmidMssMsa, kPermRw, 0, 0, 0}};
    for (unsigned i = 0; i < sizeof mem; ++i) a[i] = reinterpret_cast<const uint8_t *>(mem)[i];
    for (unsigned i = 0; i < sizeof src; ++i) a[0x100 + i] = reinterpret_cast<const uint8_t *>(src)[i];
    for (unsigned i = 0; i < sizeof dst; ++i) a[0x200 + i] = reinterpret_cast<const uint8_t *>(dst)[i];
    volatile uint64_t *extra = reinterpret_cast<volatile uint64_t *>(a + 0x800);
    extra[0] = sizeof src; extra[1] = argsPhys + 0x200; extra[2] = sizeof dst; extra[3] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    // QCOM_SCM_SVC_MP (0x0c) / QCOM_SCM_MP_ASSIGN (0x16): seven arguments, the fourth onwards in a
    // memory block whose physical address goes in x5. Types: RO, VAL, RO, VAL, RO, VAL, VAL.
    const uint32_t arginfo = 7u | (1u << 4) | (1u << 8) | (1u << 12);
    if (!pong_scm_call_lock()) return false;
    int64_t x0 = -1; uint64_t x1 = 0;
    bool held = true;
    for (unsigned busy = 0; busy < 20; ++busy) {
        uint64_t function = qcom_scm_fn(0x0cu, 0x16u), session = 0;
        unsigned resumes = 0;
        for (;;) {
            register uint64_t r0 __asm__("x0") = function, r1 __asm__("x1") = arginfo, r2 __asm__("x2") = argsPhys,
                r3 __asm__("x3") = sizeof mem, r4 __asm__("x4") = argsPhys + 0x100, r5 __asm__("x5") = argsPhys + 0x800,
                r6 __asm__("x6") = session, r7 __asm__("x7") = 0;
#ifndef THOR_SERVE_HOST_TEST
            __asm__ volatile("smc #0" : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
#else
            r0 = 0; r1 = 0;   // the host harness has no secure world: the assignment is accepted
#endif
            x0 = int64_t(r0); x1 = r1;
            if (x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000) break;
            function = QCOM_SCM_INTERRUPTED;
            session = r6;
        }
        if (x0 != QCOM_SCM_V2_EBUSY) break;
        // v237: the secure-call gate is shared; a busy secure world must not hold others out
        // while this thread waits for its retry.
        pong_scm_call_unlock(); held = false;
        IOSleep(30);
        if (!pong_scm_call_lock()) break;
        held = true;
    }
    if (held) pong_scm_call_unlock();
    IOLog("THOR SERVE V228: assign buffer=%#llx+%#llx to HLOS+MSS_MSA x0=%lld x1=%#llx\n",
          (unsigned long long)gBufPhys, (unsigned long long)gBufBytes, (long long)x0, (unsigned long long)x1);
    return x0 == 0;
}
static bool mapRange(IOMemoryMap *&map, volatile uint8_t *&va, uint64_t phys, uint64_t bytes)
{
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, bytes);
    if (!memory) return false;
    map = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
    memory->release();
    va = map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) : nullptr;
    return va != nullptr && map->getLength() == bytes;
}
static bool rfsSetup()
{
    // The secure call's argument block takes the last page of the modem metadata
    // lease: INIT_IMAGE consumed the 5,884-byte metadata long before this runs.
    uint64_t metadata = 0;
    if (!PongLowDma::rmtfsAddress(gBufPhys) || !PongLowDma::modemMetadataAddress(metadata) ||
        PongLowDma::ModemMetadataBytes < 0x2000 ||
        !mapRange(gArgsMap, gArgs, metadata + PongLowDma::ModemMetadataBytes - 0x1000, 0x1000)) {
        IOLog("THOR SERVE V228: rmtfs lease unavailable metadata=%#llx\n", (unsigned long long)metadata);
        return false;
    }
    gBufBytes = PongLowDma::RmtfsBytes;
    if (!mapRange(gBufMap, gBuf, gBufPhys, gBufBytes)) {
        IOLog("THOR SERVE V228: rmtfs buffer map failed\n");
        return false;
    }
    for (uint64_t i = 0; i < gBufBytes; i += 8) *reinterpret_cast<volatile uint64_t *>(gBuf + i) = 0;
    gAssigned = assignBuffer(metadata + PongLowDma::ModemMetadataBytes - 0x1000);
    gRfsReady = gAssigned;
    return gRfsReady;
}
static void rfsTeardown()
{
    closeParts();
    if (gBufMap) { __asm__ volatile("dsb sy" ::: "memory"); gBufMap->release(); gBufMap = nullptr; }
    if (gArgsMap) { gArgsMap->release(); gArgsMap = nullptr; }
    gBuf = gArgs = nullptr;
}

/* ---- QRTR on IPCRTR ----------------------------------------------------------------- */
static void state(void *, QcomGlinkChannel *, int up)
{
    IOLog("THOR SERVE V228: glink IPCRTR %s rx=%u tx=%u version_agreed=%u\n", up ? "up" : "down",
          gGlink.rx_messages, gGlink.tx_messages, unsigned(gGlink.version_agreed));
}
/* Read-only answers: QMI result, then the one field each request asks for. */
static void qmiAnswer(uint32_t service, uint32_t srcNode, uint32_t srcPort, const uint8_t *q, uint32_t n)
{
    if (n < 7 || q[0] != 2) return;
    const uint16_t txn = get16(q + 1), msg = get16(q + 3), len = get16(q + 5);
    if (7u + len > n) return;
    uint16_t result = 0xffff, error = 0xffff;
    uint8_t mode = 0xff;
    ThorUimStatus::Query card{};
    bool cardsParsed = false;
    for (uint32_t at = 7; at + 3 <= 7u + len;) {
        const uint8_t t = q[at];
        const uint16_t l = get16(q + at + 1);
        at += 3;
        if (l > 7u + len - at) break;
        if (t == 0x02 && l == 4) { result = get16(q + at); error = get16(q + at + 2); }
        else if (t == 0x01 && msg == 0x2d && l >= 1) mode = q[at];
        else if (t == 0x10 && msg == 0x2f) cardsParsed = ThorUimStatus::cards(q + at, l, card);
        at += l;
    }
    if (service == kDmsService) {
        ++gDmsAnswered;
        // v264: only the answer to Get Operating Mode (0x2d carries the mode in TLV 1) says that the modem is online
        if (msg == 0x2d && result == 0 && mode == 0) gOnlineSeen = true;
        // v267: the parameters as they came (at most 48 bytes) with every answer to Set Operating Mode, and with an answer to Get
        // Operating Mode whose parameters changed.  The one request of v265 was refused three seconds after the services came,
        // with QMI error 52 (the protocol's list names it DEVICE_NOT_READY).
        char hex[3 * 48 + 1];
        unsigned shown = 0;
        for (uint32_t at = 7; at < 7u + len && at < n && shown < 48; ++at, ++shown) snprintf(hex + 3 * shown, 4, "%02x ", q[at]);
        hex[3 * shown] = 0;
        const bool changed = msg == 0x2d && (shown != gDmsModeShown || memcmp(hex, gDmsModeHex, 3 * shown + 1) != 0);
        if (msg == 0x2e || changed) {
            if (changed) { memcpy(gDmsModeHex, hex, sizeof hex); gDmsModeShown = shown; }
            IOLog("THOR SERVE V267: dms answer msg=%#x txn=%u result=%u error=%u parameters=%u shown=%u bytes=%s\n",
                  msg, txn, result, error, len, shown, hex);
        }
        IOLog("THOR SERVE V228: dms operating_mode msg=%#x txn=%u result=%u error=%u mode=%u from=%u:%#x\n",
              msg, txn, result, error, mode, srcNode, srcPort);
    } else if (service == kUimService) {
        ++gUimAnswered;
        IOLog("THOR SERVE V228: uim card_status msg=%#x txn=%u result=%u error=%u parsed=%u slots=%u present=%u absent=%u fault=%u from=%u:%#x\n",
              msg, txn, result, error, unsigned(cardsParsed), card.slots, card.present, card.absent, card.fault, srcNode, srcPort);
    } else {
        // v264: the network's answers as they came (at most 48 bytes of the parameters, to read offline)
        ++gNasAnswered;
        char hex[3 * 48 + 1];
        unsigned shown = 0;
        for (uint32_t at = 7; at < 7u + len && at < n && shown < 48; ++at, ++shown) snprintf(hex + 3 * shown, 4, "%02x ", q[at]);
        hex[3 * shown] = 0;
        IOLog("THOR SERVE V264: nas answer msg=%#x txn=%u result=%u error=%u parameters=%u shown=%u bytes=%s\n",
              msg, txn, result, error, len, shown, hex);
    }
}
/* v273: a packet to the file service.  TFTP numbers are big-endian: 1 a read request, 2 a write request, then the name of
 * the file and its options as text with closing zeros.  A request is said (at most sixteen) and refused: an error packet (5,
 * code 1: file not found) ends the transfer on the modem's side. */
static void tftpHandle(uint32_t srcNode, uint32_t srcPort, const uint8_t *q, uint32_t n)
{
    if (n < 2) { ++gTftpRequests; return; }
    const unsigned opcode = unsigned(q[0]) << 8 | q[1];
    ++gTftpRequests;
    if (gTftpLogged++ < 16) {
        char text[160];
        unsigned at = 0;
        for (uint32_t i = 2; i < n && at + 1 < sizeof text; ++i)
            text[at++] = q[i] >= 0x20 && q[i] < 0x7f ? static_cast<char>(q[i]) : (q[i] ? '#' : '|');
        text[at] = 0;
        IOLog("THOR SERVE V273: tftp request %u opcode=%u from %u:%#x bytes=%u: %s\n", gTftpLogged, opcode, srcNode, srcPort, n, text);
    }
    if (opcode == 1 || opcode == 2) {
        static const uint8_t refused[] = {0, 5, 0, 1, 'n', 'o', 't', ' ', 's', 'e', 'r', 'v', 'e', 'd', 0};
        (void)send(1, srcNode, srcPort, kTftpPort, refused, sizeof refused);
    }
}

static void receive(void *, QcomGlinkChannel *, const uint8_t *d, uint32_t n)
{
    if (n < 32) { ++gDataLogged; return; }
    uint32_t h[8];
    memcpy(h, d, sizeof h);
    if (h[0] != 1) return;
    const uint32_t type = h[1];
    if (type == 1) {   // DATA (QMI)
        if (h[5] > n - 32) return;
        if (h[7] == kPdmPort) { pdmHandle(h[2], h[3], d + 32, h[5]); return; }
        if (h[7] == kRmtfsPort) { rfsHandle(h[2], h[3], d + 32, h[5]); return; }
        if (h[7] == kDmsPort) { qmiAnswer(kDmsService, h[2], h[3], d + 32, h[5]); return; }
        if (h[7] == kUimPort) { qmiAnswer(kUimService, h[2], h[3], d + 32, h[5]); return; }
        if (h[7] == kNasPort) { qmiAnswer(kNasService, h[2], h[3], d + 32, h[5]); return; }   // v264
        if (h[7] == kTftpPort) { tftpHandle(h[2], h[3], d + 32, h[5]); return; }            // v273
        if (gDataLogged++ < 12)
            IOLog("THOR SERVE V228: qrtr data to AP port %#x from %u:%#x size=%u\n", h[7], h[2], h[3], h[5]);
        return;
    }
    uint32_t c[5] = {};
    const uint32_t body = n - 32 < sizeof c ? n - 32 : sizeof c;
    memcpy(c, d + 32, body);
    if (type == 4 && body >= sizeof c) {   // NEW_SERVER from the modem
        ++gServers;
        const uint32_t service = c[1], port = c[4];
        const uint32_t bit = service < 32 ? 1u << service : 0;
        gServiceMask |= bit;
        if (service == kDmsService) gDmsPeer = port;
        if (service == kUimService) gUimPeer = port;
        if (service == kNasService) gNasPeer = port;   // v264
        IOLog("THOR SERVE V228: modem server service=%u instance=%#x node=%u port=%#x\n", service, c[2], c[3], port);
        return;
    }
    if (gCtlLogged++ < 40 || (gKeep && (type == 3 || type == 5)))
        IOLog("THOR SERVE V228: qrtr ctrl type=%u from %u:%#x cmd=%u a=%#x b=%#x c=%#x d=%#x\n",
              type, h[2], h[3], c[0], c[1], c[2], c[3], c[4]);
    if (gKeep && (type == 3 || type == 5)) {
        // v264: the modem's node says good-bye (BYE) or a service of it went (DEL_SERVER): a place learned from it is dropped
        if (type == 3) {
            ++gByes;
            // the modem's node went away: it is asked to go online again once its DMS service is advertised again
            gOnlineAsks = 0; gOnlineSeen = false; gNextOnline = 0;
        } else {
            ++gDelServers;
        }
        if (type == 5 && body >= 16) {
            if (c[1] == kDmsService && c[4] == gDmsPeer) gDmsPeer = 0;
            if (c[1] == kUimService && c[4] == gUimPeer) gUimPeer = 0;
            if (c[1] == kNasService && c[4] == gNasPeer) gNasPeer = 0;
        }
        IOLog("THOR SERVE V264: modem %s type=%u service=%u node=%u port=%u dms=%#x uim=%#x nas=%#x\n",
              type == 3 ? "bye" : "del-server", type, c[1], c[3], c[4], gDmsPeer, gUimPeer, gNasPeer);
    }
    // v264: while the modem is kept, a HELLO that comes again (the modem's node started again) is answered again,
    // at most four times: two nodes must never answer each other without end
    if (type == 2 && (!gHelloQueued || (gKeep && ++gHellos <= 4))) {
        sendHello();
    }
}
static int linkStart(IOMemoryMap *smemMap, IOMemoryMap *mutexMap, IOMemoryMap *ipccMap)
{
    gSmem = reinterpret_cast<volatile uint8_t *>(smemMap->getVirtualAddress());
    gDoorbell = reinterpret_cast<volatile uint32_t *>(ipccMap->getVirtualAddress() + QCOM_IPCC_SEND);
    const QcomSmem smem{gSmem, 0x200000};
    QcomSmemPartition part{};
    int rc = qcom_smem_partition(&smem, QCOM_SMEM_HOST_APPS, kSmemModemHost, &part);
    gSmemPart = rc;
    IOLog("THOR SERVE V237: partition lookup apps=%u modem-host=%u rc=%d\n",
          unsigned(QCOM_SMEM_HOST_APPS), kSmemModemHost, rc);
    if (rc) { IOLog("THOR SERVE V228: smem partition rc=%d\n", rc); return rc; }
    gPart = part;
    auto *mutex = reinterpret_cast<volatile uint32_t *>(mutexMap->getVirtualAddress());
    if (pong_smem_lock(mutex)) {
        rc = qcom_smem_alloc(&smem, &part, 478, 32);
        if (rc == QcomSmemOk || rc == QcomSmemExists) rc = qcom_smem_alloc(&smem, &part, 479, kFifoBytes);
        pong_smem_unlock(mutex);
    } else rc = QcomSmemUnstable;
    uint32_t descOffset = 0, descBytes = 0, txOffset = 0, txBytes = 0;
    int found = qcom_smem_find(&smem, &part, 478, &descOffset, &descBytes);
    const int tx = qcom_smem_find(&smem, &part, 479, &txOffset, &txBytes);
    if ((rc != QcomSmemOk && rc != QcomSmemExists) || found || tx || descBytes < 16 || !txBytes || (txBytes & 7)) {
        IOLog("THOR SERVE V228: glink smem alloc=%d desc=%d/%u tx=%d/%u\n", rc, found, descBytes, tx, txBytes);
        return rc ? rc : (found ? found : QcomSmemMissing);
    }
    volatile uint32_t *desc = reinterpret_cast<volatile uint32_t *>(gSmem + descOffset);
    const QcomGlinkFifo txFifo = {desc + 1, desc + 0, gSmem + txOffset, txBytes}, rxFifo = {desc + 3, desc + 2, nullptr, 0};
    qcom_glink_init(&gGlink, txFifo, rxFifo, kick, nullptr);
    static const QcomGlinkClient client = {state, receive};
    gIpcrtr = qcom_glink_channel(&gGlink, "IPCRTR", kIntentBytes, kIntents, gStore, &client, nullptr, 1);
    gOn = gIpcrtr != nullptr;
    IOLog("THOR SERVE V228: glink start desc=%#x/%u tx=%#x/%u channel=%u intents=%ux%#x\n",
          descOffset, descBytes, txOffset, txBytes, unsigned(gOn), kIntents, kIntentBytes);
    return gOn ? 0 : QcomSmemNoSignal;
}
static void logCrash(const QcomSmem &smem)
{
    QcomSmemPartition global{};
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_partition(&smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
        qcom_smem_find(&smem, &global, 421, &at, &bytes) || !bytes) {
        IOLog("THOR SERVE V228: crash-reason none\n");
        return;
    }
    char text[121];
    size_t n = 0;
    const uint32_t limit = bytes < sizeof text - 1 ? bytes : sizeof text - 1;
    for (; n < limit; ++n) {
        const char c = char(gSmem[at + n]);
        if (!c) break;
        text[n] = c >= 32 && c < 127 ? c : '.';
    }
    text[n] = 0;
    IOLog("THOR SERVE V228: crash-reason '%s'\n", text);
}

/* After every poll: send what the remote can take now, and announce our two services
   once our HELLO has actually left. */
static void pump()
{
    flush();
    if (gHello && !gAnnounced) { gAnnounced = true; announce(); flush(); }
}

/* v264 (thor-modem-keep): after the watch. The modem is asked to go online (v267: again and again until it is);
 * its mode, the SIM and the network are asked again at growing intervals. Every request goes from its own port
 * with a transaction of its own. */
static void keep(uint64_t ms)
{
    static const uint8_t mode[7] = {0, 0, 0, 0x2d, 0, 0, 0};                        // DMS Get Operating Mode
    // DMS Set Operating Mode (0x002E): the header's last two bytes are the length of what follows (4), then TLV 1
    // (operating mode), one byte long: 0 is online.  The seven-byte header is the one of every request here.
    static const uint8_t online[11] = {0, 0, 0, 0x2e, 0, 4, 0, 0x01, 0x01, 0x00, 0x00};
    static const uint8_t card[7] = {0, 2, 0, 0x2f, 0, 0, 0};                         // UIM Get Card Status
    static const uint8_t serving[7] = {0, 0, 0, 0x24, 0, 0, 0};                      // NAS Get Serving System
    // v267: asked to go online until it is online, as soon as its DMS service is there (again, after a BYE), then every ten
    // seconds for thirty asks and once a minute after that.  v264 asked once: the phone's modem refused that one request
    // with QMI error 52.  The mode is read three seconds after every ask.
    if (gDmsPeer && !gOnlineSeen && ms >= gNextOnline) {
        if (!gOnlineAsks) { gNextCard = ms + 15000; gNextNas = ms + 20000; }
        gNextOnline = ms + (gOnlineAsks >= 30 ? 60000 : 10000);
        gNextMode = ms + 3000;
        gOnlineAt = ms;
        uint8_t p[11];
        memcpy(p, online, sizeof p); put16(p + 1, ++gTxn);
        (void)send(1, kModem, gDmsPeer, kDmsPort, p, sizeof p);
        IOLog("THOR SERVE V267: dms set operating mode online sent txn=%u (ask %u)\n", unsigned(gTxn), gOnlineAsks + 1);
        ++gOnlineAsks;
    }
    if (gDmsPeer && ms >= gNextMode) {
        gNextMode = ms + (gOnlineSeen ? 60000 : 5000);
        ++gOnlineReads;
        uint8_t p[7];
        memcpy(p, mode, sizeof p); put16(p + 1, ++gTxn);
        (void)send(1, kModem, gDmsPeer, kDmsPort, p, sizeof p);
    }
    if (gUimPeer && ms >= gNextCard) {
        gNextCard = ms + (gCardReads++ < 3 ? 30000 : 300000);
        uint8_t p[7];
        memcpy(p, card, sizeof p); put16(p + 1, ++gTxn);
        (void)send(1, kModem, gUimPeer, kUimPort, p, sizeof p);
    }
    if (gNasPeer && ms >= gNextNas) {
        gNextNas = ms + (gNasAsks++ < 12 ? 10000 : 60000);
        uint8_t p[7];
        memcpy(p, serving, sizeof p); put16(p + 1, ++gTxn);
        (void)send(1, kModem, gNasPeer, kNasPort, p, sizeof p);
    }
}

/* Called by the PAS worker between READY and the stop path. Returns 0 when the
   transport ran; the caller continues to the unchanged stop path, unless /chosen
   thor-modem-keep is set: then the loop only ends when the modem goes (its stop bit
   changes, its entry disappears, it says FATAL, or the link is corrupt). */
static int run(IOMemoryMap *smemMap, IOMemoryMap *mutexMap, IOMemoryMap *ipccMap)
{
    int rc = linkStart(smemMap, mutexMap, ipccMap);
    if (rc) return rc;
    if (gKeep) IOLog("THOR SERVE V264: thor-modem-keep=1: the modem will not be stopped after the watch\n");
    (void)rfsSetup();
    const QcomSmem smem{gSmem, 0x200000};
    const uint64_t began = mach_absolute_time();
    uint64_t nextReport = began;
    uint32_t lastWord = 0xffffffffu;
    unsigned settleAt = 0;
    uint64_t liveFrom = kQueryMs + 6000;   // v264: when the kept modem is asked to go online
    uint32_t lastRx = 0;
    uint64_t lastRxMs = 0;
    const uint32_t wanted = (1u << kDmsService) | (1u << kNasService) | (1u << kWdsService) | (1u << kUimService);
    const char *reason = "watch-complete";
    for (;;) {
        if (!gGlink.rx.data) {
            uint32_t rx = 0, bytes = 0;
            if (!qcom_smem_find(&smem, &gPart, 480, &rx, &bytes) && bytes >= 8 && !(bytes & 7))
                qcom_glink_set_rx(&gGlink, gSmem + rx, bytes);
        }
        if (qcom_glink_poll(&gGlink) == QcomGlinkCorrupt) { ++gCorrupt; reason = "glink-corrupt"; break; }
        pump();
        uint32_t stop = 0, word = 0;
        const int host = qcom_smem_mss_host_stop(&smem, &stop);
        const int remote = qcom_smem_mss_inbound(&smem, &word);
        if (host || stop || remote == QcomSmemMissing) {
            reason = remote == QcomSmemMissing ? "modem-smp2p-gone" : "stop-bit-changed"; break;
        }
        // v237: a sample taken while the modem allocates shared memory comes back "unstable" and one
        // taken before the modem publishes its entry "unpublished"; neither means the modem is gone
        // (only a missing entry does), so such a pass is skipped instead of ending the trial.
        if (!remote) {
            ++gWordReads;
            if (word != lastWord) {
                IOLog("THOR SERVE V228: t=%llums slave-kernel=%#x ready=%u fatal=%u handover=%u stop_ack=%u\n",
                      (unsigned long long)elapsedMs(began), word, unsigned(!!(word & QcomMssReady)),
                      unsigned(!!(word & QcomMssFatal)), unsigned(!!(word & QcomMssHandover)), unsigned(!!(word & QcomMssStopAck)));
                lastWord = word;
            }
            if (word & QcomMssFatal) { logCrash(smem); reason = "modem-fatal"; break; }
        } else if (gWordSkipped++ < 8)
            IOLog("THOR SERVE V237: modem entry sample skipped rc=%d t=%llums\n", remote,
                  (unsigned long long)elapsedMs(began));
        const uint64_t ms = elapsedMs(began);
        if (!gDmsAsked && gHello && gIpcrtr && gIpcrtr->up && ms >= kQueryMs && (gDmsPeer || gUimPeer)) {
            gDmsAsked = 1;
            if (gDmsPeer) {
                static const uint8_t opmode[7] = {0, 1, 0, 0x2d, 0, 0, 0};
                (void)send(1, kModem, gDmsPeer, kDmsPort, opmode, sizeof opmode);
            }
            if (gUimPeer) {
                static const uint8_t card[7] = {0, 2, 0, 0x2f, 0, 0, 0};
                (void)send(1, kModem, gUimPeer, kUimPort, card, sizeof card);
            }
            IOLog("THOR SERVE V228: read-only queries sent dms=%u uim=%u\n", unsigned(!!gDmsPeer), unsigned(!!gUimPeer));
        }
        // Leave early once the four services that mark a finished init have been
        // advertised and both read-only queries are answered.
        if ((gServiceMask & wanted) == wanted && gDmsPeer && gUimPeer && gDmsAnswered && gUimAnswered) {
            if (!settleAt) { settleAt = unsigned(ms); liveFrom = ms + 3000; }
            else if (ms - settleAt >= 3000 && !gKeep) break;
        }
        if (!gKeep && ms >= kWatchMs) break;
        if (gKeep && ms >= liveFrom) {
            if (!gSettledCalled) {
                gSettledCalled = true;
                IOLog("THOR SERVE V264: the modem stays up (thor-modem-keep=1)\n");
                if (gSettled) gSettled();
            }
            keep(ms);
        }
        if (ms >= nextReport) {
            nextReport += gKeep && ms >= liveFrom + 60000 ? 60000 : 10000;   // v264: a report a minute once the modem is kept
            IOLog("THOR SERVE V228: t=%llums glink version=%u rx=%u tx=%u data=%u unknown_opens=%u '%s' ipcrtr_up=%u ctrl=%u servers=%#x "
                  "pdm=%u rmtfs req=%u rd=%u/%llu wr=%u/%llu refused=%u pending=%u\n",
                  (unsigned long long)ms, unsigned(gGlink.version_agreed), gGlink.rx_messages, gGlink.tx_messages,
                  gGlink.rx_data, gGlink.unknown_opens, gGlink.unknown_names, gIpcrtr && gIpcrtr->up ? 1u : 0u, gCtlLogged,
                  gServiceMask, gPdmRequests, gReqs, gReads, (unsigned long long)gReadBytes, gWrites,
                  (unsigned long long)gWriteBytes, gRefused, pending());
            if (gTftpRequests != gTftpReported) {   // v273: how many packets came to the file service
                gTftpReported = gTftpRequests;
                IOLog("THOR SERVE V273: t=%llums tftp requests=%u\n", (unsigned long long)ms, gTftpRequests);
            }
        }
        // v264: a kept modem is polled a hundred times a second for two minutes more, then twenty times a second
        // while no packet comes and a hundred while packets come: a poll costs little, but it goes on for hours
        unsigned pause = ms < kEarlyMs ? 2 : 10;
        if (gKeep && ms >= liveFrom + 120000 && gGlink.rx_messages == lastRx && ms - lastRxMs > 2000) pause = 50;
        if (gGlink.rx_messages != lastRx) { lastRx = gGlink.rx_messages; lastRxMs = ms; }
        IOSleep(pause);
    }
    IOLog("THOR SERVE V237: modem entry samples read=%u skipped=%u\n", gWordReads, gWordSkipped);
    IOLog("THOR SERVE V228: final=%s t=%llums hello=%u assigned=%u version=%u rx=%u tx=%u data=%u dropped=%u corrupt=%u unknown_opens=%u '%s' "
          "servers=%u mask=%#x pdm=%u rmtfs req=%u rd=%u/%llu wr=%u/%llu refused=%u max_io=%llu dms=%u uim=%u nas=%u byes=%u del_servers=%u\n",
          reason, (unsigned long long)elapsedMs(began), unsigned(gHello), unsigned(gAssigned), unsigned(gGlink.version_agreed),
          gGlink.rx_messages, gGlink.tx_messages, gGlink.rx_data, gGlink.dropped, gCorrupt, gGlink.unknown_opens, gGlink.unknown_names,
          gServers, gServiceMask, gPdmRequests, gReqs, gReads, (unsigned long long)gReadBytes, gWrites,
          (unsigned long long)gWriteBytes, gRefused, (unsigned long long)gMaxIoBytes, gDmsAnswered, gUimAnswered,
          gNasAnswered, gByes, gDelServers);
    IOLog("THOR SERVE V273: final tftp requests=%u\n", gTftpRequests);
    rfsTeardown();
    return 0;
}
}  // namespace ThorServe
