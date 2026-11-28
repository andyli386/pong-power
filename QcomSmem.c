/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "QcomSmem.h"
#include "QcomSmp2p.h"

#define TOC_MAGIC 0x434f5424u   /* "$TOC" */
#define PART_MAGIC 0x54525024u  /* "$PRT" */
#define CANARY 0xa5a5u
#define TOC_HEADER 32u
#define TOC_ENTRY 48u
#define PART_HEADER 32u
#define ENTRY 16u

uint32_t qcom_smem_read32(const QcomSmem *smem, uint32_t offset) {return *(volatile uint32_t *)(smem->base + offset);}
void qcom_smem_write32(const QcomSmem *smem, uint32_t offset, uint32_t value)
{
    *(volatile uint32_t *)(smem->base + offset) = value;
#if defined(__aarch64__) && defined(KERNEL)
    __asm__ volatile("dmb oshst" ::: "memory");
#endif
}
static uint32_t rd(const QcomSmem *s, uint32_t at) {return qcom_smem_read32(s, at);}
static int fits(uint64_t at, uint64_t length, uint64_t size) {return at <= size && length <= size - at;}
static uint32_t align_up(uint32_t value, uint32_t to) {return (value + to - 1) & ~(to - 1);}

int qcom_smem_partition(const QcomSmem *smem, uint16_t host, uint16_t remote, QcomSmemPartition *out)
{
    if (!smem || !smem->base || smem->size < 0x2000 || (smem->size & 0xfff)) return QcomSmemNoTable;
    const uint32_t toc = smem->size - 0x1000;
    if (rd(smem, toc) != TOC_MAGIC || rd(smem, toc + 4) != 1) return QcomSmemNoTable;
    const uint32_t count = rd(smem, toc + 8);
    if (count > (0x1000 - TOC_HEADER) / TOC_ENTRY) return QcomSmemNoTable;
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t e = toc + TOC_HEADER + i * TOC_ENTRY;
        const uint32_t offset = rd(smem, e), size = rd(smem, e + 4), hosts = rd(smem, e + 12), cacheline = rd(smem, e + 16);
        const uint16_t h0 = (uint16_t)hosts, h1 = (uint16_t)(hosts >> 16);
        if (!offset || !size) continue;
        if (!((h0 == host && h1 == remote) || (h0 == remote && h1 == host))) continue;
        if (!fits(offset, size, toc) || size < PART_HEADER + 2 * ENTRY || (offset & 7)) return QcomSmemBadPartition;
        if (cacheline & (cacheline - 1)) return QcomSmemBadPartition;
        if (rd(smem, offset) != PART_MAGIC || rd(smem, offset + 4) != hosts || rd(smem, offset + 8) != size) return QcomSmemBadPartition;
        const uint32_t free_uncached = rd(smem, offset + 12), free_cached = rd(smem, offset + 16);
        if (free_uncached < PART_HEADER || free_uncached > free_cached || free_cached > size) return QcomSmemBadPartition;
        *out = (QcomSmemPartition){offset, size, cacheline ? cacheline : 8u, h0, h1};
        return QcomSmemOk;
    }
    return QcomSmemNoPartition;
}

/* Walks the uncached list; returns the offset (relative to the partition) where it ends, or the item's entry when found. */
static int walk_uncached(const QcomSmem *smem, const QcomSmemPartition *p, uint16_t item, uint32_t *at_out, int *found)
{
    // v237: the free mark is live.  A value outside the partition would send the walk past the
    // mapping, so it is refused like a bad entry instead of being trusted.
    const uint32_t end = rd(smem, p->offset + 12);
    uint32_t at = PART_HEADER;
    *found = 0;
    if (end > p->size || end < PART_HEADER) return QcomSmemCorrupt;
    while (at < end) {
        if (!fits(at, ENTRY, end)) return QcomSmemCorrupt;
        const uint32_t w0 = rd(smem, p->offset + at), size = rd(smem, p->offset + at + 4), pads = rd(smem, p->offset + at + 8);
        if ((w0 & 0xffff) != CANARY) return QcomSmemCorrupt;
        const uint32_t padding_header = pads >> 16;
        if ((uint64_t)at + ENTRY + padding_header + size > end) return QcomSmemCorrupt;
        if ((w0 >> 16) == item) {*found = 1; *at_out = at; return QcomSmemOk;}
        at += ENTRY + padding_header + size;
    }
    if (at != end) return QcomSmemCorrupt;
    *at_out = at;
    return QcomSmemOk;
}

int qcom_smem_find(const QcomSmem *smem, const QcomSmemPartition *p, uint16_t item, uint32_t *offset, uint32_t *size)
{
    uint32_t at;
    int found, rc = walk_uncached(smem, p, item, &at, &found);
    if (rc) return rc;
    if (found) {
        const uint32_t bytes = rd(smem, p->offset + at + 4), pads = rd(smem, p->offset + at + 8);
        if ((pads & 0xffff) > bytes) return QcomSmemCorrupt;
        *offset = p->offset + at + ENTRY + (pads >> 16);
        *size = bytes - (pads & 0xffff);
        return QcomSmemOk;
    }
    /* Cached items: each entry sits at the end of its cache line slot, its data right below it. */
    const uint32_t header = align_up(ENTRY, p->cacheline), last = rd(smem, p->offset + 16);
    if (p->size < header) return QcomSmemCorrupt;
    uint32_t e = p->size - header;
    while (e > last) {
        const uint32_t w0 = rd(smem, p->offset + e), bytes = rd(smem, p->offset + e + 4), pads = rd(smem, p->offset + e + 8);
        if ((w0 & 0xffff) != CANARY || bytes > e || (pads & 0xffff) > bytes) return QcomSmemCorrupt;
        if ((w0 >> 16) == item) {*offset = p->offset + e - bytes; *size = bytes - (pads & 0xffff); return QcomSmemOk;}
        if (e < bytes + header) return QcomSmemCorrupt;
        e -= bytes + header;
    }
    return QcomSmemMissing;
}

/* Walk only the snapshotted bounds, never a live free mark. */
static int find_mss_uncached(const QcomSmem *smem, const QcomSmemPartition *part,
    uint32_t end, uint16_t item, uint32_t *offset, uint32_t *length)
{
    uint32_t at = PART_HEADER;
    for (unsigned count = 0; at < end; ++count) {
        if (count >= 4096 || (at & 3) || !fits(at, ENTRY, end)) {
            return QcomSmemCorrupt;
        }
        const uint32_t address = part->offset + at;
        const uint32_t id = rd(smem, address);
        const uint32_t bytes = rd(smem, address + 4);
        const uint32_t pads = rd(smem, address + 8);
        const uint64_t data = (uint64_t)at + ENTRY + (pads >> 16);
        const uint32_t padding_data = pads & 0xffff;
        if ((id & 0xffff) != CANARY || padding_data > bytes ||
            (data & 3) || !fits(data, bytes, end)) {
            return QcomSmemCorrupt;
        }
        if ((id >> 16) == item) {
            *offset = part->offset + (uint32_t)data;
            *length = bytes - padding_data;
            return QcomSmemOk;
        }
        at = (uint32_t)data + bytes;
    }
    return QcomSmemMissing;
}

/* Cached SMEM entries grow downwards. The header slot immediately follows
 * the payload and rounds up to the partition cacheline size. */
static int find_mss_cached(const QcomSmem *smem, const QcomSmemPartition *part,
    uint32_t cached, uint16_t item, uint32_t *offset, uint32_t *length)
{
    const uint32_t header = align_up(ENTRY, part->cacheline);
    uint32_t high = part->size;
    for (unsigned count = 0; high > cached; ++count) {
        if (count >= 4096 || header > high - cached) {
            return QcomSmemCorrupt;
        }
        const uint32_t at = high - header;
        if (at & 3) {
            return QcomSmemCorrupt;
        }
        const uint32_t address = part->offset + at;
        const uint32_t id = rd(smem, address);
        const uint32_t bytes = rd(smem, address + 4);
        const uint32_t padding = rd(smem, address + 8) & 0xffff;
        if ((id & 0xffff) != CANARY || padding > bytes ||
            bytes > at - cached || (bytes & 3)) {
            return QcomSmemCorrupt;
        }
        high = at - bytes;
        if ((id >> 16) == item) {
            *offset = part->offset + high;
            *length = bytes - padding;
            return QcomSmemOk;
        }
    }
    return QcomSmemMissing;
}

static void smem_snapshot_barrier(void)
{
#if defined(__aarch64__) && defined(KERNEL)
    __asm__ volatile("dmb oshld" ::: "memory");
#endif
}

/* Read only a single consistent, bounded allocation-directory epoch. */
int qcom_smem_find_stable(const QcomSmem *s, const QcomSmemPartition *p, uint16_t id,
                         uint32_t *offset, uint32_t *bytes)
{
    if (!s || !s->base || !p || !offset || !bytes || (p->offset & 3) ||
        !fits(p->offset, p->size, s->size) || p->size < PART_HEADER ||
        !p->cacheline || (p->cacheline & (p->cacheline-1)) || p->cacheline > p->size)
        return QcomSmemBadPartition;
    const uint32_t uncached = rd(s,p->offset+12), cached = rd(s,p->offset+16);
    if (uncached < PART_HEADER || uncached > cached || cached > p->size) return QcomSmemCorrupt;
    smem_snapshot_barrier();
    uint32_t at = 0, length = 0;
    int rc = find_mss_uncached(s,p,uncached,id,&at,&length);
    if (rc == QcomSmemMissing) rc = find_mss_cached(s,p,cached,id,&at,&length);
    smem_snapshot_barrier();
    if (rd(s,p->offset+12) != uncached || rd(s,p->offset+16) != cached) return QcomSmemUnstable;
    if (rc) return rc;
    *offset = at;
    *bytes = length;
    return QcomSmemOk;
}

/* Read the 16-byte name with aligned MMIO accesses. Bytes after the NUL
 * delimiter are padding and do not belong to the entry name. */
static int mss_signal_name(const QcomSmem *smem, uint32_t at, const char *expected)
{
    for (unsigned word = 0; word < 4; ++word) {
        uint32_t bytes = rd(smem, at + 4 * word);
        for (unsigned byte = 0; byte < 4; ++byte, bytes >>= 8, ++expected) {
            if ((uint8_t)bytes != (uint8_t)*expected) {
                return 0;
            }
            if (!*expected) {
                return 1;
            }
        }
    }
    return 0;
}

static int snapshot_mss_signal(const QcomSmem *smem, uint16_t item,
    uint32_t expected_pids, const char *name, uint32_t *signal, uint32_t *location)
{
    if (!signal) {
        return QcomSmemInvalidSignal;
    }
    *signal = 0;
    QcomSmemPartition part;
    int status = qcom_smem_partition(smem, QCOM_SMEM_HOST_APPS, 1, &part);
    if (status) {
        return status;
    }
    const uint32_t uncached = rd(smem, part.offset + 12);
    const uint32_t cached = rd(smem, part.offset + 16);
    if (uncached < PART_HEADER || uncached > cached || cached > part.size) {
        return QcomSmemCorrupt;
    }
    smem_snapshot_barrier();
    uint32_t data, bytes;
    status = find_mss_uncached(smem, &part, uncached, item, &data, &bytes);
    if (status == QcomSmemMissing) {
        status = find_mss_cached(smem, &part, cached, item, &data, &bytes);
    }
    smem_snapshot_barrier();
    if (rd(smem, part.offset + 12) != uncached || rd(smem, part.offset + 16) != cached) {
        return QcomSmemUnstable;
    }
    if (status) {
        return status;
    }

    const uint32_t header_bytes = 20, entry_bytes = 20;
    if (bytes < header_bytes) {
        return QcomSmemInvalidSignal;
    }
    const uint32_t magic = rd(smem, data);
    const uint32_t version = rd(smem, data + 4);
    if ((!magic && !version) || (magic == QCOM_SMP2P_MAGIC && !(version & 0xff))) {
        return QcomSmemUnpublished;
    }
    smem_snapshot_barrier();
    const uint32_t pids = rd(smem, data + 8);
    const uint32_t counts = rd(smem, data + 12);
    const uint32_t capacity = counts & 0xffff;
    const uint32_t valid = counts >> 16;
    if (magic != QCOM_SMP2P_MAGIC || (version & 0xff) != QCOM_SMP2P_VERSION ||
        pids != expected_pids || !capacity || capacity > QCOM_SMP2P_MAX_ENTRIES ||
        valid > capacity || !fits(header_bytes, valid * entry_bytes, bytes)) {
        return QcomSmemInvalidSignal;
    }

    uint32_t matches = 0, value = 0, word_offset = 0;
    for (uint32_t i = 0; i < valid; ++i) {
        const uint32_t at = data + header_bytes + i * entry_bytes;
        if (mss_signal_name(smem, at, name)) {
            word_offset = at + 16;
            value = rd(smem, word_offset);
            ++matches;
        }
    }
    smem_snapshot_barrier();
    if (rd(smem, data) != magic || rd(smem, data + 4) != version ||
        rd(smem, data + 8) != pids || rd(smem, data + 12) != counts) {
        return QcomSmemUnstable;
    }
    if (matches != 1) {
        return matches ? QcomSmemInvalidSignal : QcomSmemNoSignal;
    }
    if (location) *location = word_offset;
    *signal = value;
    return QcomSmemOk;
}

int qcom_smem_mss_inbound(const QcomSmem *smem, uint32_t *word)
{
    return snapshot_mss_signal(smem, 435, 1, "slave-kernel", word, 0);
}

int qcom_smem_mss_ready(const QcomSmem *smem, uint32_t *ready)
{
    int rc = qcom_smem_mss_inbound(smem, ready);
    if (rc == QcomSmemOk) *ready = !!(*ready & QcomMssReady);
    return rc;
}

int qcom_smem_mss_host_stop(const QcomSmem *smem, uint32_t *stop)
{
    int rc = snapshot_mss_signal(smem, 428, 1u << 16, "master-kernel", stop, 0);
    if (rc == QcomSmemOk) *stop &= 1u;
    return rc;
}

/* Caller owns the AP entry it published this boot and holds the SMEM mutex.
 * Bind mutations to the same checked entry address and preserve other signals. */
int qcom_smem_mss_owned_stop(const QcomSmem *smem, uint32_t *location, int requested)
{
    if (!location || requested < -1 || requested > 1) return QcomSmemInvalidSignal;
    uint32_t at = 0, word = 0;
    int rc = snapshot_mss_signal(smem, 428, 1u << 16, "master-kernel", &word, &at);
    if (rc) return rc;
    if (requested == -1) {
        if (*location || (word & 1u)) return QcomSmemInvalidSignal;
        *location = at;
        return QcomSmemOk;
    }
    if (!*location || *location != at || (word & 1u) == (unsigned)requested)
        return QcomSmemInvalidSignal;
    const uint32_t updated = (word & ~1u) | (unsigned)requested;
    qcom_smem_write32(smem, at, updated);
    return rd(smem, at) == updated ? QcomSmemOk : QcomSmemUnstable;
}

/* The remote discovers uncached entries through the free mark. Build the
 * fixed v1 item in unused space, then publish the free mark exactly once.
 * Feature bits remain zero until the modem SSR protocol has a consumer. */
int qcom_smem_mss_publish_stop(const QcomSmem *smem)
{
    QcomSmemPartition part;
    int rc = qcom_smem_partition(smem, QCOM_SMEM_HOST_APPS, 1, &part);
    if (rc) return rc;
    const uint32_t toc = smem->size - 0x1000;
    const uint32_t count = rd(smem, toc + 8);
    if (count > (0x1000 - TOC_HEADER) / TOC_ENTRY) return QcomSmemNoTable;
    unsigned target_rows = 0;
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t row = toc + TOC_HEADER + i * TOC_ENTRY;
        const uint32_t start = rd(smem, row), size = rd(smem, row + 4);
        if (!size || !start) continue;
        const uint32_t hosts = rd(smem, row + 12);
        if ((hosts == 1 || hosts == (1u << 16)) && start != part.offset)
            return QcomSmemBadPartition;
        if (start == part.offset && size == part.size) {
            ++target_rows;
        } else if (start < (uint64_t)part.offset + part.size &&
                   part.offset < (uint64_t)start + size) {
            return QcomSmemBadPartition;
        }
    }
    if (target_rows != 1) return QcomSmemBadPartition;

    const uint32_t free = rd(smem, part.offset + 12), cached = rd(smem, part.offset + 16);
    if ((free & 7) || free < PART_HEADER || free > cached || cached > part.size)
        return QcomSmemCorrupt;
    uint32_t offset, length;
    rc = find_mss_uncached(smem, &part, free, 428, &offset, &length);
    if (rc == QcomSmemMissing)
        rc = find_mss_cached(smem, &part, cached, 428, &offset, &length);
    if (rc != QcomSmemMissing) return rc == QcomSmemOk ? QcomSmemExists : rc;

    // A remote endpoint appearing since preflight indicates a different link
    // lifecycle. Preserve inherited state and leave its negotiation to the owner.
    uint32_t ready;
    rc = qcom_smem_mss_ready(smem, &ready);
    if (rc != QcomSmemMissing) return rc == QcomSmemOk ? QcomSmemUnstable : rc;

    const uint32_t padded = align_up(QCOM_SMP2P_ITEM_BYTES, 8);
    if (ENTRY + padded > cached - free) return QcomSmemNoSpace;
    const uint32_t entry = part.offset + free;
    const uint32_t data = entry + ENTRY;
    qcom_smem_write32(smem, entry, CANARY | (428u << 16));
    qcom_smem_write32(smem, entry + 4, padded);
    qcom_smem_write32(smem, entry + 8, padded - QCOM_SMP2P_ITEM_BYTES);
    qcom_smem_write32(smem, entry + 12, 0);
    for (uint32_t i = 0; i < padded; i += 4) qcom_smem_write32(smem, data + i, 0);
    qcom_smem_write32(smem, data, QCOM_SMP2P_MAGIC);
    qcom_smem_write32(smem, data + 8, 1u << 16);
    qcom_smem_write32(smem, data + 12, (1u << 16) | QCOM_SMP2P_MAX_ENTRIES);
    const char name[16] = "master-kernel";
    for (unsigned i = 0; i < sizeof(name); i += 4) {
        uint32_t word = 0;
        for (unsigned j = 0; j < 4; ++j)
            word |= (uint32_t)(uint8_t)name[i + j] << (8 * j);
        qcom_smem_write32(smem, data + 20 + i, word);
    }
    qcom_smem_write32(smem, data + 4, QCOM_SMP2P_VERSION);
    qcom_smem_write32(smem, part.offset + 12, free + ENTRY + padded);
    return QcomSmemOk;
}

int qcom_smem_alloc(const QcomSmem *smem, const QcomSmemPartition *p, uint16_t item, uint32_t size)
{
    uint32_t at;
    int found, rc = walk_uncached(smem, p, item, &at, &found);
    if (rc) return rc;
    if (found) return QcomSmemExists;
    uint32_t offset, bytes;
    if (qcom_smem_find(smem, p, item, &offset, &bytes) == QcomSmemOk) return QcomSmemExists;
    const uint32_t aligned = align_up(size, 8), need = ENTRY + aligned;
    if (!size || aligned < size || (uint64_t)at + need > rd(smem, p->offset + 16)) return QcomSmemNoSpace;
    qcom_smem_write32(smem, p->offset + at, CANARY | (uint32_t)item << 16);
    qcom_smem_write32(smem, p->offset + at + 4, aligned);
    qcom_smem_write32(smem, p->offset + at + 8, aligned - size);  /* padding_data, padding_header 0 */
    qcom_smem_write32(smem, p->offset + at + 12, 0);
    for (uint32_t i = 0; i < aligned; i += 4) qcom_smem_write32(smem, p->offset + at + ENTRY + i, 0);
    /* The entry is complete before the free mark moves over it. */
    qcom_smem_write32(smem, p->offset + 12, at + need);
    return QcomSmemOk;
}

/* One read-only AP/MSS sample. Keep a directory epoch for all three items.
 * Preserve missing items independently. Never touch a FIFO cursor. */
int qcom_smem_mss_glink_snapshot(const QcomSmem *s, QcomMssGlinkSample *out)
{
    if (!out) return QcomSmemInvalidSignal;
    *out = (QcomMssGlinkSample){0};
    QcomSmemPartition p;
    int rc = qcom_smem_partition(s, QCOM_SMEM_HOST_APPS, 1, &p);
    if (rc) return rc;
    const uint32_t uncached = rd(s, p.offset + 12), cached = rd(s, p.offset + 16);
    if (uncached < PART_HEADER || uncached > cached || cached > p.size) return QcomSmemCorrupt;
    smem_snapshot_barrier();
    uint32_t offset[3] = {0};
    for (unsigned n = 0; n < 3; ++n) {
        const uint16_t id = (uint16_t)(478 + n);
        rc = find_mss_uncached(s, &p, uncached, id, &offset[n], &out->size[n]);
        if (rc == QcomSmemMissing) rc = find_mss_cached(s, &p, cached, id, &offset[n], &out->size[n]);
        if (rc == QcomSmemMissing) continue;
        if (rc) return rc;
        out->present |= 1u << n;
    }
    out->part_offset = p.offset; out->part_size = p.size;
    out->desc_offset = offset[0]; out->tx_offset = offset[1]; out->rx_offset = offset[2];
    if (out->present & 1u) {
        if (out->size[0] != 32 || (offset[0] & 3)) return QcomSmemCorrupt;
        for (unsigned i = 0; i < 4; ++i) out->cursor[i] = rd(s, offset[0] + 4*i);
        smem_snapshot_barrier();
        if (out->present & 4u) {
            const uint32_t len = out->size[2], tail = out->cursor[2], head = out->cursor[3];
            if ((len | tail | head | offset[2]) & 7u || len < 16 || head >= len || tail >= len)
                return QcomSmemCorrupt;
            uint32_t position = tail, avail = head >= tail ? head - tail : len - tail + head;
            /* Inspect only complete control records from the first unread byte.
             * Stop at any other command; never search through a data payload. */
            for (unsigned i = 0; i < 4 && avail >= 8; ++i) {
                const uint32_t cmd = rd(s, offset[2] + position);
                const uint32_t param = rd(s, offset[2] + position + 4);
                position = (position + 8) % len;
                avail -= 8;
                if ((cmd & 0xffffu) <= 1 && (cmd >> 16)) {
                    if ((cmd & 0xffffu) == 0) {
                        out->version_seen = 1; out->version = cmd >> 16; out->features = param;
                    }
                    continue;
                }
                /* OPEN param2 packs priority in bits [31:16], length in [15:0]. */
                if ((cmd & 0xffffu) == 2 && (param & 0xffffu) == 7 && avail >= 8) {
                    uint32_t lo = rd(s, offset[2] + position), hi = rd(s, offset[2] + position + 4);
                    /* "IPCRTR\0" little endian; the final alignment byte is unspecified. */
                    if (lo == 0x52435049 && (hi & 0xffffffu) == 0x5254) {
                        out->ipcrtr_open_request = 1;
                        out->remote_cid = cmd >> 16;
                    }
                }
                break;
            }
        }
        smem_snapshot_barrier();
        for (unsigned i = 0; i < 4; ++i)
            if (rd(s, offset[0] + 4*i) != out->cursor[i]) return QcomSmemUnstable;
    }
    smem_snapshot_barrier();
    return rd(s, p.offset + 12) == uncached && rd(s, p.offset + 16) == cached ?
           QcomSmemOk : QcomSmemUnstable;
}

#include "ThorAdspCold.inc"
