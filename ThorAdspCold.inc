// SPDX-License-Identifier: BSD-2-Clause-Patent
// Called with Thor TCSR SMEM lock 3 held on cold preparation. A single
// free-mark store publishes missing AP items. An inherited AP item is reused
// only if uncached and byte-for-byte cold. Peer-owned items are never adopted.
static int adsp_partition(const QcomSmem *s, QcomSmemPartition *p)
{
    int rc = qcom_smem_partition(s,0,2,p);
    if (rc) return rc;
    const uint32_t toc = s->size-0x1000, count = rd(s,toc+8);
    if (count>(0x1000-TOC_HEADER)/TOC_ENTRY) return QcomSmemNoTable;
    unsigned matches = 0;
    for (unsigned i=0;i<count;++i) {
        uint32_t row=toc+TOC_HEADER+i*TOC_ENTRY;
        uint32_t at=rd(s,row), size=rd(s,row+4), pair=rd(s,row+12);
        if (!at || !size) continue;
        if (pair==2 || pair==(2u<<16)) {
            if (at!=p->offset || size!=p->size) return QcomSmemBadPartition;
            ++matches;
        } else if (at<(uint64_t)p->offset+p->size && p->offset<(uint64_t)at+size)
            return QcomSmemBadPartition;
    }
    return matches==1 ? 0 : QcomSmemBadPartition;
}

static const uint16_t adsp_ids[3]={429,478,479};
static const uint32_t adsp_sizes[3]={QCOM_SMP2P_ITEM_BYTES,32,0x4000};

/* A valid AP hand-off has exactly the same contents as a fresh publication.
 * No inherited byte is cleared or rewritten. In particular, refuse every
 * FIFO cursor, pending payload, restart flag, nonzero STOP or unused entry. */
static int adsp_idle_ap_item(const QcomSmem *s, unsigned slot, uint32_t at)
{
    uint32_t start=0;
    if (slot==0) {
        if (rd(s,at)!=QCOM_SMP2P_MAGIC || rd(s,at+4)!=QCOM_SMP2P_VERSION ||
            rd(s,at+8)!=(2u<<16) || rd(s,at+12)!=(1u<<16|QCOM_SMP2P_MAX_ENTRIES) ||
            rd(s,at+16) || !mss_signal_name(s,at+20,"master-kernel") ||
            rd(s,at+32)!=(uint32_t)'l') return 0;
        start=36;
    }
    for (uint32_t off=start;off<adsp_sizes[slot];off+=4)
        if (rd(s,at+off)) return 0;
    return 1;
}

int qcom_smem_adsp_prepare_cold(const QcomSmem *s,QcomAdspColdOwner *owner)
{
    if (!owner || owner->part) return QcomSmemInvalidSignal;
    QcomSmemPartition p;
    int rc=adsp_partition(s,&p);
    if (rc) return rc;
    const uint16_t ids[]={429,478,479,443,480};
    uint32_t free=rd(s,p.offset+12), cached=rd(s,p.offset+16), needed=0;
    uint32_t offsets[5]={0};
    owner->present=owner->blocker=0;
    for (unsigned i=0;i<5;++i) {
        uint32_t length=0;
        rc=qcom_smem_find_stable(s,&p,ids[i],&offsets[i],&length);
        if (rc!=0 && rc!=QcomSmemMissing) return rc;
        owner->sizes[i]=length;
        if (rc==0) owner->present|=1u<<i;
    }
    for (unsigned i=3;i<5;++i) {
        if (owner->present & (1u<<i)) { owner->blocker=ids[i]; return QcomSmemExists; }
    }
    for (unsigned i=0;i<3;++i) {
        if (!(owner->present & (1u<<i))) {
            needed+=ENTRY+align_up(adsp_sizes[i],8);
            continue;
        }
        uint32_t at=0,length=0;
        if (owner->sizes[i]!=adsp_sizes[i] ||
            find_mss_uncached(s,&p,free,ids[i],&at,&length) ||
            at!=offsets[i] || length!=adsp_sizes[i] || !adsp_idle_ap_item(s,i,at)) {
            owner->blocker=ids[i]; return QcomSmemExists;
        }
    }
    if ((free&7) || free<PART_HEADER || free>cached || cached>p.size)
        return QcomSmemCorrupt;
    if (needed>cached-free) return QcomSmemNoSpace;
    QcomAdspColdOwner fresh=*owner;
    fresh.part=p.offset;
    uint32_t next=free;
    for (unsigned i=0;i<3;++i) {
        if (fresh.present & (1u<<i)) { fresh.items[i]=offsets[i]; continue; }
        const uint32_t padded=align_up(adsp_sizes[i],8), entry=p.offset+next, data=entry+ENTRY;
        qcom_smem_write32(s,entry,CANARY|(uint32_t)adsp_ids[i]<<16);
        qcom_smem_write32(s,entry+4,padded);
        qcom_smem_write32(s,entry+8,padded-adsp_sizes[i]);
        qcom_smem_write32(s,entry+12,0);
        for (unsigned off=0;off<padded;off+=4) qcom_smem_write32(s,data+off,0);
        fresh.items[i]=data;
        next+=ENTRY+padded;
    }
    if (!(fresh.present & 1)) {
        const uint32_t out=fresh.items[0];
        qcom_smem_write32(s,out,QCOM_SMP2P_MAGIC);
        qcom_smem_write32(s,out+8,2u<<16);
        qcom_smem_write32(s,out+12,1u<<16|QCOM_SMP2P_MAX_ENTRIES);
        const char name[16]="master-kernel";
        for (unsigned i=0;i<16;i+=4) {
            uint32_t word=0;
            for (unsigned j=0;j<4;++j) word|=(uint32_t)(uint8_t)name[i+j]<<(8*j);
            qcom_smem_write32(s,out+20+i,word);
        }
        qcom_smem_write32(s,out+4,QCOM_SMP2P_VERSION);
    }
    if (next!=free) qcom_smem_write32(s,p.offset+12,next);
    *owner=fresh;
    return 0;
}

static int adsp_live_snapshot(const QcomSmem *s,const QcomAdspColdOwner *owner,uint32_t *signals)
{
    if (signals) *signals=0;
    if (!owner || !owner->part) return QcomSmemInvalidSignal;
    QcomSmemPartition p;
    int rc=adsp_partition(s,&p);
    if (rc) return rc;
    if (p.offset!=owner->part) return 2;
    uint32_t at=0,length=0;
    for (unsigned i=0;i<3;++i) {
        rc=qcom_smem_find_stable(s,&p,adsp_ids[i],&at,&length);
        if (rc) return rc==QcomSmemMissing ? 2 : rc;
        if (at!=owner->items[i] || length!=adsp_sizes[i]) return 2;
    }
    const uint32_t out=owner->items[0];
    if (rd(s,out)!=QCOM_SMP2P_MAGIC || rd(s,out+4)!=QCOM_SMP2P_VERSION ||
        rd(s,out+8)!=(2u<<16) || rd(s,out+12)!=(1u<<16|QCOM_SMP2P_MAX_ENTRIES) ||
        !mss_signal_name(s,out+20,"master-kernel") || (rd(s,out+36)&1)) return 2;

    rc=qcom_smem_find_stable(s,&p,443,&at,&length);
    if (rc==QcomSmemMissing) {
        rc=qcom_smem_find_stable(s,&p,480,&at,&length);
        if (rc!=QcomSmemMissing) return rc ? rc : QcomSmemUnpublished;
        for (unsigned i=0;i<4;++i) if (rd(s,owner->items[1]+4*i)) return 2;
        return 0;
    }
    if (rc) return rc;
    if (length<20) return QcomSmemInvalidSignal;
    const uint32_t version=rd(s,at+4),counts=rd(s,at+12);
    if (!version) return QcomSmemUnpublished;
    if (rd(s,at)!=QCOM_SMP2P_MAGIC || (version&255)!=1 || rd(s,at+8)!=2 ||
        (counts&65535)>QCOM_SMP2P_MAX_ENTRIES || (counts>>16)>(counts&65535) ||
        !fits(20,(counts>>16)*20,length)) return 2;
    uint32_t bits=0,matches=0;
    for (unsigned i=0;i<(counts>>16);++i) {
        const uint32_t name=at+20+i*20;
        if (mss_signal_name(s,name,"slave-kernel")) { bits=rd(s,name+16); ++matches; }
    }
    smem_snapshot_barrier();
    if (rd(s,at+4)!=version || rd(s,at+12)!=counts) return QcomSmemUnstable;
    if (!matches) return QcomSmemUnpublished;
    if (matches!=1 || (bits & ((1u<<0)|(1u<<3)|(1u<<7)))) return 2;
    if (signals) *signals=bits;
    return bits & (1u<<1) ? 1 : QcomSmemUnpublished;
}

int qcom_smem_adsp_edge_state(const QcomSmem *s,const QcomAdspColdOwner *owner)
{
    return adsp_live_snapshot(s,owner,0);
}

int qcom_smem_adsp_handover(const QcomSmem *s,const QcomAdspColdOwner *owner)
{
    uint32_t signals=0;
    adsp_live_snapshot(s,owner,&signals);
    return !!(signals & (1u<<2));
}
