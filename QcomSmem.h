/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Qualcomm shared memory (SMEM): the partition table at the end of the region, the private partitions two processors share, and the
 * items in them (uncached ones growing up from the partition header, cached ones down from its end). Every access is an aligned 32-bit
 * one, so the code works on a device mapping. Allocation must run with the hardware mutex held (the caller takes it); nothing here
 * waits. */
#ifndef QCOM_SMEM_H
#define QCOM_SMEM_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define QCOM_SMEM_HOST_APPS 0u
#define QCOM_SMEM_HOST_GLOBAL 0xfffeu

typedef struct {
    volatile uint8_t *base;
    uint32_t size;
} QcomSmem;

typedef struct {
    uint32_t offset, size, cacheline;  /* offset of the partition header from the SMEM base */
    uint16_t host0, host1;
} QcomSmemPartition;

enum {
    QcomSmemOk = 0,
    QcomSmemNoTable = -1,
    QcomSmemNoPartition = -2,
    QcomSmemBadPartition = -3,
    QcomSmemCorrupt = -4,
    QcomSmemExists = -5,
    QcomSmemNoSpace = -6,
    QcomSmemMissing = -7,
    QcomSmemUnpublished = -8,
    QcomSmemNoSignal = -9,
    QcomSmemInvalidSignal = -10,
    QcomSmemUnstable = -11,
};

/* The partition shared by the two hosts (QCOM_SMEM_HOST_GLOBAL twice for the global one). */
int qcom_smem_partition(const QcomSmem *smem, uint16_t host, uint16_t remote, QcomSmemPartition *out);
/* Offset of the item's data from the SMEM base and its size; QcomSmemMissing when the item is not there. */
int qcom_smem_find(const QcomSmem *smem, const QcomSmemPartition *part, uint16_t item, uint32_t *offset, uint32_t *size);
int qcom_smem_find_stable(const QcomSmem *smem, const QcomSmemPartition *part, uint16_t id, uint32_t *offset, uint32_t *bytes);
typedef struct { uint32_t part, items[3], present, blocker, sizes[5]; } QcomAdspColdOwner;
/* Caller holds the hardware SMEM lock for prepare; edge_state only samples. */
int qcom_smem_adsp_prepare_cold(const QcomSmem *smem, QcomAdspColdOwner *owner);
int qcom_smem_adsp_edge_state(const QcomSmem *smem, const QcomAdspColdOwner *owner);
int qcom_smem_adsp_handover(const QcomSmem *smem, const QcomAdspColdOwner *owner);
/* Allocates an uncached item of size bytes (rounded up to 8). QcomSmemExists if it is there already (not an error for callers that
 * only need it to exist). Hardware mutex held by the caller. */
int qcom_smem_alloc(const QcomSmem *smem, const QcomSmemPartition *part, uint16_t item, uint32_t size);

/* AP/MSS private items 478, 479 and 480. A successful sample may have
 * no published items. Only a returned QcomSmemOk makes fields usable. */
typedef struct {
    uint32_t present, size[3], cursor[4];
    uint32_t part_offset, part_size, desc_offset, tx_offset, rx_offset;
    uint32_t version_seen, version, features, ipcrtr_open_request, remote_cid;
} QcomMssGlinkSample;
int qcom_smem_mss_glink_snapshot(const QcomSmem *smem, QcomMssGlinkSample *out);

/* Inbound item 435, slave-kernel. These bits share one aligned 32-bit load.
 * Thor FDT /soc/remoteproc-mss@04080000 supplies the signal assignments. */
enum {
    QcomMssFatal = 1u << 0,
    QcomMssReady = 1u << 1,
    QcomMssHandover = 1u << 2,
    QcomMssStopAck = 1u << 3,
    QcomMssShutdownAck = 1u << 7,
};
int qcom_smem_mss_inbound(const QcomSmem *smem, uint32_t *word);
/* Snapshot Thor's private APSS/MSS item 435 and decode slave-kernel bit 1. */
int qcom_smem_mss_ready(const QcomSmem *smem, uint32_t *ready);
/* Snapshot Thor's APSS-owned item 428 and decode master-kernel bit 0. */
int qcom_smem_mss_host_stop(const QcomSmem *smem, uint32_t *stop);

/* Called under the AP-local and TCSR SMEM locks. Publishes a new AP-owned
 * item only after the entire master-kernel entry is initialized. */
int qcom_smem_mss_publish_stop(const QcomSmem *smem);
/* Must hold SMEM mutex. requested=-1 captures this boot's newly published
 * AP entry; 1 and 0 assert/clear STOP only at the captured address. */
int qcom_smem_mss_owned_stop(const QcomSmem *smem, uint32_t *location, int requested);

uint32_t qcom_smem_read32(const QcomSmem *smem, uint32_t offset);
void qcom_smem_write32(const QcomSmem *smem, uint32_t offset, uint32_t value);

#ifdef __cplusplus
}
#endif
#endif
