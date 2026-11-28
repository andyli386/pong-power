/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* THOR CAMERA V247: CCI (camera control interface) transactions, polled (adapted from the zizhan probe's
 * ZizhanCci.h, which read four chip ids on this SoC; host tested again in hosttest/). CCI is its own hardware
 * block, not a QUP/GENI serial engine. Register names follow Linux i2c-qcom-cci.c: CCI_HW_VERSION 0x0,
 * RESET_CMD 0x004, QUEUE_START 0x008, IRQ_MASK/CLEAR/STATUS_0 0xc04/c08/c0c, GLOBAL_CLEAR 0xc00.
 * Per master m and queue q: data 0x310 + 0x200*m + 0x100*q, EXEC_WORD_CNT 0x300 + 0x200*m + 0x100*q (current
 * count at +4), READ_DATA 0x118 + 0x100*m, READ_BUF_LEVEL 0x11c + 0x100*m; SCL_CTL 0x200 + 0x100*m.
 * A sensor register read is a write of the 16-bit register address (queue 0) then a read (queue 1): CCI has no
 * repeated start. Every wait is bounded by the poll count. */
#ifndef PONG_CAM_CCI_H
#define PONG_CAM_CCI_H
#include <string.h>
#include <stdint.h>
#include "PongCamBoard.h"
#include "PongCamCc.h"

enum { CamCciOk = 0, CamCciArgument, CamCciTimeout, CamCciNack, CamCciError, CamCciLength, CamCciClock };
#define CAM_CCI_IRQ_STATUS_0 0xc0cu
#define CAM_CCI_IRQ_CLEAR_0 0xc08u
#define CAM_CCI_IRQ_GLOBAL_CLEAR 0xc00u
#define CAM_CCI_RESET_CMD 0x004u
#define CAM_CCI_QUEUE_START 0x008u

typedef CamCcOps CamCciOps; /* same read/write/pause/poll shape, offsets relative to the CCI base */

static inline int cam_cci_usable(const CamCciOps *o, unsigned master) {
  return o && o->read && o->write && o->pause_us && o->polls && master <= 1;
}

/* Polls IRQ_STATUS_0 until done_mask, a NACK or another error shows; clears what it read. */
static inline int cam_cci_wait(const CamCciOps *o, uint32_t done_mask, uint32_t nack_mask, uint32_t err_mask) {
  for (unsigned i = 0; i < o->polls; ++i) {
    const uint32_t st = o->read(o->context, CAM_CCI_IRQ_STATUS_0);
    if (st) { o->write(o->context, CAM_CCI_IRQ_CLEAR_0, st); o->write(o->context, CAM_CCI_IRQ_GLOBAL_CLEAR, 1); }
    if (st & nack_mask) return CamCciNack;
    if (st & err_mask) return CamCciError;
    if (st & done_mask) return CamCciOk;
    o->pause_us(o->context, 10);
  }
  return CamCciTimeout;
}

/* Reset the controller, then standard mode (100 kHz) timings of the zizhan probe for a 19.2 MHz CCI clock. */
static inline int cam_cci_reset_init_m(const CamCciOps *o, unsigned m) {
  if (!cam_cci_usable(o, m)) return CamCciArgument;
  const uint32_t b = 0x100u * m;
  o->write(o->context, 0xc04u, 0x7fffffffu & (0x00111111u | 0x07000000u | 0x18000ee6u | 0x60ee6000u)); /* IRQ_MASK_0, both masters */
  o->write(o->context, CAM_CCI_RESET_CMD, 0x0f73f3f7u);
  const int rc = cam_cci_wait(o, 1u << 24, 0, 0); /* RST_DONE_ACK */
  if (rc) return rc;
  o->write(o->context, b + 0x200, 78u << 16 | 114u); /* SCL_CTL thigh/tlow */
  o->write(o->context, b + 0x204, 28u << 16 | 28u); /* SDA_CTL_0 tsu_sto/tsu_sta */
  o->write(o->context, b + 0x208, 10u << 16 | 77u); /* SDA_CTL_1 thd_dat/thd_sta */
  o->write(o->context, b + 0x20c, 118u); /* SDA_CTL_2 tbuf */
  o->write(o->context, b + 0x210, 1u << 8 | 6u << 4 | 1u); /* MISC_CTL stretch, trdhld, tsp */
  return CamCciOk;
}

/* Starts one queue. IRQ_STATUS_0 bits per master (i2c-qcom-cci.c): RD_DONE 0/12, Q0 report 4/16, Q1 report 8/20,
 * NACK Q0 27/29, Q1 28/30, other errors 0xee6 / 0xee6000. */
static inline int cam_cci_run_m(const CamCciOps *o, unsigned m, unsigned queue, uint32_t done_mask) {
  const uint32_t q = 0x200u * m + 0x100u * queue;
  const uint32_t cur = o->read(o->context, 0x304 + q);
  o->write(o->context, 0x300 + q, cur);
  o->write(o->context, CAM_CCI_QUEUE_START, 1u << (m * 2 + queue));
  const uint32_t nack = m ? (queue ? (1u << 30) : (1u << 29)) : (queue ? (1u << 28) : (1u << 27));
  return cam_cci_wait(o, done_mask, nack, m ? 0x00ee6000u : 0x00000ee6u);
}

/* Read len (1..11) bytes at a 16-bit register of a 7-bit slave on master m. */
static inline int cam_cci_read16_m(const CamCciOps *o, unsigned m, uint8_t addr7, uint16_t reg, uint8_t *buf, unsigned len) {
  if (!cam_cci_usable(o, m) || !buf || addr7 > 0x7f) return CamCciArgument;
  if (len < 1 || len > 11) return CamCciLength;
  const uint32_t q0 = 0x310u + 0x200u * m, q1 = q0 + 0x100u;
  o->write(o->context, q0, 1u | (uint32_t)addr7 << 4); /* write param: address */
  o->write(o->context, q0, 9u | 2u << 4 | (uint32_t)(reg >> 8) << 8 | (uint32_t)(reg & 0xff) << 16); /* 2 data bytes */
  o->write(o->context, q0, 8u | 1u << 8); /* report, stop */
  int rc = cam_cci_run_m(o, m, 0, m ? (1u << 16) : (1u << 4));
  if (rc) return rc;
  o->write(o->context, q1, 1u | (uint32_t)addr7 << 4);
  o->write(o->context, q1, 10u | (uint32_t)len << 4); /* read len */
  rc = cam_cci_run_m(o, m, 1, m ? (1u << 12) : (1u << 0));
  if (rc) return rc;
  const uint32_t words = o->read(o->context, 0x11c + 0x100u * m); /* READ_BUF_LEVEL */
  if (words != len / 4 + 1) return CamCciLength;
  unsigned index = 0;
  int first = 1;
  for (uint32_t w = 0; w < words; ++w) {
    const uint32_t v = o->read(o->context, 0x118 + 0x100u * m); /* READ_DATA: the first byte echoes the slave id */
    for (unsigned b = 0; b < 4 && index < len; ++b) {
      if (first) { first = 0; continue; }
      buf[index++] = (uint8_t)(v >> (8 * b));
    }
  }
  return CamCciOk;
}

/* One chip-id profile to try. The part number and slave address of thor's front camera are in no local source
 * (the DT node has no reg property, the vendor CamX module is not on this Mac, MiCode publishes no thor kernel),
 * so an ordered, bounded list is tried and the line says which one answered. */
typedef struct { uint8_t addr7; uint16_t reg; uint8_t len; const char *family; } CamIdAttempt;
enum { CamIdAttemptCount = 8 };
static const CamIdAttempt kCamIdAttempts[CamIdAttemptCount] = {
  {0x10, 0x0016, 2, "sony"},        /* IMX596-style write address 0x20: zizhan's front camera answered here */
  {0x1a, 0x0016, 2, "sony"},        /* IMX586/663/766/989-style write address 0x34 */
  {0x37, 0x0016, 2, "sony"},        /* third Sony address of the zizhan front list */
  {0x36, 0x300a, 3, "omnivision"},  /* OV13B10-style write address 0x6c: model id at 0x300a */
  {0x10, 0x300a, 3, "omnivision"},
  {0x20, 0x300a, 3, "omnivision"},
  {0x2a, 0x0000, 2, "samsung"},     /* S5K write address 0x54: chip id at 0x0000 */
  {0x5a, 0x0000, 2, "samsung"},
};

typedef struct { const CamIdAttempt *attempt; uint8_t id[3]; int rc; } CamIdResult;
typedef struct {
  void *context;
  /* Called once per attempt with its result (CamCciOk = the device answered). */
  void (*attempt)(void *context, unsigned index, const CamIdAttempt *a, int rc, const uint8_t *id);
} CamIdReport;

/* What counts as an answer: not all zeros or ones, and for a Sony model id the high byte below 0x10. */
static inline int cam_id_plausible(const CamIdAttempt *a, const uint8_t *id) {
  unsigned any = 0, ones = 0xff;
  for (unsigned i = 0; i < a->len; ++i) { any |= id[i]; ones &= id[i]; }
  if (!any || ones == 0xff) return 0;
  return a->reg != 0x0016 || (id[0] & 0xf0) == 0;
}

/* Resets master m, then tries each attempt once. A NACK leaves the queue halted, so the controller is reset
 * before the next address; a reset that is not acknowledged ends the search. Never loops: at most one read per
 * table entry, each bounded by the poll count. */
static inline int cam_cci_identify(const CamCciOps *o, unsigned master, const CamIdAttempt *attempts, unsigned count,
                                   const CamIdReport *report, CamIdResult *out) {
  memset(out, 0, sizeof *out);
  out->attempt = attempts && count ? attempts + count : 0;
  if (!cam_cci_usable(o, master) || !attempts || !count) return CamCciArgument;
  int init = cam_cci_reset_init_m(o, master);
  for (unsigned i = 0; i < count; ++i) {
    const CamIdAttempt *a = &attempts[i];
    uint8_t id[3] = {0, 0, 0};
    if (init) { /* the controller does not acknowledge its reset: stop here */
      if (report && report->attempt) report->attempt(report->context, i, a, init, id);
      out->rc = init;
      break;
    }
    const int rc = cam_cci_read16_m(o, master, a->addr7, a->reg, id, a->len);
    if (report && report->attempt) report->attempt(report->context, i, a, rc, id);
    if (!rc && cam_id_plausible(a, id)) {
      out->attempt = a;
      out->rc = CamCciOk;
      for (unsigned b = 0; b < 3; ++b) out->id[b] = b < a->len ? id[b] : 0;
      return CamCciOk;
    }
    out->rc = rc;
    init = cam_cci_reset_init_m(o, master); /* a NACK halts the queue: reset before the next address */
  }
  return out->rc;
}

#endif
