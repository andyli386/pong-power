/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* THOR CAMERA V247: CAM_CC steps for one sensor MCLK and for the CCI buses (adapted from the zizhan probe's
 * ZizhanCamCc.h / ZizhanCci.h, which read chip ids on this SoC; host tested again in hosttest/).
 * CAM_CC at 0xade0000 (Linux camcc-sm8450.c; it sits in MMCX, the domain the running display keeps up):
 *   titan_top GDSCR 0x131dc (bit 0 SW_COLLAPSE, bit 31 PWR_ON),
 *   RCG = CMD +0, CFG +4, M +8, N +0xc, D +0x10; 19.2 MHz = BI_TCXO (source 0), pre-div 1, M/N unused,
 *   branch CBCR (bit 0 CLK_ENABLE, bit 31 CLK_OFF).
 * Order on: GDSC, RCG, branch. Every wait is bounded by the caller's poll count; a step that fails undoes
 * what it did. Off restores the saved RCG words so no rate change is left behind. */
#ifndef PONG_CAM_CC_H
#define PONG_CAM_CC_H
#include <stdint.h>
#include "PongCamBoard.h"

enum { CamCcOk = 0, CamCcArgument, CamCcTimeout };

typedef struct {
  void *context;
  uint32_t (*read)(void *context, uint32_t offset);
  void (*write)(void *context, uint32_t offset, uint32_t value);
  void (*pause_us)(void *context, unsigned us);
  unsigned polls; /* bound of every wait, e.g. 1000 x 10 us */
} CamCcOps;

typedef struct { uint32_t cmd, cfg, m, n, d; } CamCcRcg;

static inline int cam_cc_usable(const CamCcOps *o) {
  return o && o->read && o->write && o->pause_us && o->polls;
}

static inline int cam_cc_gdsc(const CamCcOps *o, uint32_t gdscr, int on) {
  if (!cam_cc_usable(o)) return CamCcArgument;
  const uint32_t v = o->read(o->context, gdscr);
  o->write(o->context, gdscr, on ? (v & ~CAM_GDSC_SW_COLLAPSE) : (v | CAM_GDSC_SW_COLLAPSE));
  for (unsigned i = 0; i < o->polls; ++i) {
    const int powered = (o->read(o->context, gdscr) & CAM_GDSC_PWR_ON) != 0;
    if (powered == !!on) return CamCcOk;
    o->pause_us(o->context, 10);
  }
  return CamCcTimeout;
}

/* 19.2 MHz from the XO: CFG source 0, pre-div field 1, mode 0; M/N untouched. UPDATE (CMD bit 0) latches it. */
static inline int cam_cc_rcg_xo(const CamCcOps *o, uint32_t rcg) {
  if (!cam_cc_usable(o)) return CamCcArgument;
  const uint32_t cfg = o->read(o->context, rcg + 4);
  o->write(o->context, rcg + 4, (cfg & ~0x1037ffu) | 1u);
  o->write(o->context, rcg, o->read(o->context, rcg) | 1u);
  for (unsigned i = 0; i < o->polls; ++i) {
    if (!(o->read(o->context, rcg) & 1u)) return CamCcOk;
    o->pause_us(o->context, 10);
  }
  return CamCcTimeout;
}

static inline int cam_cc_branch(const CamCcOps *o, uint32_t cbcr, int on) {
  if (!cam_cc_usable(o)) return CamCcArgument;
  const uint32_t v = o->read(o->context, cbcr);
  o->write(o->context, cbcr, on ? (v | 1u) : (v & ~1u));
  for (unsigned i = 0; i < o->polls; ++i) {
    const int off = (o->read(o->context, cbcr) & CAM_CLK_OFF) != 0;
    if (off == !on) return CamCcOk;
    o->pause_us(o->context, 10);
  }
  return CamCcTimeout;
}

static inline void cam_cc_rcg_save(const CamCcOps *o, uint32_t rcg, CamCcRcg *s) {
  s->cmd = o->read(o->context, rcg);
  s->cfg = o->read(o->context, rcg + 4);
  s->m = o->read(o->context, rcg + 8);
  s->n = o->read(o->context, rcg + 12);
  s->d = o->read(o->context, rcg + 16);
}

/* Puts the saved words back and latches them with an UPDATE, so the running divider is the boot one again. */
static inline int cam_cc_rcg_restore(const CamCcOps *o, uint32_t rcg, const CamCcRcg *s) {
  if (!cam_cc_usable(o)) return CamCcArgument;
  o->write(o->context, rcg + 4, s->cfg);
  o->write(o->context, rcg + 8, s->m);
  o->write(o->context, rcg + 12, s->n);
  o->write(o->context, rcg + 16, s->d);
  o->write(o->context, rcg, s->cmd | 1u);
  for (unsigned i = 0; i < o->polls; ++i) {
    if (!(o->read(o->context, rcg) & 1u)) return CamCcOk;
    o->pause_us(o->context, 10);
  }
  return CamCcTimeout;
}

/* Any sensor MCLK at 19.2 MHz. *stage (1 GDSC, 2 RCG, 3 branch) says where it stopped; on any failure the
 * steps already taken are undone in reverse. */
static inline int cam_cc_mclk_on(const CamCcOps *o, uint32_t rcg, uint32_t cbcr, unsigned *stage) {
  if (stage) *stage = 0;
  int rc = cam_cc_gdsc(o, CamCcTitanGdsc, 1);
  if (stage) *stage = 1;
  if (rc) { (void)cam_cc_gdsc(o, CamCcTitanGdsc, 0); return rc; }
  rc = cam_cc_rcg_xo(o, rcg);
  if (stage) *stage = 2;
  if (rc) { (void)cam_cc_gdsc(o, CamCcTitanGdsc, 0); return rc; }
  rc = cam_cc_branch(o, cbcr, 1);
  if (stage) *stage = 3;
  if (rc) { (void)cam_cc_branch(o, cbcr, 0); (void)cam_cc_gdsc(o, CamCcTitanGdsc, 0); return rc; }
  return CamCcOk;
}

/* Branch, then RCG words, then the GDSC. */
static inline int cam_cc_mclk_off(const CamCcOps *o, uint32_t rcg, uint32_t cbcr, const CamCcRcg *saved) {
  const int a = cam_cc_branch(o, cbcr, 0);
  const int b = saved ? cam_cc_rcg_restore(o, rcg, saved) : CamCcOk;
  const int c = cam_cc_gdsc(o, CamCcTitanGdsc, 0);
  return a ? a : b ? b : c;
}

/* Clocks the CCI needs, all from the 19.2 MHz XO (no camera PLL): GDSC (already on from MCLK, harmless again),
 * slow AHB, CAMNOC AXI and the CCI root generators, then core AHB (halt-delay branch: enable only, no poll),
 * then CPAS AHB, CAMNOC AXI and the CCI branch. cci_rcg/cci_cbcr: CCI0 0x1312c/0x13144, CCI1 0x13148/0x13160.
 * Returns the 1-based index of the step that failed (0 = on); the caller undoes with cam_cc_cci_off. */
static inline int cam_cc_cci_on(const CamCcOps *c, uint32_t cci_rcg, uint32_t cci_cbcr) {
  const uint32_t rcgs[3] = {CamCcSlowAhbRcg, CamCcCamnocRcg, cci_rcg};
  const uint32_t branches[3] = {CamCcCpasAhbCbcr, CamCcCamnocCbcr, cci_cbcr};
  if (!cam_cc_usable(c)) return -1;
  if (cam_cc_gdsc(c, CamCcTitanGdsc, 1)) return 1;
  for (unsigned i = 0; i < 3; ++i) if (cam_cc_rcg_xo(c, rcgs[i])) return (int)(2 + i);
  c->write(c->context, CamCcCoreAhbCbcr, c->read(c->context, CamCcCoreAhbCbcr) | 1u);
  for (unsigned i = 0; i < 3; ++i) if (cam_cc_branch(c, branches[i], 1)) return (int)(5 + i);
  return 0;
}

/* Reverse of cam_cc_cci_on without the GDSC (the MCLK step switches it off last); the RCG words go back. */
static inline int cam_cc_cci_off(const CamCcOps *c, uint32_t cci_rcg, uint32_t cci_cbcr, const CamCcRcg *saved) {
  const uint32_t rcgs[3] = {CamCcSlowAhbRcg, CamCcCamnocRcg, cci_rcg};
  const uint32_t branches[3] = {CamCcCpasAhbCbcr, CamCcCamnocCbcr, cci_cbcr};
  if (!cam_cc_usable(c)) return -1;
  int first = 0;
  for (unsigned i = 3; i-- > 0;) { const int rc = cam_cc_branch(c, branches[i], 0); if (rc && !first) first = (int)(1 + i); }
  c->write(c->context, CamCcCoreAhbCbcr, c->read(c->context, CamCcCoreAhbCbcr) & ~1u);
  for (unsigned i = 3; i-- > 0;) if (saved) { const int rc = cam_cc_rcg_restore(c, rcgs[i], &saved[i]); if (rc && !first) first = (int)(4 + i); }
  return first;
}

#endif
