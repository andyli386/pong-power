/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* THOR CAMERA V247: read-only inventory of the camera clock, power, pin and CCI state (pure logic, host tested
 * in hosttest/). It reads through a table that has no write entry at all, so level 1 cannot write anything by
 * construction; the kernel maps its windows read-only as well. Two hardware gates are built in: CAM_CC
 * (0xade0000) is only read while GCC_CAMERA_AHB_CLK runs, and the CCI, CSID and IFE blocks (they sit in
 * titan_top) are only read while the titan_top GDSC is powered and both of its AHB branches run. A read past
 * either gate can fault the bus, so at a normal boot the titan blocks are reported as not read. */
#ifndef PONG_CAM_INVENTORY_H
#define PONG_CAM_INVENTORY_H
#include <string.h>
#include "PongCamBoard.h"

enum { CamWinGcc = 0, CamWinCamcc, CamWinTlmm, CamWinCci0, CamWinCci1, CamWinCsid0, CamWinCsidLite0, CamWinIfeLite0, CamWinSpmi, CamWinCount };

typedef struct { void *context; uint32_t (*read)(void *context, unsigned window, uint32_t offset); } CamReadIo;

static const uint32_t kCamGdscOffsets[CamGdscCount] = {
  CamCcBpsGdsc, CamCcIfe0Gdsc, CamCcIfe1Gdsc, CamCcIfe2Gdsc, CamCcIpe0Gdsc, CamCcSbiGdsc, CamCcSfe0Gdsc, CamCcSfe1Gdsc, CamCcTitanGdsc,
};
enum { CamGdscTitan = 8 };
static const unsigned kCamPins[CamPinCount] = {CamPinMclk, CamPinReset, CamPinScl, CamPinSda};

typedef struct {
  uint32_t gcc_ahb, gcc_xo, gcc_bcr; /* GCC_CAMERA_AHB_CLK and GCC_CAMERA_XO_CLK branches, GCC_CAMERA_BCR */
  uint32_t pin_cfg[CamPinCount], pin_io[CamPinCount]; /* GPIO104, 108, 208, 209 */
  unsigned camcc_read; /* 0: the camera AHB clock is off and CAM_CC was not touched */
  uint32_t gdscr[CamGdscCount]; /* bps, ife0..2, ipe0, sbi, sfe0, sfe1, titan_top */
  uint32_t mclk_rcg_cmd, mclk_rcg_cfg, mclk_cbcr; /* MCLK4 */
  uint32_t cci_rcg_cmd, cci_rcg_cfg, cci_cbcr; /* CCI1 */
  uint32_t slow_rcg_cmd, slow_rcg_cfg, fast_rcg_cmd, fast_rcg_cfg, camnoc_rcg_cmd, camnoc_rcg_cfg;
  uint32_t cpas_cbcr, camnoc_cbcr, core_cbcr;
  unsigned titan_read; /* 0: titan_top is off or its AHB branches are stopped and the blocks were not touched */
  uint32_t cci0_version, cci1_version, csid0_version, csid_lite0_version, ife_lite0_version; /* register 0 */
} CamInventory;

static inline uint32_t cam_read(const CamReadIo *io, unsigned window, uint32_t offset) {
  return io && io->read ? io->read(io->context, window, offset) : 0;
}

static inline void cam_inventory(const CamReadIo *io, CamInventory *out) {
  memset(out, 0, sizeof *out);
  if (!io || !io->read) return;
  out->gcc_ahb = cam_read(io, CamWinGcc, CAM_GCC_CAMERA_AHB_CBCR);
  out->gcc_xo = cam_read(io, CamWinGcc, CAM_GCC_CAMERA_XO_CBCR);
  out->gcc_bcr = cam_read(io, CamWinGcc, CAM_GCC_CAMERA_BCR);
  for (unsigned i = 0; i < CamPinCount; ++i) {
    out->pin_cfg[i] = cam_read(io, CamWinTlmm, kCamPins[i] * 0x1000u);
    out->pin_io[i] = cam_read(io, CamWinTlmm, kCamPins[i] * 0x1000u + 4);
  }
  if (out->gcc_ahb & CAM_CLK_OFF) return;
  out->camcc_read = 1;
  for (unsigned i = 0; i < CamGdscCount; ++i) out->gdscr[i] = cam_read(io, CamWinCamcc, kCamGdscOffsets[i]);
  out->mclk_rcg_cmd = cam_read(io, CamWinCamcc, CamMclkRcg);
  out->mclk_rcg_cfg = cam_read(io, CamWinCamcc, CamMclkRcg + 4);
  out->mclk_cbcr = cam_read(io, CamWinCamcc, CamMclkCbcr);
  out->cci_rcg_cmd = cam_read(io, CamWinCamcc, CamCcCci1Rcg);
  out->cci_rcg_cfg = cam_read(io, CamWinCamcc, CamCcCci1Rcg + 4);
  out->cci_cbcr = cam_read(io, CamWinCamcc, CamCcCci1Cbcr);
  out->slow_rcg_cmd = cam_read(io, CamWinCamcc, CamCcSlowAhbRcg);
  out->slow_rcg_cfg = cam_read(io, CamWinCamcc, CamCcSlowAhbRcg + 4);
  out->fast_rcg_cmd = cam_read(io, CamWinCamcc, CamCcFastAhbRcg);
  out->fast_rcg_cfg = cam_read(io, CamWinCamcc, CamCcFastAhbRcg + 4);
  out->camnoc_rcg_cmd = cam_read(io, CamWinCamcc, CamCcCamnocRcg);
  out->camnoc_rcg_cfg = cam_read(io, CamWinCamcc, CamCcCamnocRcg + 4);
  out->cpas_cbcr = cam_read(io, CamWinCamcc, CamCcCpasAhbCbcr);
  out->camnoc_cbcr = cam_read(io, CamWinCamcc, CamCcCamnocCbcr);
  out->core_cbcr = cam_read(io, CamWinCamcc, CamCcCoreAhbCbcr);
  if (!(out->gdscr[CamGdscTitan] & CAM_GDSC_PWR_ON) || (out->cpas_cbcr & CAM_CLK_OFF) || (out->core_cbcr & CAM_CLK_OFF)) return;
  out->titan_read = 1;
  out->cci0_version = cam_read(io, CamWinCci0, 0);
  out->cci1_version = cam_read(io, CamWinCci1, 0);
  out->csid0_version = cam_read(io, CamWinCsid0, 0);
  out->csid_lite0_version = cam_read(io, CamWinCsidLite0, 0);
  out->ife_lite0_version = cam_read(io, CamWinIfeLite0, 0);
}

/* SPMI arbiter v7: the mapping word at core + 0x2000 + 4*i of channel i carries its PPID in bits 19:8 (the
 * table the Wi-Fi driver reads); core + 4 holds the channel count in bits 10:0. -1 when no channel is mapped. */
static inline unsigned cam_spmi_channels(const CamReadIo *io) { return cam_read(io, CamWinSpmi, 4) & 0x7ffu; }

static inline int cam_spmi_channel(const CamReadIo *io, unsigned channels, unsigned ppid) {
  for (unsigned i = 0; i < channels && i < 1024; ++i)
    if (((cam_read(io, CamWinSpmi, 0x2000 + 4 * i) >> 8) & 0xfffu) == ppid) return (int)i;
  return -1;
}

#endif
