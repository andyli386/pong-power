/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* THOR CAMERA V247: front-camera probe, default off. Gate: /chosen thor-camera (u32), read once in start().
 * Absent or 0 = off: nothing is mapped. 1 = read-only inventory (register reads only; every window is mapped
 * read-only and the snapshot code has no write entry at all). 2 = ATTENDED ONLY, first power-up of the front
 * camera (qcom,cam-sensor1): reset GPIO108 low -> PM8010J ldoj3 vio 1.8 V, ldoj5 vana 2.8 V, ldoj2 vdig 1.104 V
 * through RPMh -> CAM_CC titan_top GDSC -> MCLK4 19.2 MHz (XO) on GPIO104 -> reset released -> CCI clocks and
 * pads GPIO208/209 -> CCI1 master 1 chip-id attempts -> everything off in strict reverse. CSID, IFE and the SMMU
 * are never programmed; the rear cameras are never touched. Every wait is bounded; a failed step is reported and
 * undone. The logic is in PongCamCc.h, PongCamCci.h, PongCamPower.h and PongCamInventory.h (host tested in
 * hosttest/); this file only maps registers and prints. The worker is started from the platform start path and
 * waits for the root volume plus 30 s, after the Wi-Fi and modem workers that share powerLock and the RPMh TCS.
 * Helpers used: pong_rpmh_vote (rail votes), thorCmdDirectory (CMD DB names), the Wi-Fi driver's SPMI observer
 * read and its GPIO mode word, the zizhan probe's window and CCI steps. */
#pragma once
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <libkern/c++/OSData.h>
#include <string.h>
#include "PongCamBoard.h"
#include "PongCamCc.h"
#include "PongCamCci.h"
#include "PongCamPower.h"
#include "PongCamInventory.h"
#include "PongPlatformResources.h"
#include "ThorModemCmdDb.h"
#include "../PongProbe.h"

extern "C" struct vnode *rootvnode;

/* Level 2 only continues when every PM8010J LDO can be read back through the SPMI observer. 0 = continue on
 * the RPMh acknowledgements alone, as stock Android does. */
#define CAM_REQUIRE_RAIL_READBACK 1

namespace thor_cam_probe {

struct Win {
  IOMemoryMap *map = nullptr;
  volatile uint8_t *va = nullptr;
  bool writable = false;
  bool open(uint64_t base, uint64_t bytes, bool write) {
    auto memory = IODeviceMemory::withRange(base, bytes);
    map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | (write ? 0 : kIOMapReadOnly)) : nullptr;
    if (memory) memory->release();
    va = map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) : nullptr;
    writable = write && va != nullptr;
    return va != nullptr;
  }
  uint32_t r(uint32_t at) const {
    const uint32_t v = *reinterpret_cast<const volatile uint32_t *>(va + at);
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
  }
  void w(uint32_t at, uint32_t v) {
    if (!writable) return; /* a read-only window drops writes instead of faulting */
    __asm__ volatile("dmb oshst" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(va + at) = v;
    __asm__ volatile("dsb sy" ::: "memory");
  }
  ~Win() { if (map) map->release(); }
};

static uint32_t win_read(void *c, uint32_t at) { return static_cast<Win *>(c)->r(at); }
static void win_write(void *c, uint32_t at, uint32_t v) { static_cast<Win *>(c)->w(at, v); }
static void pause_us(void *, unsigned us) { IODelay(us); }
static void pause_ms(void *) { IOSleep(1); }
static uint32_t io_read(void *c, unsigned window, uint32_t at) { return static_cast<Win **>(c)[window]->r(at); }
static uint32_t one_read(void *c, unsigned window, uint32_t at) { (void)window; return static_cast<Win *>(c)->r(at); }
static uint64_t now_ms() {
  uint64_t ns = 0;
  absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
  return ns / 1000000;
}

/* ---- level 1: read-only inventory ------------------------------------------------------------------------------- */

/* Addresses of the three rails in the CMD DB (DRAM, read-only mapping copied to heap like the modem preflight). */
static int cmd_db_rails(uint32_t *address) {
  Win db;
  if (!db.open(CamBaseCmdDb, kThorCmdDbBytes, false)) {
    IOLog("THOR CAMERA V247: FAIL cmd-db map\n");
    return -1;
  }
  auto *copy = static_cast<uint8_t *>(IOMallocData(kThorCmdDbBytes));
  if (!copy) {
    IOLog("THOR CAMERA V247: FAIL cmd-db memory\n");
    return -1;
  }
  for (unsigned i = 0; i < kThorCmdDbBytes; i += 4) {
    const uint32_t v = db.r(i);
    memcpy(copy + i, &v, 4);
  }
  __asm__ volatile("dmb oshld" ::: "memory");
  int rc = 0;
  for (unsigned i = 0; i < CAM_RAIL_COUNT; ++i) {
    address[i] = 0;
    const int found = cam_cmd_db_find(copy, kThorCmdDbBytes, kCamRails[i].name, &address[i]);
    if (found) address[i] = 0;
    rc |= found;
  }
  IOFreeData(copy, kThorCmdDbBytes);
  return rc ? -1 : 0;
}

/* Reads only: every window is mapped kIOMapReadOnly and the snapshot has no write entry. 0 = a window did not map. */
static bool inventory(const char *when) {
  Win gcc, camcc, tlmm, cci0, cci1, csid0, csidl0, ifel0, core;
  const bool mapped = gcc.open(0x100000, 0xa0000, false) && camcc.open(0xade0000, 0x20000, false) &&
                      tlmm.open(0xf100000, CAM_TLMM_WINDOW_BYTES, false) && cci0.open(0xac15000, 0x1000, false) &&
                      cci1.open(0xac16000, 0x1000, false) && csid0.open(0xacb7000, 0x1000, false) &&
                      csidl0.open(0xacc6000, 0x1000, false) && ifel0.open(0xacc6000, 0x1000, false) &&
                      core.open(0xc400000, 0x3000, false);
  if (!mapped) {
    IOLog("THOR CAMERA V247: FAIL map (%s); nothing was read\n", when);
    return false;
  }
  Win *windows[CamWinCount] = {&gcc, &camcc, &tlmm, &cci0, &cci1, &csid0, &csidl0, &ifel0, &core};
  const CamReadIo io = {windows, io_read};
  CamInventory in;
  cam_inventory(&io, &in);
  IOLog("THOR CAMERA V247: %s gcc camera_ahb=%x camera_xo=%x camera_bcr=%x (bit31 = clock off; bcr bit0 = held in reset)\n", when,
        in.gcc_ahb, in.gcc_xo, in.gcc_bcr);
  for (unsigned i = 0; i < CamPinCount; ++i) {
    const uint32_t cfg = in.pin_cfg[i], iov = in.pin_io[i];
    IOLog("THOR CAMERA V247: %s pin=%u cfg=%x func=%u oe=%u pull=%u drive=%umA egpio=%u/%u in=%u out=%u\n", when,
          kCamPins[i], cfg, (cfg >> CAM_PIN_FUNC_SHIFT) & 15, (cfg >> 9) & 1, cfg & 3,
          ((cfg >> CAM_PIN_DRIVE_SHIFT) & 7) * 2, (cfg >> 11) & 1, (cfg >> 12) & 1, iov & 1, (iov >> 1) & 1);
  }
  IOLog("THOR CAMERA V247: %s camcc read=%u (0 = camera AHB clock off, CAM_CC not touched)\n", when, in.camcc_read);
  if (in.camcc_read) {
    IOLog("THOR CAMERA V247: %s camcc gdscr titan=%x bps=%x ife0=%x ife1=%x ife2=%x ipe0=%x sbi=%x sfe0=%x sfe1=%x\n", when,
          in.gdscr[8], in.gdscr[0], in.gdscr[1], in.gdscr[2], in.gdscr[3], in.gdscr[4], in.gdscr[5], in.gdscr[6], in.gdscr[7]);
    IOLog("THOR CAMERA V247: %s camcc mclk4 rcg=%x/%x branch=%x cci1 rcg=%x/%x branch=%x slow_ahb=%x/%x fast_ahb=%x/%x camnoc=%x/%x\n",
          when, in.mclk_rcg_cmd, in.mclk_rcg_cfg, in.mclk_cbcr, in.cci_rcg_cmd, in.cci_rcg_cfg, in.cci_cbcr,
          in.slow_rcg_cmd, in.slow_rcg_cfg, in.fast_rcg_cmd, in.fast_rcg_cfg, in.camnoc_rcg_cmd, in.camnoc_rcg_cfg);
    IOLog("THOR CAMERA V247: %s camcc cpas_ahb=%x camnoc_axi=%x core_ahb=%x (bit31 = off)\n", when, in.cpas_cbcr,
          in.camnoc_cbcr, in.core_cbcr);
    IOLog("THOR CAMERA V247: %s titan blocks read=%u (0 = titan_top off or its AHB stopped) cci0=%x cci1=%x csid0=%x csid_lite0=%x ife_lite0=%x\n",
          when, in.titan_read, in.cci0_version, in.cci1_version, in.csid0_version, in.csid_lite0_version, in.ife_lite0_version);
  }
  uint32_t address[CAM_RAIL_COUNT] = {};
  (void)cmd_db_rails(address); /* only reads; prints its own FAIL line */
  IOLog("THOR CAMERA V247: %s cmd-db ldoj3=%x ldoj5=%x ldoj2=%x (0 = absent)\n", when, address[0], address[1], address[2]);
  const CamReadIo spmi = {&core, one_read};
  const unsigned channels = cam_spmi_channels(&spmi);
  for (unsigned i = 0; i < CAM_RAIL_COUNT; ++i) {
    const int channel = cam_spmi_channel(&spmi, channels, cam_rail_ppid(&kCamRails[i]));
    IOLog("THOR CAMERA V247: %s spmi %s slave=%u peripheral=%x channel=%d of %u\n", when, kCamRails[i].name,
          CAM_PM8010J_SLAVE, kCamRails[i].peripheral, channel, channels);
  }
  IOLog("THOR CAMERA V247: %s snapshot done camcc_read=%u writes=0\n", when, in.camcc_read);
  return true;
}

/* ---- level 2: attended power-up ------------------------------------------------------------------------------- */

struct Ctx {
  Win gcc, camcc, cci, tlmm, core, obs, cci0, csid0, csidl0, ifel0;
  uint32_t saved_cfg[CamPinCount] = {}, saved_io[CamPinCount] = {};
  CamCcRcg saved_mclk{}, saved_cci[3]{};
  CamRpmhOps rpmh{};
  uint32_t rail_address[CAM_RAIL_COUNT] = {};
  int rail_channel[CAM_RAIL_COUNT] = {-1, -1, -1};
  unsigned sample_index = 0;
  bool ahb_owned = false, after_taken = false;
  uint32_t after[6] = {}; /* titan GDSCR, MCLK4, CCI1, CPAS AHB, CAMNOC AXI, core AHB */
  CamIdResult id{};
};
enum { CtxReset = 1, CtxScl = 2 }; /* indexes into kCamPins after GPIO104 at 0 */

static int rpmh_vote(void *, uint32_t address, uint32_t value) { return pong_rpmh_vote(address, value) ? 0 : 1; }

/* The output level goes first, then the mode word, then the level again: no glitch when the mode changes (the
 * Wi-Fi driver's pin()). */
static void pin_apply(Win &tlmm, unsigned index, uint32_t cfg, unsigned out) {
  const uint32_t at = kCamPins[index] * 0x1000u;
  tlmm.w(at + 4, out);
  tlmm.w(at, cfg);
  tlmm.w(at + 4, out);
}

/* SPMI observer read of one LDO register: the Wi-Fi driver's railReady path (arbiter v7 observer at 0xc440000,
 * 0x20 bytes per channel: command word, status at +8, data at +0x18). Bounded at 2 ms. */
static bool spmi_read(Win &obs, unsigned channel, unsigned reg, uint8_t *out, unsigned bytes) {
  if (!bytes || bytes > 8 || channel >= 1024) return false;
  const uint32_t base = channel * 0x20;
  obs.w(base, (1u << 27) | (reg << 4) | (bytes - 1));
  const uint64_t end = now_ms() + 2;
  uint32_t status = 0;
  do {
    status = obs.r(base + 8);
  } while (!(status & 1) && now_ms() < end);
  if ((status & 15) != 1) return false;
  const uint32_t words[2] = {obs.r(base + 0x18), bytes > 4 ? obs.r(base + 0x1c) : 0};
  for (unsigned i = 0; i < bytes; ++i) out[i] = (uint8_t)(words[i / 4] >> (8 * (i % 4)));
  return true;
}

/* One complete sample of the rail Ctx::sample_index points at; 0 when any register could not be read. */
static int rail_sample(void *ctx, CamRailSample *s) {
  auto *c = static_cast<Ctx *>(ctx);
  uint8_t voltage[2] = {};
  memset(s, 0, sizeof *s);
  const int channel = c->rail_channel[c->sample_index];
  if (channel < 0) return 0;
  const unsigned ch = unsigned(channel);
  if (!spmi_read(c->obs, ch, 4, &s->type, 1) || !spmi_read(c->obs, ch, 5, &s->subtype, 1) ||
      !spmi_read(c->obs, ch, 8, &s->status, 1) || !spmi_read(c->obs, ch, 0x46, &s->enable, 1) ||
      !spmi_read(c->obs, ch, 0x40, voltage, 2)) return 0;
  s->mv = unsigned(voltage[0]) | (unsigned(voltage[1]) << 8);
  return 1;
}

static int reset_op(void *ctx, int release) {
  auto *c = static_cast<Ctx *>(ctx);
  pin_apply(c->tlmm, CtxReset, cam_pin_config(c->saved_cfg[CtxReset], CamFuncGpio, CamPullDown, 2) | CAM_PIN_OE,
            release ? CAM_PIN_IO_OUT : 0);
  if (release) IOSleep(20); /* Sony sensors want >= 8 ms after XCLR; the zizhan probe waited 10 ms before the CCI */
  const uint32_t at = kCamPins[CtxReset] * 0x1000u;
  IOLog("THOR CAMERA V247: reset gpio%u %s cfg=%x io=%x\n", kCamPins[CtxReset], release ? "released" : "asserted low",
        c->tlmm.r(at), c->tlmm.r(at + 4));
  return 0;
}

/* What the power-down left in CAM_CC: titan GDSCR, MCLK4, CCI1, CPAS AHB, CAMNOC AXI, core AHB. */
static void take_after(Ctx &c) {
  const uint32_t offsets[6] = {CamCcTitanGdsc, CamMclkCbcr, CamCcCci1Cbcr, CamCcCpasAhbCbcr, CamCcCamnocCbcr, CamCcCoreAhbCbcr};
  for (unsigned i = 0; i < 6; ++i) c.after[i] = c.camcc.r(offsets[i]);
  c.after_taken = true;
}

static int ahb_op(void *ctx, int on) {
  auto *c = static_cast<Ctx *>(ctx);
  if (!on) {
    if (c->ahb_owned && !c->after_taken) take_after(*c); /* read CAM_CC while its clock still runs */
    if (c->ahb_owned) {
      c->gcc.w(CAM_GCC_CAMERA_AHB_CBCR, c->gcc.r(CAM_GCC_CAMERA_AHB_CBCR) & ~1u);
      c->ahb_owned = false;
    }
    IOLog("THOR CAMERA V247: gcc camera ahb off reg=%x owned=0\n", c->gcc.r(CAM_GCC_CAMERA_AHB_CBCR));
    return 0;
  }
  const uint32_t before = c->gcc.r(CAM_GCC_CAMERA_AHB_CBCR);
  if (!(before & CAM_CLK_OFF)) {
    IOLog("THOR CAMERA V247: gcc camera ahb already running reg=%x owned=0\n", before);
    return 0;
  }
  c->gcc.w(CAM_GCC_CAMERA_AHB_CBCR, before | 1u);
  for (unsigned i = 0; i < 1000 && (c->gcc.r(CAM_GCC_CAMERA_AHB_CBCR) & CAM_CLK_OFF); ++i) IODelay(10);
  c->ahb_owned = !(c->gcc.r(CAM_GCC_CAMERA_AHB_CBCR) & CAM_CLK_OFF);
  IOLog("THOR CAMERA V247: gcc camera ahb was=%x now=%x owned=%u\n", before, c->gcc.r(CAM_GCC_CAMERA_AHB_CBCR),
        unsigned(c->ahb_owned));
  if (c->ahb_owned) return 0;
  c->gcc.w(CAM_GCC_CAMERA_AHB_CBCR, c->gcc.r(CAM_GCC_CAMERA_AHB_CBCR) & ~1u);
  return 1;
}

static int rail_op(void *ctx, unsigned index, int on) {
  auto *c = static_cast<Ctx *>(ctx);
  const CamRail &rail = kCamRails[index];
  const int rc = cam_rail_switch(&c->rpmh, c->rail_address[index], rail.mv, on);
  if (!on) {
    IOLog("THOR CAMERA V247: rail off %s addr=%x rc=%d\n", rail.name, c->rail_address[index], rc);
    return rc ? 1 : 0;
  }
  CamRailSample s{};
  c->sample_index = index;
  const CamRailWaitOps wait = {c, rail_sample, pause_ms};
  const int settled = rc ? 0 : cam_rail_wait(&wait, rail.mv, 100);
  (void)rail_sample(c, &s);
  IOLog("THOR CAMERA V247: rail %s %umV addr=%x channel=%d rpmh_rc=%d type=%x/%x status=%x enable=%x mv=%u settled=%u\n",
        rail.name, rail.mv, c->rail_address[index], c->rail_channel[index], rc, s.type, s.subtype, s.status, s.enable,
        s.mv, unsigned(settled));
  return settled ? 0 : (rc ? rc : 2);
}

static int mclk_op(void *ctx, int on) {
  auto *c = static_cast<Ctx *>(ctx);
  const CamCcOps cc = {&c->camcc, win_read, win_write, pause_us, 1000};
  if (on) {
    cam_cc_rcg_save(&cc, CamMclkRcg, &c->saved_mclk);
    unsigned stage = 0;
    const int rc = cam_cc_mclk_on(&cc, CamMclkRcg, CamMclkCbcr, &stage);
    IOLog("THOR CAMERA V247: mclk rc=%d stage=%u gdscr=%x rcg=%x/%x branch=%x\n", rc, stage, c->camcc.r(CamCcTitanGdsc),
          c->camcc.r(CamMclkRcg), c->camcc.r(CamMclkRcg + 4), c->camcc.r(CamMclkCbcr));
    if (rc) return (int)(100 + stage); /* cam_cc_mclk_on has already undone its steps; the RCG words go back in the off call */
    pin_apply(c->tlmm, 0, cam_pin_config(c->saved_cfg[0], CamFuncCamMclk, CamPullNone, 4), c->saved_io[0]);
    IOSleep(1);
    IOLog("THOR CAMERA V247: mclk pin gpio%u cfg=%x\n", kCamPins[0], c->tlmm.r(kCamPins[0] * 0x1000u));
    return 0;
  }
  pin_apply(c->tlmm, 0, c->saved_cfg[0], c->saved_io[0]);
  const int rc = cam_cc_mclk_off(&cc, CamMclkRcg, CamMclkCbcr, &c->saved_mclk);
  IOLog("THOR CAMERA V247: mclk off rc=%d branch=%x rcg=%x/%x gdscr=%x\n", rc, c->camcc.r(CamMclkCbcr),
        c->camcc.r(CamMclkRcg), c->camcc.r(CamMclkRcg + 4), c->camcc.r(CamCcTitanGdsc));
  return rc ? 1 : 0;
}

static const uint32_t kCciRcgs[3] = {CamCcSlowAhbRcg, CamCcCamnocRcg, CamCcCci1Rcg};

static int bus_op(void *ctx, int on) {
  auto *c = static_cast<Ctx *>(ctx);
  const CamCcOps cc = {&c->camcc, win_read, win_write, pause_us, 1000};
  if (on) {
    for (unsigned i = 0; i < 3; ++i) cam_cc_rcg_save(&cc, kCciRcgs[i], &c->saved_cci[i]);
    const int step = cam_cc_cci_on(&cc, CamCcCci1Rcg, CamCcCci1Cbcr);
    if (step) {
      const int undone = cam_cc_cci_off(&cc, CamCcCci1Rcg, CamCcCci1Cbcr, c->saved_cci);
      IOLog("THOR CAMERA V247: FAIL cci clocks step=%d undone=%d gdscr=%x\n", step, undone, c->camcc.r(CamCcTitanGdsc));
      return step;
    }
    /* cci3_active: function cci_i2c, 4 mA, pull-up, and the eGPIO pair claimed for APPS (qcom,apps). */
    for (unsigned i = CtxScl; i < CamPinCount; ++i)
      pin_apply(c->tlmm, i, cam_pin_claim_egpio(cam_pin_config(c->saved_cfg[i], CamFuncCciI2c, CamPullUp, 4)), c->saved_io[i]);
    IOLog("THOR CAMERA V247: cci clocks on gdscr=%x cci1 rcg=%x/%x branch=%x core_ahb=%x cpas_ahb=%x camnoc=%x\n",
          c->camcc.r(CamCcTitanGdsc), c->camcc.r(CamCcCci1Rcg), c->camcc.r(CamCcCci1Rcg + 4), c->camcc.r(CamCcCci1Cbcr),
          c->camcc.r(CamCcCoreAhbCbcr), c->camcc.r(CamCcCpasAhbCbcr), c->camcc.r(CamCcCamnocCbcr));
    IOLog("THOR CAMERA V247: cci pads gpio%u=%x gpio%u=%x\n", kCamPins[2], c->tlmm.r(kCamPins[2] * 0x1000u),
          kCamPins[3], c->tlmm.r(kCamPins[3] * 0x1000u));
    return 0;
  }
  for (unsigned i = CtxScl; i < CamPinCount; ++i) pin_apply(c->tlmm, i, c->saved_cfg[i], c->saved_io[i]);
  const int step = cam_cc_cci_off(&cc, CamCcCci1Rcg, CamCcCci1Cbcr, c->saved_cci);
  IOLog("THOR CAMERA V247: cci clocks off step=%d cci1=%x cpas_ahb=%x camnoc=%x core_ahb=%x slow_ahb=%x/%x camnoc_rcg=%x/%x\n",
        step, c->camcc.r(CamCcCci1Cbcr), c->camcc.r(CamCcCpasAhbCbcr), c->camcc.r(CamCcCamnocCbcr),
        c->camcc.r(CamCcCoreAhbCbcr), c->camcc.r(CamCcSlowAhbRcg), c->camcc.r(CamCcSlowAhbRcg + 4),
        c->camcc.r(CamCcCamnocRcg), c->camcc.r(CamCcCamnocRcg + 4));
  return step ? 1 : 0;
}

static void id_attempt(void *, unsigned index, const CamIdAttempt *a, int rc, const uint8_t *id) {
  IOLog("THOR CAMERA V247: cci m1 try=%u %s addr=%02x reg=%04x rc=%d id=%02x%02x%02x\n", index, a->family, a->addr7,
        a->reg, rc, id[0], id[1], id[2]);
}

/* Titan is powered and its AHB branches run here, so the hardware version words can be read safely. */
static int identify_op(void *ctx) {
  auto *c = static_cast<Ctx *>(ctx);
  IOLog("THOR CAMERA V247: titan hw cci1=%x cci0=%x csid0=%x csid_lite0=%x ife_lite0=%x (reads only)\n", c->cci.r(0),
        c->cci0.r(0), c->csid0.r(0), c->csidl0.r(0), c->ifel0.r(0));
  const CamCciOps co = {&c->cci, win_read, win_write, pause_us, 2000};
  const CamIdReport report = {c, id_attempt};
  const int rc = cam_cci_identify(&co, 1, kCamIdAttempts, CamIdAttemptCount, &report, &c->id);
  if (!rc)
    IOLog("THOR CAMERA V247: ID ANSWERED %s addr=%02x reg=%04x id=%02x%02x%02x\n", c->id.attempt->family,
          c->id.attempt->addr7, c->id.attempt->reg, c->id.id[0], c->id.id[1], c->id.id[2]);
  else
    IOLog("THOR CAMERA V247: ID no answer tries=%u rc=%d\n", CamIdAttemptCount, rc);
  return rc;
}

static void attended() {
  IOLog("THOR CAMERA V247: ATTENDED front camera: reset gpio108 low; vio ldoj3 1800 mV, vana ldoj5 2800 mV, vdig ldoj2 1104 mV (RPMh); MCLK4 19.2 MHz on gpio104; reset released; CCI1 master 1 on gpio208/209\n");
  inventory("before");
  PongProbeRecord(8, "thor-camera", PongProbeRunning, "level 2, attended power-up of the front camera", 2);
  Ctx c;
  if (!c.gcc.open(0x100000, 0xa0000, true) || !c.camcc.open(0xade0000, 0x20000, true) || !c.cci.open(0xac16000, 0x1000, true) ||
      !c.tlmm.open(0xf100000, CAM_TLMM_WINDOW_BYTES, true) || !c.core.open(0xc400000, 0x3000, false) ||
      !c.obs.open(0xc440000, 0x80000, true) || !c.cci0.open(0xac15000, 0x1000, false) ||
      !c.csid0.open(0xacb7000, 0x1000, false) || !c.csidl0.open(0xacc6000, 0x1000, false) ||
      !c.ifel0.open(0xacc6000, 0x1000, false)) {
    IOLog("THOR CAMERA V247: FAIL map (attended); nothing was switched on\n");
    PongProbeRecord(8, "thor-camera", PongProbeSkip, "map failed before anything was switched on", 0);
    return;
  }
  c.rpmh = CamRpmhOps{&c, rpmh_vote};
  for (unsigned i = 0; i < CamPinCount; ++i) {
    c.saved_cfg[i] = c.tlmm.r(kCamPins[i] * 0x1000u);
    c.saved_io[i] = c.tlmm.r(kCamPins[i] * 0x1000u + 4);
  }
  if (cmd_db_rails(c.rail_address)) {
    IOLog("THOR CAMERA V247: SKIP cmd-db lacks ldoj3/ldoj5/ldoj2; nothing was switched on\n");
    PongProbeRecord(8, "thor-camera", PongProbeSkip, "CMD DB has no ldoj3, ldoj5 or ldoj2", 0);
    return;
  }
  IOLog("THOR CAMERA V247: cmd-db ldoj3=%x ldoj5=%x ldoj2=%x\n", c.rail_address[0], c.rail_address[1], c.rail_address[2]);
  /* Pre-flight, with everything still off: the observer channel of each rail and its present state. */
  const CamReadIo spmi = {&c.core, one_read};
  const unsigned channels = cam_spmi_channels(&spmi);
  unsigned missing = 0;
  for (unsigned i = 0; i < CAM_RAIL_COUNT; ++i) {
    c.rail_channel[i] = cam_spmi_channel(&spmi, channels, cam_rail_ppid(&kCamRails[i]));
    c.sample_index = i;
    CamRailSample s{};
    const int got = c.rail_channel[i] >= 0 && rail_sample(&c, &s);
    IOLog("THOR CAMERA V247: spmi %s slave=%u peripheral=%x channel=%d of %u read=%d type=%x/%x status=%x enable=%x mv=%u\n",
          kCamRails[i].name, CAM_PM8010J_SLAVE, kCamRails[i].peripheral, c.rail_channel[i], channels, got, s.type, s.subtype,
          s.status, s.enable, s.mv);
    if (c.rail_channel[i] < 0) missing |= 1u << i;
  }
  if (missing && CAM_REQUIRE_RAIL_READBACK) {
    IOLog("THOR CAMERA V247: SKIP no SPMI observer channel for PM8010J LDOs mask=%x; nothing was switched on\n", missing);
    PongProbeRecord(8, "thor-camera", PongProbeSkip, "no SPMI observer channel for the rails", missing);
    return;
  }
  const CamSeqOps ops = {&c, reset_op, ahb_op, rail_op, mclk_op, bus_op, identify_op};
  CamSeqResult r;
  const int failed = cam_sequence(&ops, CAM_RAIL_COUNT, &r);
  pin_apply(c.tlmm, CtxReset, c.saved_cfg[CtxReset], c.saved_io[CtxReset]); /* the reset pin goes back to its boot state */
  if (!c.after_taken) take_after(c);
  unsigned pins_restored = 0;
  for (unsigned i = 0; i < CamPinCount; ++i)
    pins_restored += c.tlmm.r(kCamPins[i] * 0x1000u) == c.saved_cfg[i] && c.tlmm.r(kCamPins[i] * 0x1000u + 4) == c.saved_io[i];
  const uint32_t off = c.after[1] & c.after[2] & c.after[3] & c.after[4] & c.after[5]; /* every branch CLK_OFF */
  const int clocks_off = !(c.after[0] & CAM_GDSC_PWR_ON) && (off & CAM_CLK_OFF) != 0;
  unsigned rails_off = 0;
  for (unsigned i = 0; i < CAM_RAIL_COUNT; ++i) {
    c.sample_index = i;
    CamRailSample s{};
    const int got = rail_sample(&c, &s); /* a rail that cannot be read is not counted as off */
    if (got && !(s.enable & 0x80)) ++rails_off;
    IOLog("THOR CAMERA V247: after rail %s read=%d status=%x enable=%x mv=%u\n", kCamRails[i].name, got, s.status, s.enable, s.mv);
  }
  IOLog("THOR CAMERA V247: after camcc titan_gdscr=%x mclk4=%x cci1=%x cpas_ahb=%x camnoc=%x core_ahb=%x gcc_camera_ahb=%x\n",
        c.after[0], c.after[1], c.after[2], c.after[3], c.after[4], c.after[5], c.gcc.r(CAM_GCC_CAMERA_AHB_CBCR));
  IOLog("THOR CAMERA V247: power-down failed_step=%d rail=%u id=%d left=%x\n", r.failed_step, r.failed_rail, r.id_rc, r.left);
  const int ok = !failed && !r.id_rc && !r.left && pins_restored == CamPinCount && clocks_off && rails_off == CAM_RAIL_COUNT;
  IOLog("THOR CAMERA V247: DONE attended id_rc=%d failed_step=%d left=%x rails_off=%u clocks_off=%d pins_restored=%u\n",
        r.id_rc, failed, r.left, rails_off, clocks_off, pins_restored);
  PongProbeRecord(8, "thor-camera", ok ? PongProbePass : PongProbeFail,
                  ok ? "front camera answered; rails, clocks and GDSC off again" : "see the THOR CAMERA V247 lines",
                  (uint64_t)r.left << 32 | (uint64_t)(unsigned)failed << 16 | (unsigned)(r.id_rc == 0));
}

static uint32_t probe_mode;

static void worker(void *, wait_result_t) {
  for (unsigned i = 0; i < 1200 && !__atomic_load_n(&rootvnode, __ATOMIC_ACQUIRE); ++i) IOSleep(100);
  IOSleep(30000); /* after the Wi-Fi bring-up and the modem probes, which share powerLock and the RPMh TCS */
  if (probe_mode == 1) {
    const bool read = inventory("inventory");
    PongProbeRecord(8, "thor-camera", read ? PongProbePass : PongProbeFail, read ? "read-only inventory, no write" : "a window did not map", 0);
  } else {
    attended();
  }
  thread_terminate(current_thread());
  thread_block(THREAD_CONTINUE_NULL);
}

/* Reads /chosen thor-camera once (the same lookup the Wi-Fi and BT gates use). Absent or 0: off, nothing is
 * mapped and no thread is started. Without a device tree plane yet it returns and a later call reads the gate. */
static void start() {
  static uint32_t started;
  if (__atomic_load_n(&started, __ATOMIC_ACQUIRE)) return;
  IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
  if (!chosen) return;
  auto data = OSDynamicCast(OSData, chosen->getProperty("thor-camera"));
  uint32_t value = 0;
  if (data && data->getLength() == sizeof value) memcpy(&value, data->getBytesNoCopy(), sizeof value);
  chosen->release();
  if (__atomic_exchange_n(&started, 1u, __ATOMIC_ACQ_REL)) return; /* one reader per boot */
  if (!value) return;
  if (value > 2) {
    IOLog("THOR CAMERA V247: SKIP unsupported-mode=%u\n", value);
    PongProbeRecord(8, "thor-camera", PongProbeSkip, "unsupported thor-camera value", value);
    return;
  }
  probe_mode = value;
  thread_t thread = THREAD_NULL;
  if (kernel_thread_start(worker, nullptr, &thread) != KERN_SUCCESS) {
    IOLog("THOR CAMERA V247: FAIL worker-start mode=%u\n", value);
    PongProbeRecord(8, "thor-camera", PongProbeFail, "worker thread not started", value);
    return;
  }
  thread_deallocate(thread);
  IOLog("THOR CAMERA V247: RUNNING mode=%u readonly=%u\n", value, unsigned(value == 1));
}
} // namespace thor_cam_probe
