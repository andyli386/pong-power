/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* THOR CAMERA V247: rail votes and the attended power sequence (pure logic, host tested in hosttest/).
 * The front camera's rails are PM8010J LDOs behind RPMh VRM (Linux qcom-rpmh-regulator.c): MODE 7 = HPM at
 * address + 8, VOLTAGE in millivolts at + 0, ENABLE at + 4. The kernel sends them with pong_rpmh_vote(), the
 * same vote the Wi-Fi driver's supplies() sends for its rails. The power-up order is reset low, camera AHB
 * clock, vio, vana, vdig, MCLK4, reset released, CCI bus; power-down is the strict reverse and always runs. */
#ifndef PONG_CAM_POWER_H
#define PONG_CAM_POWER_H
#include <string.h>
#include "PongCamBoard.h"
#include "ThorModemCmdDb.h"

/* CMD DB entry of one RPMh resource in the layout thorCmdDirectory parses: 24 bytes, the 8-byte name first,
 * the ARC address at +16. 0 = found. */
static inline int cam_cmd_db_find(const uint8_t *db, size_t bytes, const char *name, uint32_t *address) {
  ThorCmdDirectory directory;
  uint8_t key[8] = {0};
  unsigned n = 0;
  memset(&directory, 0, sizeof directory);
  if (!db || !name || !address) return 1;
  while (name[n] && n < sizeof key) { key[n] = (uint8_t)name[n]; ++n; }
  if (name[n] || !thorCmdDirectory(db, bytes, directory)) return 1;
  for (unsigned t = 0; t < directory.count; ++t) {
    const ThorCmdTable table = directory.tables[t];
    for (size_t pos = table.start; pos < table.end; pos += kThorCmdEntryBytes) {
      const uint8_t *entry = db + pos;
      if (memcmp(entry, key, sizeof key)) continue;
      const uint32_t found = thorCmdLe32(entry + 16);
      if (!found || (found & 3)) return 1;
      *address = found;
      return 0;
    }
  }
  return 1;
}

typedef struct { void *context; int (*vote)(void *context, uint32_t address, uint32_t value); } CamRpmhOps;

/* One LDO: on = mode, voltage, enable in that order; off = enable 0 only, which is what Linux sends. Returns 0,
 * else the 1-based index of the write that failed (-1 = bad argument). Nothing is retried. */
static inline int cam_rail_switch(const CamRpmhOps *o, uint32_t address, unsigned mv, int on) {
  if (!o || !o->vote || !address || (address & 3) || mv < 320 || mv > 3544) return -1;
  if (!on) return o->vote(o->context, address + CAM_VRM_ENABLE, 0) ? 0 : 1;
  if (!o->vote(o->context, address + CAM_VRM_MODE, CAM_VRM_LDO_HPM)) return 1;
  if (!o->vote(o->context, address + CAM_VRM_VOLTAGE, mv)) return 2;
  return o->vote(o->context, address + CAM_VRM_ENABLE, 1) ? 0 : 3;
}

/* LDO peripheral read through the SPMI observer (the same registers as the Wi-Fi driver's railReady): TYPE 4,
 * SUBTYPE 5, STATUS 8 (bit 7 = ready), ENABLE 0x46 (bit 7), VSET 0x40/0x41 in millivolts. */
typedef struct { uint8_t type, subtype, status, enable; unsigned mv; } CamRailSample;
static inline int cam_rail_settled(const CamRailSample *s, unsigned mv) {
  return (s->status & 0x80) != 0 && (s->enable & 0x80) != 0 && s->mv == mv;
}

typedef struct {
  void *context;
  int (*sample)(void *context, CamRailSample *s); /* one complete observer read; 0 when it failed */
  void (*pause_ms)(void *context);
} CamRailWaitOps;

/* Bounded: at most polls samples; 1 = the rail is enabled at exactly mv. A rail that never gets there costs
 * polls x pause and ends as a failure. */
static inline int cam_rail_wait(const CamRailWaitOps *o, unsigned mv, unsigned polls) {
  CamRailSample s;
  if (!o || !o->sample || !o->pause_ms) return 0;
  for (unsigned i = 0; i < polls; ++i) {
    memset(&s, 0, sizeof s);
    if (o->sample(o->context, &s) && cam_rail_settled(&s, mv)) return 1;
    o->pause_ms(o->context);
  }
  return 0;
}

typedef struct {
  void *context;
  int (*reset)(void *context, int release); /* GPIO108: 0 = driven low, 1 = released */
  int (*ahb)(void *context, int on); /* GCC_CAMERA_AHB_CBCR when it was off; off does nothing unless this run enabled it */
  int (*rail)(void *context, unsigned index, int on);
  int (*mclk)(void *context, int on); /* CAM_CC titan GDSC, MCLK4 RCG and branch, GPIO104 */
  int (*bus)(void *context, int on); /* CCI clocks, pads GPIO208/209 */
  int (*identify)(void *context); /* CCI1 master 1 chip-id attempts; 0 = an address answered */
} CamSeqOps;

enum { CamStepNone = 0, CamStepResetAssert = 1, CamStepAhb, CamStepRail, CamStepMclk, CamStepResetRelease, CamStepBus };
#define CAM_SEQ_LEFT_BUS 0x01u /* the CCI clocks or pads could not be switched off */
#define CAM_SEQ_LEFT_RESET 0x02u
#define CAM_SEQ_LEFT_MCLK 0x04u
#define CAM_SEQ_LEFT_AHB 0x08u
#define CAM_SEQ_LEFT_RAIL 0x10u /* << rail index */
#define CAM_SEQ_MAX_RAILS 4

typedef struct {
  int failed_step; /* CamStep*: the power-up step that stopped the sequence; 0 = the CCI bus came up */
  int failed_rc; /* what that step returned */
  unsigned failed_rail;
  int id_rc; /* identify(): 0 = an address answered, else its error; -1 when there is no identify step */
  unsigned left; /* CAM_SEQ_LEFT_* of what could not be switched off again; 0 = everything is off */
} CamSeqResult;

/* Power-up as above, then identify(). Power-down is the strict reverse of the power-up order and runs whatever
 * happened before it: every step that was attempted is switched off again, the failed one included. An off
 * call that fails sets its bit in left; the first power-up failure is failed_step. Returns failed_step. */
static inline int cam_sequence(const CamSeqOps *o, unsigned rails, CamSeqResult *r) {
  memset(r, 0, sizeof *r);
  r->id_rc = -1;
  if (!o || !o->reset || !o->ahb || !o->rail || !o->mclk || !o->bus || !rails || rails > CAM_SEQ_MAX_RAILS) return -1;
  unsigned attempted_rails = 0;
  int mclk_attempted = 0, bus_attempted = 0, rc;
  if ((rc = o->reset(o->context, 0))) { r->failed_step = CamStepResetAssert; r->failed_rc = rc; }
  if (!r->failed_step && (rc = o->ahb(o->context, 1))) { r->failed_step = CamStepAhb; r->failed_rc = rc; }
  if (!r->failed_step) {
    for (unsigned i = 0; i < rails; ++i) {
      attempted_rails |= 1u << i;
      if ((rc = o->rail(o->context, i, 1))) { r->failed_step = CamStepRail; r->failed_rc = rc; r->failed_rail = i; break; }
    }
  }
  if (!r->failed_step) { mclk_attempted = 1; if ((rc = o->mclk(o->context, 1))) { r->failed_step = CamStepMclk; r->failed_rc = rc; } }
  if (!r->failed_step && (rc = o->reset(o->context, 1))) { r->failed_step = CamStepResetRelease; r->failed_rc = rc; }
  if (!r->failed_step) { bus_attempted = 1; if ((rc = o->bus(o->context, 1))) { r->failed_step = CamStepBus; r->failed_rc = rc; } }
  if (!r->failed_step) r->id_rc = o->identify ? o->identify(o->context) : -1;
  if (bus_attempted && o->bus(o->context, 0)) r->left |= CAM_SEQ_LEFT_BUS;
  if (o->reset(o->context, 0)) r->left |= CAM_SEQ_LEFT_RESET;
  if (mclk_attempted && o->mclk(o->context, 0)) r->left |= CAM_SEQ_LEFT_MCLK;
  for (unsigned i = rails; i-- > 0;)
    if (attempted_rails & (1u << i))
      if (o->rail(o->context, i, 0)) r->left |= CAM_SEQ_LEFT_RAIL << i;
  if (o->ahb(o->context, 0)) r->left |= CAM_SEQ_LEFT_AHB;
  return r->failed_step;
}

#endif
