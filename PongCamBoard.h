/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* THOR CAMERA V247: board constants of the front camera (qcom,cam-sensor1 of the live Android DT,
 * thor-out/v226-intake/recovery-linux.dts). Pure data, shared by the kernel probe and the host test.
 *  - bus: CCI1 0xac16000, cci-master = 1 (dts:24932). Master 1 of CCI1 is pinctrl cci3_active (dts:24813, 4682):
 *    pads GPIO208/209, an eGPIO pair the active state claims for APPS (qcom,apps) and the suspend state hands back
 *    (qcom,remote). GPIO112/113 are master 1 of CCI0 (dts:4622), which carries cam-sensor0, not the front camera.
 *  - MCLK: cam_mclk on GPIO104 (cam_front_active_mclk, dts:5491) = cam_mclk4 (cam_sensor_mclk4_active, dts:4834),
 *    19.2 MHz (clock-rates 0x124f800, dts:24928). The label CAMIF_MCLK1 (dts:24933) is only Xiaomi's table label.
 *  - reset: GPIO108, driven low in the suspend state (cam_sensor_suspend_front, dts:5536).
 *  - rails: RPMh VRM regulators of PM8010J (letter J, dts:6714): vio ldoj3 1.8 V (dts:6873), vana ldoj5 2.8 V (dts:6909),
 *    vdig ldoj2 1.104 V (dts:6855). Only cam-sensor1 and eeprom1 reference them (dts:24918-24951).
 *  - cam_clk-supply = cam_cc_titan_top_gdsc (dts:1002-1004, register 0xadf31dc). */
#ifndef PONG_CAM_BOARD_H
#define PONG_CAM_BOARD_H
#include <stdint.h>

enum {
  CamBaseCamcc = 0x0ade0000, CamBaseGcc = 0x01000000, CamBaseTlmm = 0x0f100000,
  CamBaseCci0 = 0x0ac15000, CamBaseCci1 = 0x0ac16000,
  CamBaseCsid0 = 0x0acb7000, CamBaseCsidLite0 = 0x0acc6000, CamBaseIfeLite0 = 0x0acc6000,
  CamBaseCmdDb = 0x80860000, CamBaseSpmiCore = 0x0c400000, CamBaseSpmiObserver = 0x0c440000,
};

/* CAM_CC offsets: Linux camcc-sm8450.c (mclk4 0x15070/0x15088, cci1 0x13148/0x13160, slow AHB 0x10034, fast AHB
 * 0x10018, CAMNOC AXI 0x13194, CPAS AHB 0x13164, CAMNOC AXI branch 0x131ac, core AHB 0x131f0, titan_top 0x131dc);
 * the GDSCs also as dts:904-1004. Status bits: bit 31 of a CBCR = CLK_OFF, of a GDSCR = PWR_ON, bit 0 = SW_COLLAPSE. */
enum {
  CamCcBpsGdsc = 0xf004, CamCcIfe0Gdsc = 0x11004, CamCcIfe1Gdsc = 0x12004, CamCcIfe2Gdsc = 0x12050,
  CamCcIpe0Gdsc = 0x10078, CamCcSbiGdsc = 0x100d0, CamCcSfe0Gdsc = 0x13050, CamCcSfe1Gdsc = 0x13098,
  CamCcTitanGdsc = 0x131dc,
  CamCcSlowAhbRcg = 0x10034, CamCcFastAhbRcg = 0x10018, CamCcCamnocRcg = 0x13194,
  CamCcCci0Rcg = 0x1312c, CamCcCci0Cbcr = 0x13144, CamCcCci1Rcg = 0x13148, CamCcCci1Cbcr = 0x13160,
  CamCcCpasAhbCbcr = 0x13164, CamCcCamnocCbcr = 0x131ac, CamCcCoreAhbCbcr = 0x131f0,
  CamMclkRcg = 0x15070, CamMclkCbcr = 0x15088,
  CamGdscCount = 9,
};
#define CAM_CLK_OFF 0x80000000u
#define CAM_GDSC_PWR_ON 0x80000000u
#define CAM_GDSC_SW_COLLAPSE 1u

/* GCC camera AHB and XO branches (Linux gcc-sm8450.c probe enables both; same addresses as the zizhan probe). */
#define CAM_GCC_CAMERA_AHB_CBCR 0x136004u
#define CAM_GCC_CAMERA_XO_CBCR 0x136020u
#define CAM_GCC_CAMERA_BCR 0x136000u /* bit 0 set = the camera block is held in reset by the boot chain */
#define CAM_TLMM_WINDOW_BYTES 0xd2000u /* GPIO0..209, 0x1000 each */

enum { CamPinMclk = 104, CamPinReset = 108, CamPinScl = 208, CamPinSda = 209, CamPinCount = 4 };

/* TLMM CFG register (pinctrl-msm.c, sm8450 groups): pull [1:0] (0 none, 1 down, 2 keeper, 3 up), function [5:2],
 * drive [8:6] in 2 mA steps, output enable 9, eGPIO present 11 (read-only), eGPIO claimed for APPS 12.
 * IO register: input bit 0, output bit 1. Function numbers from pinctrl-sm8450.c: cam_mclk = 1 on gpio100..107,
 * cci_i2c = 1 on gpio110..115 and on gpio208/209, gpio = 0. */
#define CAM_PIN_CTL_MASK 0x3ffu
#define CAM_PIN_FUNC_SHIFT 2
#define CAM_PIN_DRIVE_SHIFT 6
#define CAM_PIN_OE (1u << 9)
#define CAM_PIN_EGPIO_PRESENT (1u << 11)
#define CAM_PIN_EGPIO_CLAIM (1u << 12)
#define CAM_PIN_IO_IN (1u << 0)
#define CAM_PIN_IO_OUT (1u << 1)
enum { CamFuncGpio = 0, CamFuncCamMclk = 1, CamFuncCciI2c = 1 };
enum { CamPullNone = 0, CamPullDown = 1, CamPullKeeper = 2, CamPullUp = 3 };

/* RPMh VRM registers of one LDO (Linux qcom-rpmh-regulator.c): MODE at +8, VOLTAGE in millivolts at +0, ENABLE at +4.
 * PMIC5 LDO modes: HPM 7, LPM 4. The Wi-Fi driver's supplies() uses the same three writes for its rails. */
#define CAM_VRM_VOLTAGE 0u
#define CAM_VRM_ENABLE 4u
#define CAM_VRM_MODE 8u
#define CAM_VRM_LDO_HPM 7u

typedef struct { const char *name; unsigned mv, peripheral; } CamRail;

/* PM8010J is SPMI slave 9: its temp alarm carries phandle 0x598 under qcom,pm8010@9 (dts:9982, 11114-11125).
 * LDO n is expected at peripheral 0x40 + n - 1, the layout of PM8008; the DT does not list PM8010 LDOs. The guess
 * only selects the SPMI observer channel of the physical read-back; when wrong, that read-back is unavailable. */
#define CAM_PM8010J_SLAVE 9u
#define CAM_RAIL_COUNT 3
/* Power-up order vio, vana, vdig: the generic Qualcomm Sony order and the order the zizhan probe used for its front
 * camera on this SoC. Thor's vendor sensor driver (which holds the real power-up table) is not on this Mac. */
static const CamRail kCamRails[CAM_RAIL_COUNT] = {
  {"ldoj3", 1800, 0x42}, /* vio 1.8 V */
  {"ldoj5", 2800, 0x44}, /* vana 2.8 V */
  {"ldoj2", 1104, 0x41}, /* vdig 1.104 V */
};

/* CFG word for one pin: everything outside pull/function/drive is kept from the saved word. */
static inline uint32_t cam_pin_config(uint32_t saved, unsigned function, unsigned pull, unsigned drive_ma) {
  return (saved & ~CAM_PIN_CTL_MASK) | ((drive_ma / 2) << CAM_PIN_DRIVE_SHIFT) | (function << CAM_PIN_FUNC_SHIFT) | pull;
}
/* An eGPIO-capable pad only drives for APPS once ownership is claimed (bit 12); bit 11 says whether it is one. */
static inline uint32_t cam_pin_claim_egpio(uint32_t cfg) {
  return (cfg & CAM_PIN_EGPIO_PRESENT) ? (cfg | CAM_PIN_EGPIO_CLAIM) : cfg;
}
/* SPMI PPID of a rail: slave in bits 11:8 and the peripheral's base byte in 7:0 (0x4200 -> 0x42). */
static inline uint32_t cam_rail_ppid(const CamRail *rail) { return (CAM_PM8010J_SLAVE << 8) | rail->peripheral; }

#endif
