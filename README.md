# PongPower

Pong 的电源、ADSP 与音频：PAS1 加载签名 ADSP 固件，GENI I2C 驱动功放，MI2S 输出到双功放，另有电池/充电器与面板背光。

## 适配硬件

- SM8475 APSS：SMEM `80900000/200000`、TCSR mutex3 `1f43000`、IPCC `ed18000` / INTID261、AOSS `c300000`；Thor APSS DRV2 的 active TCS 为 0–2，sleep 为 3–4，wake 为 5–6
- LPASS ADSP：PAS1、40 MiB 预留内存、SMP2P 与 GLINK
- 音频：GENI I2C `a94000`（`qupv3_se13_i2c_active`，GPIO48/49），TFA9873 双功放地址 `0x34/0x35`，复位 GPIO1/89，WCD938x，tertiary MI2S SD1
- 电池/充电器：按 NothingOSS `qti_battery_charger.c` 的单电池属性编号解码，不写充电限值
- 背光：NT37705 Visionox OLED（1080×2412），面板 DCS `0x51` 写、`0x52` 回读，SM8475 DSI v2.6 @ `0x0ae94000`

## 仓库关系

Pong 专属实现。协议与服务结构参照 UniXNU-sheng 的 Qualcomm 实现（保留原 BSD-2-Clause-Patent 声明），板级参数来自 NothingOSS `android_kernel_msm-5.10_nothing_sm8475` 与 Pong 实机 DT。

## 说明

- `libPongPower.a` 由 `scripts/build-pong-power-native.py` 生成，由主构建 force-load；`ArmDTPlatform` 在 CPU nubs 发布后调用电源入口。
- 背光细节另见 `README.backlight.md`。固件（`adsp.mbn`）不进 Git，用 `refresh_runtime --power-firmware DIR` 或 `pong_adsp-fw=/abs/dir` 提供。

构建、接口与组件目录见 [UniXNU 组件目录](https://unixnu.com/reference/components)，板级输入与编译入口在 [UniXNU-pong](https://github.com/Chengdong-Yu/UniXNU-pong)。

## 已接入的代码

- `PongAdsp.cpp`：手机自身 signed ADSP 固件、PAS1、40 MiB 预留内存、SMP2P、GLINK、ready/fatal 通知和有界等待。
- 实际 SMEM `80900000/200000`、TCSR mutex3 `1f43000`、IPCC `ed18000` / INTID261、AOSS `c300000`。不使用 Sheng 的 SM8550 IPCC、固件或 PAS36 DTB。
- 通过 `gPhysBase/gPhysSize` 检查 DarwinBoot 实际 RAM 所有权；若覆盖 ADSP carveout，停止加载，不覆盖 XNU RAM。
- Thor 的 GPU 父电源和调制解调器共用 powerLock。每次只选取现场确认空闲的 active TCS，不确定完成的事务保留到重启。只保留启动 minima，不在 handover 时降掉共享电源投票。
- `PongBattery.cpp` / `ShengBattmgr.c`：沿用 UniXNU 协议 API，以 NothingOSS `qti_battery_charger.c` 的单电池属性编号解码；不访问 Xiaomi BOARD_GET 扩展、不写充电限值。
- `PongAudio.cpp`：`adsp_apps`、APM speaker/playback graph、TFA9873 配置、独立 SID1801 DMA 和输出环；只有真实初始化完成才发布 `PongAudio`。尚无真机播放成功记录。

## 板级音频约束

Pong 是 TFA98xx 双功放（I2C `a94000`，地址 `34/35`）及 WCD938x，不能加载 Sheng CS35L43 功放配置。实际 `pinctrl-0` 是 qupv3_se13_i2c_active，GPIO48/49、qup13 mux1、pull-up / 2mA；GPIO52/53 不属于这条总线。复位为 GPIO1/89；本机 DT 未设置 `reset-polarity`，Nothing 驱动默认高电平有效，必须 HIGH 10ms 后 LOW 10ms 释放。此前反向序列将功放一直保持在复位状态。PCM 为 tertiary MI2S SD1（本机 DT rx-lines=0x2）；SD0（tx-lines=0x1）属于反馈，不能用于播放输出。只应用本机容器中的易失性 speaker 配置，不运行校准或写工厂 MTP。仍需真机确认 LPASS 时钟、DMA 周期完成及匹配 Darwin24 的 HAL。CPU 调频/系统睡眠回调尚未接入；保留当前固件策略。

## 构建与输入

`scripts/build-pong-power-native.py` 产生 `libPongPower.a`，由主构建脚本 force-load，`ArmDTPlatform` 在 CPU nubs 已发布后调用。电池 metaclass 延后注册，避免 prelink 静态初始化顺序依赖。

`CONFIG_XNU_PONG_POWER`独立编译和启动电源/ADSP/音频。打包器只在该开关启用时添加 `pong_adsp=2`、`pong_audio=2`。HAL由 `refresh_runtime --enable-audio-hal` 或 `refresh_ui --enable-audio-hal` 安装为现代 `.driver`；工厂提供真实接口，实际端点Ready后才枚举设备。内核仅提供control/output两个内存类型和输出start/stop，不创建capture环。本机 `adsp.mbn` 通过 `refresh_runtime --power-firmware DIR` 放入 `/pong/firmware/adsp.mbn`，也可用 `pong_adsp-fw=/absolute/directory` 选择显式目录；固件不放入Git。

RPMh和APPSSMMU lease由独立 `PongPlatformResources` 提供，不再定义在无线对象内。GPU/Wi-Fi/音频共享唯一 `libPongSmmu4K.a`；SID1801使用与其他客户端相同的禁用context编程、回读和TLBSYNC顺序。公开来源及私有输入路径见 `configs/pong-native-sources.toml` 和 `local.toml.example`。详见[源码审计](https://github.com/Chengdong-Yu/UniXNU-pong/blob/main/migration/ipados18/services74-source-audit.md)；HAL加载和服务发布仍不是实际PCM发声证据。

参考：UniXNU 官方 `docs/zh/porting/power.md`；UniXNU-sheng `0e1f6e5` 的 Qualcomm 协议/服务结构（保留原 BSD-2-Clause-Patent 声明）；NothingOSS `android_kernel_msm-5.10_nothing_sm8475` `sm8475/t` 的 PAS 与电池驱动。

构建成功只说明接口完成链接；需下一轮 REC 日志确认 PAS、通道响应及真实电池服务发布，不能据此声称已经出声或硬件已可用。

services45 已实际读出 0x34/0x35 两个功放 revision=0xb73，并完成
SID1801 的 DMA 映射，尚未完成 graph。services46 合并官方 power.md
所引用的 UniXNU-sheng 552b674 的 GLINK 大 intent 保留修复；已占满的
小空闲 intent 不再挤掉 graph 命令申请的大 intent。同时内存映射命令
等待真实 MEM_MAP_DONE/handle，不能把普通 ACK 当成映射完成。HAL 继续
在 staged 目录，未据此宣称系统播放已接通。

## 许可

`LICENSE` 为 BSD-2-Clause-Patent。每个源文件的 SPDX 声明为准。


## Thor 蜂窝启动资源

PongPower 在 AP 发布 SMP2P 428 后分别读取 AP 的 STOP 和基带的 READY。NativeUfs 完成 PAS4 元数据回读后可调用 `pong_thor_mss_after_metadata` 再次取样。日志内的负状态保留所缺的分区、共享项或命名端点。

Thor 的 `rproc_ddr` 路径由 HLOS 的 ACV 和 MC0 提供，`crypto_ddr` 还经过 CE0、SN3、SN0 与 SH0。驱动从运行时 CMD DB 解析每项的地址、unit、width 和 VCD。此阶段只读取资源描述，实际带宽请求及其聚合、释放仍待接入。板级路径参照 [MiCode waipio.c](https://github.com/MiCode/Xiaomi_Kernel_OpenSource/blob/mayfly-s-oss/drivers/interconnect/qcom/waipio.c)。

## Thor v188 candidate PAS4 wait bound

`ThorPas4Kernel.inc` uses one absolute two-second deadline while waiting for a matching secure-firmware wake queue. If that deadline expires, it marks the queue failed and returns transaction error `-2004`. It does not issue RESUME, ACK, a fresh PAS_INIT_IMAGE, or AUTH_AND_RESET after this failure. Metadata, carveout ownership, and any later wake token remain retained for this boot. This prevents an unbounded second `THREAD_UNINT` sleep; it does not establish modem READY or prove the observed desktop freeze is fixed. Host tests and ARM64 compilation are recorded separately from device validation in the candidate release receipt.

## Thor v189 staged ICC admission diagnostics

`ThorModemIccAdmission.h` keeps a fixed-size, read-only inventory of the CMD DB resource descriptions, validated modem demand plans and DDR statistics. `PongPlatformResources.cpp` protects the inventory with `powerLock`, copies one snapshot before logging, and records `result=SKIP` through the existing `PongProbeRecord` API. The current board's `PongProbeRecord` shim is a no-op, so the structured console records and retained diagnostic state do not establish durable panic capture.

The inventory explicitly reports the six required BCMs, active/wake/sleep requirements, inherited baseline coverage, owner coverage, inherited voter and snapshot epoch. CMD DB describes addresses, unit, width and VCD. DDR DRV statistics and reusable TCS command slots do not provide a per-BCM, per-APSS-voter baseline or owner handoff. No new TCS/MMIO read is added. Baseline coverage, owner coverage and epoch remain zero; the inherited voter remains unverified. `authAllowed` is always false, and the PAS gate requires it as well as the existing hold flag. No operation in this diagnostic layer enables ICC admission, writes RPMh or issues AUTH_AND_RESET.

A real admission implementation still needs a documented baseline readback or explicit owner-handoff protocol covering all required resources and active/wake/sleep sets, with a consistent epoch and an inherited APSS voter identity. It must preserve every other owner's contribution and retain ownership through ambiguous completion. VCD batch/commit, acknowledgement and release lifetimes remain future work. A successful resource plan or stable diagnostic sample cannot substitute for that evidence. This source is staged separately from the immutable v188 image and release receipt; no device result is claimed.

## Thor PAS4 SMP2P

At the ICC admission gate, PongPower samples the stock MSS inbound item 435 and outbound APSS STOP item 428 through a read-only mapping. Its console record distinguishes missing entries from clear bits and reports FATAL, READY, HANDOVER, STOP_ACK and SHUTDOWN_ACK from the same inbound word. After an accepted signed PAS4 reset, the READY wait retains one mapping for up to five seconds, logs state changes, and treats a sampled FATAL as a failed boot even if READY is also set. These samples observe levels. The direct watchdog IRQ remains a separate signal.

Immediately before signed PAS4 authentication, the driver checks the current AP STOP and remote item again. It proceeds only when AP STOP is readable and clear and the inbound MSS item is still absent. A peer which becomes visible while segments are loaded retains its ownership.

### Thor v206 staged BCM sampling

At the PAS auth gate the shared power driver samples enabled sleep and wake commands from APSS DRV2 TCS3–6. It validates the observed v2.7 geometry and the six CMD DB addresses, reads commands twice under the AP power lock, and reports unstable, unsupported and duplicate entries. An unobserved resource has unknown state. This samples queued messages only. The active vote and owner admission continue to use their own inputs.

## Thor v274: the modem's file service (TFTP over QRTR)

`ThorMssServe.inc` serves, beside the SERVREG locator and rmtfs, the TFTP file service a modem has on a Linux phone
(`linux-msm/tqftpserv`; the community's pong-baseband has it too): QRTR service 4096, instance 1, port 0x4006, and one
port of its own for every transfer (0x4010 to 0x4013), let go with DEL_CLIENT when the transfer ends. v273 announced it
as a probe and refused every request; on the phone's first session the modem asked seven times (68 to 110 s) for a write
of `/readwrite/server_check.txt` with the options octet, blksize 7680, timeoutms 5000 and wsize 10.
Served: files under `/readwrite/`, kept in memory (eight files of 64 KiB at most; a plain name, no directory, nothing
that climbs out). Answered "not found" (error 1), as a Linux phone answers that has no such files: everything under
`/readonly/` (the four prefixes of tqftpserv's firmware directory), where the modem reads its configuration files (mcfg):
each request is said in the log, until the modem partition is read for them. Nothing else of the phone's storage is
reached and nothing is written to it. Blocks of 512 bytes at most (TFTP's own size: the largest packet this service had
sent on the phone's link was 416 bytes, and a block needs a receiving intent of its size on the modem's side; a larger
size asked is answered as 512), one in flight (wsize 1); what is not answered within its timeout goes again, four times; a
transfer lives thirty seconds (or its timeout and five seconds) past the last word of its client that moved it: a packet
that moves nothing does not keep it, its client's last block coming again keeps a live write at most four times, and one
that said its last word lives two timeouts more. What is queued goes with the packet that asked for it, not at the next poll: the options
of a request, each block of a read with its acknowledgement, each acknowledgement of a write with its block, a refusal's
error, a block or an acknowledgement that comes again. A reader that acknowledges the block before the last one again gets
the last block again at once. As tqftpserv does: a write begins its file again (nothing of its old content is read back),
two clients may write one file at once, and a write under the directories of the firmware is an access violation (error 2).
A client that asks for its next file from the port of a finished write is answered from another port first, and the old
transfer's port is let go after that answer.
Lines: `THOR SERVE V274: tftp announced=1 service=4096 instance=1 port=0x4006 (served: ...)`, `THOR SERVE V274: tftp
request <n>: a <read | write> of /readwrite/<name> from <node>:<port> (...)` and `... refused with error <n> (<why>)` (at
most sixteen lines), `THOR SERVE V274: t=<ms>ms tftp requests=<n> reads=<n> done=<n> writes=<n> done=<n> firmware=<n>
errors=<n> dropped=<n> ...` when anything changed, and a final line. The harness is `thor/tests/serve` of the device
repository (219 checks; 28 of the engine's changes are undone one at a time by a scratch copy of the engine in
`negatives.sh`, and each undo fails the checks it guards). Three independent readings read the engine (the second read
the kernel beside it, the third the kernel's storm rules and the engine's last revisions); their findings are the changes
above. Built and checked on the Mac only; whether the modem goes further once its check file is served is not yet known
on a phone.
