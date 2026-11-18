# PongPower

Pong 的电源、ADSP 与音频：PAS1 加载签名 ADSP 固件，GENI I2C 驱动功放，MI2S 输出到双功放，另有电池/充电器与面板背光。

## 适配硬件

- SM8475 APSS：SMEM `80900000/200000`、TCSR mutex3 `1f43000`、IPCC `ed18000` / INTID261、AOSS `c300000`；APSS DRV2 用 active TCS4（GPU 独占 TCS3）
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
- 电源请求与 WLAN 共用 APSS active TCS4 的 IOLock；GPU 的 active TCS3 保持独立。只保留启动 minima，不在 handover 时降掉共享电源投票。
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

## Thor 的 PAS4 会话

Thor 收到本次 AOP modem 加载回执和 CX、MSS、XO 的资源回执后，在独立线程检查原厂 MPSS 保留区、签名元数据与当前 STOP/READY。驱动注册 SCM 的上升沿 SPI 930（GIC INTID 962），通过标准 PAS 接口提交 INIT_IMAGE 和 MEM_SETUP。两个调用均由安全固件接受后才会将 stock 镜像的校验段和 BSS 写入保留区。日志保留原始 SMC 与服务返回值，并报告写入和清零的字节数。

WAITQ 中断仅调度读取工作；共享 SCM 锁在等中断和 EBUSY 退避前释放。迟到的唤醒可继续原来的令牌。本次冷启动由一个工作线程持有签名元数据和保留区，加载失败也保留该会话。后续执行 AUTH_AND_RESET 仍需补齐运行时资源与主机 RMTFS 服务。

## 许可

`LICENSE` 为 BSD-2-Clause-Patent。每个源文件的 SPDX 声明为准。


## Thor 蜂窝启动资源

PongPower 在 AP 发布 SMP2P 428 后分别读取 AP 的 STOP 和基带的 READY。NativeUfs 完成 PAS4 元数据回读后可调用 `pong_thor_mss_after_metadata` 再次取样。日志内的负状态保留所缺的分区、共享项或命名端点。

Thor 的 `rproc_ddr` 路径由 HLOS 的 ACV 和 MC0 提供，`crypto_ddr` 还经过 CE0、SN3、SN0 与 SH0。驱动从运行时 CMD DB 解析每项的地址、unit、width 和 VCD。PongPower 按原厂 PAS 请求的平均 0、峰值 UINT_MAX，用板上 BCM 参数生成 HLOS 的两组带宽命令。按 VCD 分组，每组末尾设置提交位。APSS 继承的各资源基线尚未交接，因此这些调制解调器需求只用于核对命令。板级路径参照 [MiCode waipio.c](https://github.com/MiCode/Xiaomi_Kernel_OpenSource/blob/mayfly-s-oss/drivers/interconnect/qcom/waipio.c)。

PAS4 元数据阶段，PongPower 通过已建立的 AOSS 通道请求 AOP 更新原厂 DDR 投票表。收到清空邮箱的回执后，校验共享表布局并两次读取其 18 个 DRV 统计项。它们反映各 DRV 的 DDR 状态，软件仍须另外取得每项 HLOS BCM 当前投票，才能可靠地申请共享资源并在释放时保留外部持有者。

Thor 的签名元数据和 AP/MSS 通道预检均完成后，若本机 428 的 STOP 为 0 且远端 435 尚未发布，驱动通过同一 AOSS 邮箱发一次原厂 Cape 的 64 字节 modem `load_state=on` 请求。日志区分发布、AOP 清空邮箱和超时。未消费的请求仍由 AOP 持有；收到回执后保留本次启动的加载请求，后续由基带启动流程接管。本阶段并不执行 PAS4 认证。握手、DDR 和 modem 请求共用同一事务锁。若其他构建启用了独立 ADSP 邮箱所有者，Thor 发送路径自动退出。

AOP 消费 modem 上电请求后，Thor 在共享 TCS4 的锁内为 CX、MSS 和 XO 保留本次启动所需的最低票。先用 CMD DB 核验三条 ARC 地址和实际等级；存在同一 APSS 所有者的已确认票时保留较高值，遇到未知基线时只允许请求该表的最高有效档。提交失败保留已确认的最低票，等待同一启动者接管。日志的 prior_ack、write_attempt、satisfied 掩码按 CX/MSS/XO 从低位排列；modem_min 保留本机三项需求，cx/mss/xo 列出包含继承票的有效档位。GPU 与 WLAN 目前以无客户端标识的同一接口保留包括启动固件在内的共享父域最高档，因此单个较低请求没有解除这份继承票的所有权。BCM 带宽和 PAS4 认证分别验收。
