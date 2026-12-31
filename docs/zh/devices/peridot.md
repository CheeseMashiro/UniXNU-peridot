# Redmi Turbo 3 / Poco F6 (peridot)

Xiaomi Poco F6 / Redmi Turbo 3（`peridot`, SM8635）统一主线仓库，在单一 `main` 分支中合并维护
**D17AP 4 KiB**、**D17AP 16 KiB** 与 **iOS 27.0.1 `24A446` V57AP 16 KiB** 三个目标。

| 目标 | OS Profile | 页大小 | Defconfig | 状态 |
| --- | --- | --- | --- | --- |
| **V57AP 16 KiB**（主线） | `ios-27.0.1-24A446-v57ap` | 16 KiB | `configs/peridot_defconfig` | Phase 1-3C-16 已实机验收 |
| D17AP 16 KiB（历史） | `ios-27.0.1-24A446` | 16 KiB | `configs/peridot_d17ap_16k_defconfig` | 冻结基线 |
| D17AP 4 KiB（备份） | `ios-27.0.1-24A446` | 4 KiB | `configs/peridot_d17ap_4k_defconfig` | 冻结备份 |

## 已实机验收里程碑（V57AP 16 KiB）

- **Phase 1-2H（`172011-959`）**：8/8 核原生 16 KiB（`curTG0=16K curTG1=16K`）、`vm_fault.c` `f75` text-fixups 生效（`tf_parsed=14`、`SpringBoard` 0 崩溃）、原生 120Hz DFPS、Metal `36/36`、Wi-Fi 正常上网。
- **Phase 3A（`181037-812`）**：51 项干净 NGPU（`f530` Metal + 原生 16 KiB `PeridotAudio.driver`）、扬声器与键盘按键音正常、设置正常打开。
- **Phase 3B–3C-6（`20261229-075838-065`）**：中国电信 `460-11` 蜂窝数据上网正常且消除开机弹窗、SM8635 `__ARM_AMP__=1` + `armcpu-edge=1` 异构调度与守护进程风暴收敛（稳态 `soc=39.8°C`、`-794 mW`）、GPU IRQ 竞态修复（`tmo=0`）+ 3 缓冲 `DPU_DB` 异步退帧 + 持久化 `/private/var/ngpu/air-cache`、`PeridotIris` `HFI_CMD_DRAIN` IDR 重播（Safari H.264 网页视频起播无闪灰）、以及 `Cryptex1,AppOS` 注入修复“设置 → APP → Safari 浏览器”白屏并启用 Safari 120Hz。
- **Phase 3C-7–3C-13**：桌面小组件与 Wi-Fi 取消扫描提速、`air-cache` `01777`、原生 Type-0 `bluetoothd` 与 AirPods Pro 3 音频/空间音频/头部追踪（`20261229-200456-447`）、完整 10 GiB 物理内存（`sane=9994..10030 MiB`）。
- **Phase 3C-14–3C-15（`20261230-231803-318`、`20261230-233606-349`）**：4K H.264/HEVC 8/10-bit 与 4K60 VP9 真硬解（`PLL0 1656 MHz`、`hw=2774`、`fsr=0/0`、`piqca +60.0/+37.0/+129.0 ms`）、512 帧外放缓冲（`HALS_Overload=0`）、`Metal 36/36 / VP9 HW / AV1 -`；92.26 MiB 固化镜像预刷 `fastboot boot`、刷入 `boot_a`、滑动关机与冷启动均已验收 PASS（2026-12-31）。
- **Phase 3C-16 Build #6（`20261231-090226-211`、`090557-227`、`090727-187`、`112600-583`）**：AV1（`av01`）8/10-bit 4K VPU30 硬解（`kHfiBufHostCbNonSecurePixel=0x2000`、`OP_POINT=0`、`DRAP_CONFIG=0`、`persist=0x1c7800`、`initComvCap` `15/16` 实现 `reusedInt=1`）及 `kits/peridot/tools/PeridotVideoFixEarly.c` 仅链接 `libSystem` 的 `VTCopyAV1DecoderCapabilitiesDictionary` 尾跳 hook；YouTube 1080p/1440p/4K AV1 与 VP9 流畅（`VP9 1440p 1055/1055`、`AV1 1080p 339/339`、`AV1 720p`、`IRIS-f393 stg=10 err=0 fsr=0/0 hw=1878`、`HALS_Overload=0`、`AMFI_reject=0`；UniXNU Bench 显示 `AV1 SW` 已证实为上游 `detector.js` `av01.0.08M.08` 请求 60fps Bug）。92.26 MiB `p3c16` 固化镜像预刷 FULL（`ADDON f=-1 wr=0`、`PROBE16K 8/8`、`MEM sane=10030MiB`、`DO_IO frames=512`）、首次开机、AV1 播放、滑动关机与无 USB 冷启动均已通过。
- **待完成项**：无 USB 冷启动偶发 UEFI 菜单前跑码复位观察（前 2 次复位、第 3 次成功，`Image.gz-dtb` 与 3C-15 逐字节一致）、可选专项抓包（10-bit AV1 与 `3840x2160` AV1 `UC open OK`）、旋转半屏过渡帧与 LIVE `GPU_IRQ tmo`。

## 标准工作流

```bash
python3 scripts/pre-push-check.py
scripts/package.sh --os ios-27.0.1-24A446-v57ap --page-size 16k --dry-run
scripts/package.sh --os ios-27.0.1-24A446 --page-size 16k --dry-run
scripts/package.sh --os ios-27.0.1-24A446 --page-size 4k --dry-run
```

## 上游仓库与引用致谢

本仓库在开发与整合过程中参考并引用了以下上游开源仓库。仓库本身不包含任何 Apple 或厂商私有固件以及本地编译/预编译二进制文件。

### UniXNU 核心、SoC 与参考移植

- [`UniXNU/UniXNU`](https://github.com/UniXNU/UniXNU) — 核心构建驱动、CLI、配置 Profile、补丁框架、porting-record CI 与双语文档站。
- [`UniXNU/UniXNU-sm8550-common`](https://github.com/UniXNU/UniXNU-sm8550-common)（`a9f45dc`）— 共享 SM8550/SM8635 SoC 配置、DTSI 与 XNU 补丁。
- [`UniXNU/UniXNU-fuxi`](https://github.com/UniXNU/UniXNU-fuxi)（`95e69e4`、`fuxi-window-memory-excluded-ranges.patch`）— iOS 27.0.1（`24A446`, V57AP）原生 16 KiB 参考移植（ADT 约束、`text_fixups`、`mav25` 基带属性、全量内存排除范围、CI 工作流及 `pre-push-check.py` 结构）。
- [`UniXNU/XnuPrelink`](https://github.com/UniXNU/XnuPrelink)（`0ac4483`）— kernelcache fileset 预链接工具及 V57AP/D17AP 符号 fixtures。
- [`UniXNU/NativeMetal`](https://github.com/UniXNU/NativeMetal)（`2ff51c4`，PR #138/#144/#145/#153/#155）— 外部 Adreno 7xx Metal 用户态驱动与 VideoToolbox/XR10 适配基线（Phase 3C-14..3C-16，仓外构建）。
- [`UniXNU/DarwinBoot`](https://github.com/UniXNU/DarwinBoot) — UEFI Darwin payload 引导器（Phase 3C-12 同步上游高端全量物理内存支持）。
- [`UniXNU/QcaBluetooth`](https://github.com/UniXNU/QcaBluetooth) — 高通 Type-0 蓝牙用户态传输层（`QcaBTType0.dylib`，Phase 3C-11..3C-13，仓外构建）。
- `components.toml` 引用的 UniXNU 组件仓库：
  [`AdrenoFirmware`](https://github.com/UniXNU/AdrenoFirmware)、
  [`AdrenoMetal`](https://github.com/UniXNU/AdrenoMetal)、
  [`AdrenoPM4`](https://github.com/UniXNU/AdrenoPM4)、
  [`AirNir`](https://github.com/UniXNU/AirNir)、
  [`AppleKeyStoreState`](https://github.com/UniXNU/AppleKeyStoreState)、
  [`ArmCpu`](https://github.com/UniXNU/ArmCpu)、
  [`ArmDTPlatform`](https://github.com/UniXNU/ArmDTPlatform)、
  [`ArmSmmu4K`](https://github.com/UniXNU/ArmSmmu4K)、
  [`ArmVirtPlatform`](https://github.com/UniXNU/ArmVirtPlatform)、
  [`Ath12kWifi`](https://github.com/UniXNU/Ath12kWifi)、
  [`DarwinBoot`](https://github.com/UniXNU/DarwinBoot)、
  [`GopFramebuffer`](https://github.com/UniXNU/GopFramebuffer)、
  [`QcomGeniSpi`](https://github.com/UniXNU/QcomGeniSpi)、
  [`RamBlock`](https://github.com/UniXNU/RamBlock)、
  [`ShengHidInput`](https://github.com/UniXNU/ShengHidInput)、
  [`ShengNovatekTouch`](https://github.com/UniXNU/ShengNovatekTouch)、
  [`ShengPreflight`](https://github.com/UniXNU/ShengPreflight)、
  [`ShengUfs`](https://github.com/UniXNU/ShengUfs)、
  [`SoftwareAES`](https://github.com/UniXNU/SoftwareAES)、
  [`VerifiedRoot`](https://github.com/UniXNU/VerifiedRoot)、
  [`VirtioMmioBlock`](https://github.com/UniXNU/VirtioMmioBlock)、
  [`VirtioMmioConsole`](https://github.com/UniXNU/VirtioMmioConsole)。

### Peridot 社区、GPU 编译器与验证工具参考

- [`hoshikv/UniXNU-peridot`](https://github.com/hoshikv/UniXNU-peridot)（`110dfa9`）— 初始 `peridot` 4 KiB 适配基线。
- [`wzy114514sb/UniXNU-peridot`](https://github.com/wzy114514sb/UniXNU-peridot) 与 [`kvfsrl/UniXNU-peridot`](https://github.com/kvfsrl/UniXNU-peridot) — 社区 `peridot` 板级参考。
- [`Allenwdk/NativeAdreno`](https://github.com/Allenwdk/NativeAdreno) — `components.toml` 引用的 Adreno 内核驱动参考。
- [`ONLYA/corecrypto-2023`](https://github.com/ONLYA/corecrypto-2023)（`11fba65`）— `feeds.toml` 引用的内核 corecrypto 参考。
- [`mesa/mesa`](https://gitlab.freedesktop.org/mesa/mesa) — Mesa3D / Freedreno（`ir3`、`nir`、`freedreno`）着色器编译库（仓外构建 Adreno 735 `NativeMetal` 时链接）。
- [`PiPiGaui/UniXNU-Bench`](https://github.com/PiPiGaui/UniXNU-Bench) — Phase 3C-14..3C-16 实机使用的 Metal 36/36 与视频硬解检测基准。

### UEFI 与 Apple 开源参考

- [`Project-Silicium/Mu-Silicium`](https://github.com/Project-Silicium/Mu-Silicium)（`30cadfb`）— `peridot` UEFI 平台固件基线。
- [`microsoft/mu_basecore`](https://github.com/microsoft/mu_basecore)（`release/202608`，`cfb9372`）— `feeds.toml` 引用的 EDK2 / Project Mu 核心。
- Apple OSS Distributions（`apple-oss-distributions`，固定版本见 `feeds.toml`）：
  [`xnu`](https://github.com/apple-oss-distributions/xnu)（`xnu-10063.141.1` / `d8b8029`）、
  [`libplatform`](https://github.com/apple-oss-distributions/libplatform)（`375.120.2`）、
  [`libdispatch`](https://github.com/apple-oss-distributions/libdispatch)（`1542.100.32`）、
  [`AvailabilityVersions`](https://github.com/apple-oss-distributions/AvailabilityVersions)（`157.2`）、
  [`libpthread`](https://github.com/apple-oss-distributions/libpthread)（`539.100.4`）、
  [`IOStorageFamily`](https://github.com/apple-oss-distributions/IOStorageFamily)（`337.100.1`）、
  [`IOHIDFamily`](https://github.com/apple-oss-distributions/IOHIDFamily)。
