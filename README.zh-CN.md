# UniXNU-peridot

面向 **Xiaomi Poco F6 / Redmi Turbo 3（`peridot`, SM8635）** 的自包含统一 UniXNU 仓库。
本仓库依据 UniXNU 官方仓库规范（`https://unixnu.com/zh/contributing/repository`）整理，
在单一 `main` 分支上统一维护 **4 KiB（D17AP）**、**16 KiB（D17AP）** 与 **iOS 27.0.1 `24A446`（V57AP, 16 KiB）** 三个目标。

English documentation: [README.md](README.md).

官方适配记录：[porting.toml](porting.toml)（[UniXNU 官方适配记录规范](https://unixnu.com/porting/records)）。

## 目标矩阵（单一 `main` 分支）

| 目标 | OS Profile (`--os`) | 页大小 (`--page-size`) | Defconfig | 定位与状态 |
| --- | --- | --- | --- | --- |
| **V57AP 16 KiB** | `ios-27.0.1-24A446-v57ap` | `16k` | `configs/peridot_defconfig` | 默认主线 — Phase 1–3C-16 已实机验收（iPhone 17 donor、AMP Edge、120Hz DFPS、电信蜂窝、Type-0 蓝牙与空间音频、完整 10 GiB 内存、4K60 H.264/HEVC/VP9 与 AV1 8/10-bit 硬解、512 帧外放缓冲；92.26 MiB `p3c16` `boot_a` 预刷 PASS、已刷入并完成冷启动验收） |
| D17AP 16 KiB | `ios-27.0.1-24A446` | `16k` | `configs/peridot_d17ap_16k_defconfig` | 历史 16 KiB 目标（iPhone 13 donor、`mav21`） |
| D17AP 4 KiB | `ios-27.0.1-24A446` | `4k` | `configs/peridot_d17ap_4k_defconfig` | 历史 4 KiB 备份目标（iPhone 13 donor、`mav21`） |

## 仓库目录结构

```text
UniXNU-peridot/
  AGENTS.md                 # 智能体/维护者规范与红线
  README.md / README.zh-CN.md
  board.toml                # Schema v2 板级配置（默认 V57AP 16 KiB）
  porting.toml              # 子系统适配状态与证据记录
  components.toml           # 组件目录
  devices.toml              # 设备清单
  feeds.toml                # 外部固定源码源（XNU、SM8550 SoC 等）
  local.toml.example        # 本机路径模板（复制为被忽略的 local.toml）
  proprietary-files.txt     # 外部私有输入声明（不入库）
  unixnu                    # UniXNU 官方构建 CLI
  configs/                  # 三目标 defconfig 矩阵 + GPU defconfig
  dts/peridot.dts           # 板级设备树
  profiles/arch/            # arm64 / arm64e 架构配置与补丁
  profiles/os/              # ios-27.0.1-24A446 与 ios-27.0.1-24A446-v57ap 配置
  drivers/                  # 驱动源码
  kits/                     # 库与工具（含 kits/peridot）
  package/                  # UEFI package 集成
  patches/xnu/              # 有序 XNU 补丁栈（含 f225-f528、16K 开关、V57AP 修复）
  scripts/unixnu/           # UniXNU CLI 核心模块
  scripts/package.sh        # 统一多目标标准打包入口
  scripts/pre-push-check.py # 本地提交前门禁检查
  firmware/                 # 固件清单目录（不含私有二进制）
  evidence/                 # 精简实机验收里程碑记录
  docs/                     # 双语 VitePress 文档（EN + ZH）
  .github/workflows/        # CI 校验工作流
```

## 标准开发与构建流程

1. **配置本机输入**（严禁提交 `local.toml`）：
   ```bash
   cp local.toml.example local.toml
   # 按本机路径编辑 uefi / ipsw 等字段
   ```
2. **运行提交前校验门禁**：
   ```bash
   python3 scripts/pre-push-check.py
   ```
3. **通过官方入口 `scripts/package.sh` 查看或构建任意目标**：
   ```bash
   # 默认主线：V57AP 16 KiB
   scripts/package.sh --dry-run
   scripts/package.sh --uefi /path/to/Mu-Silicium

   # 历史 D17AP 16 KiB
   scripts/package.sh --os ios-27.0.1-24A446 --page-size 16k --dry-run

   # 历史 D17AP 4 KiB
   scripts/package.sh --os ios-27.0.1-24A446 --page-size 4k --dry-run
   ```
4. **提交规范**：使用 `feat(<area>)`、`fix(<area>)`、`docs`、`build(<area>)`、`chore` 前缀。

## 关键统一改动、实机状态与红线

- **XNU 补丁固化**：所有内核改动均抽离为有序补丁并通过 V57AP（88/88）与 D17AP（86/86）全新克隆 round-trip 验证：
  - `patches/xnu/peridot-f225-f528-bringup.patch`（`f225-f528` 基线增量）
  - `patches/xnu/peridot-arm64-16k-pages.patch`（受 `CONFIG_XNU_ARM64_16K_PAGES` 控制的 4K/16K 双模切换）
  - `patches/xnu/peridot-v57ap-vm-fault-text-fixup.patch`（Phase 2H `f75` `cs_text_fixup_page()` 修复）
  - `patches/xnu/peridot-v57ap-shared-region-8g.patch`（仅挂入 V57AP OS profile，D17AP 保持 6 GiB）
  - `patches/xnu/peridot-phase3c-vfs-vmm-amp-edge.patch`（Phase 3C APFS `VNOP_CREATE` 数据保护类模拟、`Preferences` `vmm-hide` 以及保留 4K/16K 宏的 `__ARM_AMP__=1` Edge 异构调度支持）
  - `patches/xnu/fuxi-window-memory-excluded-ranges.patch`（Phase 3C-12 完整 10 GiB 物理内存与排除范围，源自 `UniXNU-fuxi`）
  - `patches/xnu/peridot-phase3c9-3c15-kern-exec-overlays.patch`（Phase 3C-9..3C-15 共享 `air-cache` `01777`、`QcaBTType0` 运行时叠加挂载与 `WebKit.GPU` 早期注入叠加挂载）
- **AMP 异构调度、显示流畅度与温控收敛**：`dts/peridot.dts` 标注 A520（`E`）/ A720+X4（`P`）簇并启用 `armcpu-edge=1`；修复 GPU IRQ 睡眠丢唤醒竞态（`tmo=0`）、启用 3 缓冲 `DPU_DB` 异步提前退帧与温控封顶 450ms 三簇+L3 触控提频；保留 `aonsensed` 并收敛崩溃守护进程后，`wifid` 日志风暴从 `115,076` 行降至 `782` 行，稳态温度 `soc=39.8°C`（`-794 mW`）。
- **蜂窝数据（双模兼容）**：`PeridotBaseband.cpp` 在保留 `V57AP`（`mav25`）/ `D17AP`（`mav21`）运行时切换与 `(__DATA, __data) == 0 B` 的同时，合入 `F429` `AppleBaseband` 原子延迟注册、`earlyCcPid`/`earlyAbmPid` `SIGTERM` 唤醒、`__ARM_AMP__` 条件线程偏移与 `PeridotMpss` `agxOp>=2` ICCID 缓存判定；实机已验证中国电信 `460-11` 蜂窝上网且开机无“蜂窝网络问题”弹窗。
- **Iris 硬解起播与 `Cryptex1,AppOS` Safari 120Hz**：`PeridotIris.cpp` 将 `flushSfrAndDebug` 移出中断上下文并在 `HFI_CMD_DRAIN` 后注入缓存的 Annex-B IDR 帧（消除 Safari H.264 网页视频起播闪灰）；声明 `Cryptex1,AppOS`（`043-69297-793.dmg`）与 `Cryptex1,AppTrustCache` 校验摘要，修复“设置 → APP → Safari 浏览器”白屏并实机启用 Safari 120Hz。
- **Phase 3C-7..3C-16 已实机验收**：小组件（放开 `siriactionsd`）与 Wi-Fi 取消扫描提速、共享 `air-cache`/`pso-v1` `01777`、原生 V57AP Type-0 `bluetoothd` + AirPods Pro 3 空间音频/头部追踪、完整 10 GiB 内存（`sane=9994..10030 MiB`）、4K H.264/HEVC 8/10-bit 与 4K60 VP9 真硬解（`PLL0 1656 MHz`、`hw=2774`、`fsr=0/0`）、BuiltIn Speaker 512 帧缓冲（外放 0 `HALS_OverloadMessage`），以及 Phase 3C-16 AV1（`av01`）8/10-bit 4K VPU30 硬解（`PeridotIris.cpp` `kHfiBufHostCbNonSecurePixel=0x2000`、`OP_POINT=0`、`DRAP_CONFIG=0`、`persist=0x1c7800`、`reusedInt=1`、`kits/peridot/tools/PeridotVideoFixEarly.c` 仅链接 `libSystem` 的 `VTCopyAV1DecoderCapabilitiesDictionary` 早期 hook，配合外部 `NativeMetal` `peridot-a735` 分支 `PeridotVideoFix.mm` AV1 外壳）。
- **待完成项（未完成）**：滑动关机后无 USB 冷启动偶发 UEFI 菜单前跑码复位观察（前 2 次复位、第 3 次成功，`Image.gz-dtb` 与 3C-15 逐字节一致）、可选专项抓包（10-bit AV1 与 `3840x2160` AV1 `UC open OK`）、屏幕旋转过渡半屏帧、LIVE 长跑 `GPU_IRQ tmo` 排查。
- **硬件、安全与零二进制红线**：`boot_a`/`boot_b` 分区上限 `96.00 MiB`（`100663296 B`），严禁刷写超限镜像；严禁弱化 MACF/Sandbox/AMFI 策略；仓库严禁包含任何本地编译产物或预编译二进制文件。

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
