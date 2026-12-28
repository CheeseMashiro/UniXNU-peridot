# Redmi Turbo 3 / Poco F6 (peridot)

Xiaomi Poco F6 / Redmi Turbo 3（`peridot`, SM8635）统一主线仓库，在单一 `main` 分支中合并维护
**D17AP 4 KiB**、**D17AP 16 KiB** 与 **iOS 27.0.1 `24A446` V57AP 16 KiB** 三个目标。

| 目标 | OS Profile | 页大小 | Defconfig | 状态 |
| --- | --- | --- | --- | --- |
| **V57AP 16 KiB**（主线） | `ios-27.0.1-24A446-v57ap` | 16 KiB | `configs/peridot_defconfig` | Phase 1-3A 已实机验收；Phase 3B 待测 |
| D17AP 16 KiB（历史） | `ios-27.0.1-24A446` | 16 KiB | `configs/peridot_d17ap_16k_defconfig` | 冻结基线 |
| D17AP 4 KiB（备份） | `ios-27.0.1-24A446` | 4 KiB | `configs/peridot_d17ap_4k_defconfig` | 冻结备份 |

## 已实机验收里程碑（V57AP 16 KiB）

- **Phase 1-2H（`172011-959`）**：8/8 核原生 16 KiB（`curTG0=16K curTG1=16K`）、`vm_fault.c` `f75` text-fixups 生效（`tf_parsed=14`、`SpringBoard` 0 崩溃）、原生 120Hz DFPS、Metal `36/36`、Wi-Fi 正常上网。
- **Phase 3A（`181037-812`）**：51 项干净 NGPU（`f530` Metal + 原生 16 KiB `PeridotAudio.driver`）、扬声器与键盘按键音正常、设置正常打开。
- **Phase 3B（待测）**：`kits/peridot/PeridotBaseband.cpp` 支持运行时识别 `mav25`/`mav21` 并包含 `F429` 后 `SIGTERM` 唤醒早到 `CommCenter`。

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

- [`UniXNU/UniXNU`](https://github.com/UniXNU/UniXNU) — 核心构建驱动、CLI、配置 Profile、补丁框架与双语文档站。
- [`UniXNU/UniXNU-sm8550-common`](https://github.com/UniXNU/UniXNU-sm8550-common) — 共享 SM8550/SM8635 SoC 配置、DTSI 与 XNU 补丁。
- [`UniXNU/UniXNU-fuxi`](https://github.com/UniXNU/UniXNU-fuxi)（`95e69e4`）— iOS 27.0.1（`24A446`, V57AP）原生 16 KiB 参考移植（ADT 约束、`text_fixups`、`mav25` 基带属性、CI 工作流及 `pre-push-check.py` 结构）。
- [`UniXNU/XnuPrelink`](https://github.com/UniXNU/XnuPrelink)（`0ac4483`）— kernelcache fileset 预链接工具及 V57AP/D17AP 符号 fixtures。
- `components.toml` 引用的 UniXNU 组件仓库：
  [`AdrenoFirmware`](https://github.com/UniXNU/AdrenoFirmware)、
  [`AdrenoMetal`](https://github.com/UniXNU/AdrenoMetal) / `NativeMetal`、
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

### Peridot 社区与驱动参考

- [`hoshikv/UniXNU-peridot`](https://github.com/hoshikv/UniXNU-peridot)（`110dfa9`）— 初始 `peridot` 4 KiB 适配基线。
- [`wzy114514sb/UniXNU-peridot`](https://github.com/wzy114514sb/UniXNU-peridot) 与 [`kvfsrl/UniXNU-peridot`](https://github.com/kvfsrl/UniXNU-peridot) — 社区 `peridot` 板级参考。
- [`Allenwdk/NativeAdreno`](https://github.com/Allenwdk/NativeAdreno) — `components.toml` 引用的 Adreno 内核驱动参考。
- [`ONLYA/corecrypto-2023`](https://github.com/ONLYA/corecrypto-2023) — `feeds.toml` 引用的内核 corecrypto 参考。

### UEFI 与 Apple 开源参考

- [`Project-Silicium/Mu-Silicium`](https://github.com/Project-Silicium/Mu-Silicium)（`30cadfb`）— `peridot` UEFI 平台固件基线。
- [`microsoft/mu_basecore`](https://github.com/microsoft/mu_basecore) — `feeds.toml` 引用的 EDK2 / Project Mu 核心。
- Apple OSS Distributions（`apple-oss-distributions`）：
  [`xnu`](https://github.com/apple-oss-distributions/xnu)、
  [`libplatform`](https://github.com/apple-oss-distributions/libplatform)、
  [`libdispatch`](https://github.com/apple-oss-distributions/libdispatch)、
  [`AvailabilityVersions`](https://github.com/apple-oss-distributions/AvailabilityVersions)、
  [`libpthread`](https://github.com/apple-oss-distributions/libpthread)、
  [`IOStorageFamily`](https://github.com/apple-oss-distributions/IOStorageFamily)、
  [`IOHIDFamily`](https://github.com/apple-oss-distributions/IOHIDFamily)。
