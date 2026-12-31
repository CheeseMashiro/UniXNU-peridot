# UniXNU-peridot

Self-contained UniXNU repository for **Xiaomi Poco F6 / Redmi Turbo 3 (`peridot`, SM8635)**,
unifying the **4 KiB (D17AP)**, **16 KiB (D17AP)**, and **iOS 27.0.1 `24A446` (V57AP, 16 KiB)**
ports onto a single `main` branch using the official UniXNU repository layout.

中文文档请见 [README.zh-CN.md](README.zh-CN.md)。

Official porting record: [porting.toml](porting.toml) ([UniXNU porting records guide](https://unixnu.com/porting/records)).

## Target Matrix

| Target | OS Profile (`--os`) | Page Size (`--page-size`) | Defconfig | Role |
| --- | --- | --- | --- | --- |
| **V57AP 16 KiB** | `ios-27.0.1-24A446-v57ap` | `16k` | `configs/peridot_defconfig` | Default mainline — Phase 1–3C-16 hardware verified (iPhone 17 donor, AMP Edge, 120 Hz DFPS, `mav25` cellular, Type-0 BT/spatial audio, full 10 GiB RAM, 4K60 H.264/HEVC/VP9 & AV1 8/10-bit HW decode, 512-frame speaker; 92.26 MiB `p3c16` `boot_a` pre-flash PASS, flashed & cold-boot verified) |
| D17AP 16 KiB | `ios-27.0.1-24A446` | `16k` | `configs/peridot_d17ap_16k_defconfig` | Legacy 16 KiB target (iPhone 13 donor, `mav21`) |
| D17AP 4 KiB | `ios-27.0.1-24A446` | `4k` | `configs/peridot_d17ap_4k_defconfig` | Legacy 4 KiB backup target (iPhone 13 donor, `mav21`) |

## Repository Layout

```text
UniXNU-peridot/
  AGENTS.md                 # Agent & maintainer invariants
  README.md / README.zh-CN.md
  board.toml                # Schema v2 board config (default: V57AP 16 KiB)
  porting.toml              # Structured subsystem status & evidence links
  components.toml           # Component catalog
  devices.toml              # Device registry
  feeds.toml                # External pinned source feeds (XNU, SM8550 SoC, etc.)
  local.toml.example        # Local machine paths template (copy to gitignored local.toml)
  proprietary-files.txt     # Declarative list of external Apple/vendor inputs (not committed)
  unixnu                    # Official UniXNU build CLI
  configs/                  # Target defconfig matrix (V57AP 16K, D17AP 16K, D17AP 4K, GPU)
  dts/peridot.dts           # Board device tree source
  profiles/arch/            # arm64 / arm64e base profiles & patches
  profiles/os/              # ios-27.0.1-24A446 & ios-27.0.1-24A446-v57ap profiles
  drivers/                  # In-tree kernel/UEFI driver sources
  kits/                     # In-tree libraries/tools including kits/peridot
  package/                  # UEFI package integration
  patches/xnu/              # Ordered XNU patch series (including f225-f528, 16K toggle, V57AP fixes)
  scripts/unixnu/           # Core UniXNU CLI modules
  scripts/package.sh        # Unified multi-target packaging entrypoint
  scripts/pre-push-check.py # Local pre-push validation gate
  firmware/                 # Firmware manifest placeholders (no proprietary blobs)
  evidence/                 # Concise hardware verification milestone records
  docs/                     # Bilingual VitePress documentation (EN + ZH)
  .github/workflows/        # CI validation workflows
```

## Standard Development & Build Workflow

1. **Configure local inputs** (never commit `local.toml`):
   ```bash
   cp local.toml.example local.toml
   # Edit local.toml to point to your Mu-Silicium checkout and optional IPSW path
   ```
2. **Validate configs, patch series, and hygiene**:
   ```bash
   python3 scripts/pre-push-check.py
   ```
3. **Inspect or build any target via `scripts/package.sh`**:
   ```bash
   # Default mainline: V57AP 16 KiB
   scripts/package.sh --dry-run
   scripts/package.sh --uefi /path/to/Mu-Silicium

   # Legacy D17AP 16 KiB
   scripts/package.sh --os ios-27.0.1-24A446 --page-size 16k --dry-run

   # Legacy D17AP 4 KiB
   scripts/package.sh --os ios-27.0.1-24A446 --page-size 4k --dry-run
   ```
4. **Commit conventions**: Use `feat(<area>)`, `fix(<area>)`, `docs`, `build(<area>)`, `chore`.

## Unified Source Changes & Verified Status (V57AP 16 KiB)

- **XNU patches**: Ordered clean patches under `patches/xnu/` (`peridot-f225-f528-bringup.patch`, `peridot-arm64-16k-pages.patch` toggling 4K/16K via `CONFIG_XNU_ARM64_16K_PAGES`, `peridot-v57ap-vm-fault-text-fixup.patch`, `peridot-v57ap-shared-region-8g.patch` for V57AP only, and `peridot-phase3c-vfs-vmm-amp-edge.patch` for APFS `VNOP_CREATE` dataprotect class emulation, `Preferences` `vmm-hide`, and `__ARM_AMP__=1` Edge clutch scheduling).
- **AMP Edge, Display & GPU Smoothness**: `dts/peridot.dts` classifies A520 (`E`) and A720/X4 (`P`) clusters under `armcpu-edge=1`; `NativeAdrenoPublish.cpp` + `PeridotGpuProbe.cpp` close the GPU IRQ sleep wakeup race (`tmo=0`) with thermal-capped 450 ms 3-cluster+L3 touch boost; `NativeLegacyDisplay.cpp` enables 3-buffer `DPU_DB` async early-retire at 120 Hz (`soc=39.8°C`, `-794 mW` idle).
- **Cellular (`PeridotBaseband.cpp`, `PeridotMpss.cpp`)**: Preserves runtime `V57AP` (`mav25`) / `D17AP` (`mav21`) selection and `(__DATA, __data) == 0 B`, adds deferred atomic `F429` `AppleBaseband` registration + `earlyCcPid`/`earlyAbmPid` `SIGTERM` nudges + conditional `__ARM_AMP__` thread offsets, and verifies China Telecom `460-11` mobile data with zero boot alert banners.
- **Iris Hardware Video & `Cryptex1,AppOS` Safari**: `PeridotIris.cpp` defers `flushSfrAndDebug` out of ISR and reseeds cached Annex-B IDR frames across `HFI_CMD_DRAIN` (eliminating Safari H.264 startup grey flash); `profile.toml` & `proprietary-files.txt` declare `Cryptex1,AppOS` (`043-69297-793.dmg`) + `Cryptex1,AppTrustCache` pins so `Settings -> Apps -> Safari` and Safari 120 Hz work cleanly.
- **Phase 3C-7..3C-16 highlights**: Widgets (`siriactionsd` enabled) & Wi-Fi scan cancel, shared `air-cache`/`pso-v1` `01777`, V57AP native Type-0 `bluetoothd` + AirPods Pro 3 spatial audio (`BTAudioHALPlugin.driver` overlay), full 10 GiB RAM (`fuxi-window-memory-excluded-ranges.patch` + `vm_compression_limit=163840`), 4K H.264/HEVC 8/10-bit & 4K60 VP9 HW decode (`PeridotIris.cpp` 1656 MHz PLL0 + external `UniXNU/NativeMetal` `2ff51c4`), 512-frame BuiltIn Speaker buffer (0 `HALS_OverloadMessage`), and Phase 3C-16 AV1 (`av01`) 8/10-bit 4K VPU30 HW decode (`PeridotIris.cpp` `kHfiBufHostCbNonSecurePixel=0x2000`, `OP_POINT=0`, `DRAP_CONFIG=0`, `persist=0x1c7800`, `reusedInt=1`, `kits/peridot/tools/PeridotVideoFixEarly.c` libSystem-only `VTCopyAV1DecoderCapabilitiesDictionary` hook, plus external `NativeMetal` `peridot-a735` `PeridotVideoFix.mm` AV1 shell).
- **Open items (not yet complete)**: Intermittent pre-UEFI-menu boot-log reset observation on unplugged cold boot after slide-to-power-off (2 retries then 3rd boot OK; `Image.gz-dtb` byte-identical to Phase 3C-15), optional 10-bit AV1 & `3840x2160` AV1 `UC open OK` dedicated capture, screen rotation half-frame transition, and long-running LIVE `GPU_IRQ tmo` investigation.
- **Zero-binary policy**: Zero locally compiled objects, Mach-O/ELF/PE executables, archives, disk images, `build_f*.py` scripts, `*.f*bak` backups, or proprietary Apple/vendor blobs are stored in Git.

## Upstream Repositories & Acknowledgments

This repository builds upon and references the following upstream open-source repositories. No proprietary Apple or vendor firmware blobs or locally compiled binaries are redistributed here.

### UniXNU Core, SoC & Reference Ports

- [`UniXNU/UniXNU`](https://github.com/UniXNU/UniXNU) — Core build driver, CLI, profiles, patch framework, porting-record CI, and bilingual documentation site.
- [`UniXNU/UniXNU-sm8550-common`](https://github.com/UniXNU/UniXNU-sm8550-common) (`a9f45dc`) — Shared SM8550/SM8635 SoC configuration, DTSI, and XNU patches.
- [`UniXNU/UniXNU-fuxi`](https://github.com/UniXNU/UniXNU-fuxi) (`95e69e4`, `fuxi-window-memory-excluded-ranges.patch`) — iOS 27.0.1 (`24A446`, V57AP) native 16 KiB reference port (ADT contract, `text_fixups`, `mav25` baseband properties, full-RAM excluded ranges, CI workflows, and `pre-push-check.py` structure).
- [`UniXNU/XnuPrelink`](https://github.com/UniXNU/XnuPrelink) (`0ac4483`) — Kernelcache fileset prelink tool and V57AP/D17AP symbol fixtures.
- [`UniXNU/NativeMetal`](https://github.com/UniXNU/NativeMetal) (`2ff51c4`, PR #138/#144/#145/#153/#155) — External Adreno 7xx Metal userland driver and VideoToolbox/XR10 bring-up base (Phase 3C-14..3C-16, built out-of-tree).
- [`UniXNU/DarwinBoot`](https://github.com/UniXNU/DarwinBoot) — UEFI Darwin payload loader (upstream high-bank full-RAM support integrated in Phase 3C-12).
- [`UniXNU/QcaBluetooth`](https://github.com/UniXNU/QcaBluetooth) — Qualcomm Type-0 Bluetooth userland transport (`QcaBTType0.dylib`, Phase 3C-11..3C-13, built out-of-tree).
- UniXNU component repositories referenced in `components.toml`:
  [`AdrenoFirmware`](https://github.com/UniXNU/AdrenoFirmware),
  [`AdrenoMetal`](https://github.com/UniXNU/AdrenoMetal),
  [`AdrenoPM4`](https://github.com/UniXNU/AdrenoPM4),
  [`AirNir`](https://github.com/UniXNU/AirNir),
  [`AppleKeyStoreState`](https://github.com/UniXNU/AppleKeyStoreState),
  [`ArmCpu`](https://github.com/UniXNU/ArmCpu),
  [`ArmDTPlatform`](https://github.com/UniXNU/ArmDTPlatform),
  [`ArmSmmu4K`](https://github.com/UniXNU/ArmSmmu4K),
  [`ArmVirtPlatform`](https://github.com/UniXNU/ArmVirtPlatform),
  [`Ath12kWifi`](https://github.com/UniXNU/Ath12kWifi),
  [`DarwinBoot`](https://github.com/UniXNU/DarwinBoot),
  [`GopFramebuffer`](https://github.com/UniXNU/GopFramebuffer),
  [`QcomGeniSpi`](https://github.com/UniXNU/QcomGeniSpi),
  [`RamBlock`](https://github.com/UniXNU/RamBlock),
  [`ShengHidInput`](https://github.com/UniXNU/ShengHidInput),
  [`ShengNovatekTouch`](https://github.com/UniXNU/ShengNovatekTouch),
  [`ShengPreflight`](https://github.com/UniXNU/ShengPreflight),
  [`ShengUfs`](https://github.com/UniXNU/ShengUfs),
  [`SoftwareAES`](https://github.com/UniXNU/SoftwareAES),
  [`VerifiedRoot`](https://github.com/UniXNU/VerifiedRoot),
  [`VirtioMmioBlock`](https://github.com/UniXNU/VirtioMmioBlock),
  [`VirtioMmioConsole`](https://github.com/UniXNU/VirtioMmioConsole).

### Peridot Community, GPU Compiler & Verification References

- [`hoshikv/UniXNU-peridot`](https://github.com/hoshikv/UniXNU-peridot) (`110dfa9`) — Initial `peridot` 4 KiB bring-up base.
- [`wzy114514sb/UniXNU-peridot`](https://github.com/wzy114514sb/UniXNU-peridot) & [`kvfsrl/UniXNU-peridot`](https://github.com/kvfsrl/UniXNU-peridot) — Community `peridot` board references.
- [`Allenwdk/NativeAdreno`](https://github.com/Allenwdk/NativeAdreno) — Adreno kernel driver reference in `components.toml`.
- [`ONLYA/corecrypto-2023`](https://github.com/ONLYA/corecrypto-2023) (`11fba65`) — Kernel corecrypto reference in `feeds.toml`.
- [`mesa/mesa`](https://gitlab.freedesktop.org/mesa/mesa) — Mesa3D / Freedreno (`ir3`, `nir`, `freedreno`) shader compiler libraries linked out-of-tree when building `NativeMetal` for Adreno 735.
- [`PiPiGaui/UniXNU-Bench`](https://github.com/PiPiGaui/UniXNU-Bench) — Metal 36/36 & hardware video codec runtime verification benchmark used across Phase 3C-14..3C-16.

### UEFI & Apple Open Source References

- [`Project-Silicium/Mu-Silicium`](https://github.com/Project-Silicium/Mu-Silicium) (`30cadfb`) — UEFI platform firmware base for `peridot`.
- [`microsoft/mu_basecore`](https://github.com/microsoft/mu_basecore) (`release/202608`, `cfb9372`) — EDK2 / Project Mu core in `feeds.toml`.
- Apple OSS Distributions (`apple-oss-distributions`, pinned in `feeds.toml`):
  [`xnu`](https://github.com/apple-oss-distributions/xnu) (`xnu-10063.141.1` / `d8b8029`),
  [`libplatform`](https://github.com/apple-oss-distributions/libplatform) (`375.120.2`),
  [`libdispatch`](https://github.com/apple-oss-distributions/libdispatch) (`1542.100.32`),
  [`AvailabilityVersions`](https://github.com/apple-oss-distributions/AvailabilityVersions) (`157.2`),
  [`libpthread`](https://github.com/apple-oss-distributions/libpthread) (`539.100.4`),
  [`IOStorageFamily`](https://github.com/apple-oss-distributions/IOStorageFamily) (`337.100.1`),
  [`IOHIDFamily`](https://github.com/apple-oss-distributions/IOHIDFamily).
