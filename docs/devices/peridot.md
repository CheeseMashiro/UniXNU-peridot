# Redmi Turbo 3 / Poco F6 (peridot)

Xiaomi Poco F6 / Redmi Turbo 3 (`peridot`, SM8635) unified repository combining the
**D17AP 4 KiB**, **D17AP 16 KiB**, and **iOS 27.0.1 `24A446` V57AP 16 KiB** targets
on a single `main` branch.

| Target | OS Profile | Page Size | Defconfig | Status |
| --- | --- | --- | --- | --- |
| **V57AP 16 KiB** (mainline) | `ios-27.0.1-24A446-v57ap` | 16 KiB | `configs/peridot_defconfig` | Phase 1-3C-16 hardware verified |
| D17AP 16 KiB (legacy) | `ios-27.0.1-24A446` | 16 KiB | `configs/peridot_d17ap_16k_defconfig` | Frozen baseline |
| D17AP 4 KiB (backup) | `ios-27.0.1-24A446` | 4 KiB | `configs/peridot_d17ap_4k_defconfig` | Frozen backup |

## Verified Hardware Milestones (V57AP 16 KiB)

- **Phase 1-2H (`172011-959`)**: 8/8 cores native 16 KiB (`curTG0=16K curTG1=16K`), `vm_fault.c` `f75` text-fixups active (`tf_parsed=14`, `SpringBoard` crashes=0), native 120 Hz DFPS, Metal `36/36`, Wi-Fi working.
- **Phase 3A (`181037-812`)**: Clean 51-entry NGPU (`f530` Metal + native 16 KiB `PeridotAudio.driver`), speaker and keyboard click audio working, Settings opens cleanly.
- **Phase 3B–3C-6 (`20261229-075838-065`)**: China Telecom `460-11` cellular data online (boot alert resolved), SM8635 `__ARM_AMP__=1` + `armcpu-edge=1` Edge scheduling (`soc=39.8°C`, `-794 mW`), GPU IRQ race fix (`tmo=0`) + 3-buffer `DPU_DB` async early-retire + persistent `/private/var/ngpu/air-cache`, `PeridotIris` IDR reseed (clean Safari H.264 video startup without grey flash), and `Cryptex1,AppOS` staging (`Settings -> Apps -> Safari` & Safari 120 Hz enabled).
- **Phase 3C-7–3C-13**: Widgets (`sig=5`) & Wi-Fi scan cancel, `air-cache` `01777`, native V57AP Type-0 `bluetoothd` + AirPods Pro 3 audio/spatial audio/head tracking (`20261229-200456-447`), full 10 GiB physical RAM (`sane=9994..10030 MiB`), and 92.26 MiB `boot_a` image workflow.
- **Phase 3C-14–3C-15 (`20261230-231803-318`, `20261230-233606-349`)**: 4K H.264/HEVC 8/10-bit & 4K60 VP9 HW decode (`PLL0 1656 MHz`, `IRIS-f393 stg=10 err=0 fsr=0/0 hw=2774`), locked A/V sync (`piqca +60.0/+37.0/+129.0 ms`), 512-frame BuiltIn Speaker buffer (`HALS_Overload=0`), `Metal 36/36 / VP9 HW / AV1 -`; 92.26 MiB `boot_a` passed pre-flash `fastboot boot`, flash, slide-to-power-off, and cold-boot confirmation (2026-12-31).
- **Phase 3C-16 Build #6 (`20261231-090226-211`, `090557-227`, `090727-187`, `112600-583`)**: AV1 (`av01`) 8/10-bit 4K VPU30 HW decode (`kHfiBufHostCbNonSecurePixel=0x2000`, `OP_POINT=0`, `DRAP_CONFIG=0`, `persist=0x1c7800`, `initComvCap` `15/16` -> `reusedInt=1`) plus `kits/peridot/tools/PeridotVideoFixEarly.c` libSystem-only `VTCopyAV1DecoderCapabilitiesDictionary` tail-branch hook. YouTube 1080p/1440p/4K AV1 & VP9 smooth (`VP9 1440p 1055/1055`, `AV1 1080p 339/339`, `AV1 720p`, `IRIS-f393 stg=10 err=0 fsr=0/0 hw=1878`, `HALS_Overload=0`, `AMFI_reject=0`; UniXNU Bench `AV1 SW` confirmed as upstream `detector.js` `av01.0.08M.08` @ 60 fps bug). Addon-free 92.26 MiB `p3c16` `boot_a` image passed pre-flash FULL (`ADDON f=-1 wr=0`, `PROBE16K 8/8`, `MEM sane=10030MiB`, `DO_IO frames=512`), first boot, AV1 playback, slide-to-power-off, and unplugged cold boot.
- **Open items**: Cold-boot intermittent pre-UEFI-menu boot-log reset observation (2 retries then 3rd boot OK; `Image.gz-dtb` byte-identical to 3C-15), optional 10-bit AV1 & `3840x2160` AV1 `UC open OK` dedicated capture, rotation half-frame transition, and LIVE `GPU_IRQ tmo`.

## Workflow

```bash
python3 scripts/pre-push-check.py
scripts/package.sh --os ios-27.0.1-24A446-v57ap --page-size 16k --dry-run
scripts/package.sh --os ios-27.0.1-24A446 --page-size 16k --dry-run
scripts/package.sh --os ios-27.0.1-24A446 --page-size 4k --dry-run
```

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
