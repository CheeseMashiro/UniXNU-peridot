# UniXNU-peridot Agent Guide

Self-contained UniXNU repository for Xiaomi Poco F6 / Redmi Turbo 3 (`peridot`, SM8635),
consolidating all three local targets onto a single `main` branch following the official
UniXNU repository layout (`https://unixnu.com/zh/contributing/repository`).

## Read first

| Task | Required reading |
| --- | --- |
| Repo layout & conventions | [Repository layout](https://unixnu.com/zh/contributing/repository), [Device repository](https://unixnu.com/zh/porting/device-repository) |
| Targets & build workflow | [README.md](README.md), [README.zh-CN.md](README.zh-CN.md), `board.toml`, `configs/` |
| Kernel & patches | `patches/xnu/series`, `profiles/os/*/patches/xnu/series`, `scripts/build-fileset-release-reference.py` |
| Verification & records | `porting.toml`, [Porting records](https://unixnu.com/porting/records), `scripts/pre-push-check.py`, `scripts/package.sh`, `evidence/` |

## Target matrix (single `main` branch)

| Target | `--os` | `--page-size` | Defconfig | Status |
| --- | --- | --- | --- | --- |
| **V57AP 16 KiB** (default mainline) | `ios-27.0.1-24A446-v57ap` | `16k` | `configs/peridot_defconfig` | Phase 1-3C-16 hardware verified (BT/spatial audio, full 10 GiB RAM, 4K60 H.264/HEVC/VP9 & AV1 8/10-bit HW decode, 512-frame speaker; 92.26 MiB `p3c16` `boot_a` image pre-flash PASS, flashed & cold-boot verified) |
| D17AP 16 KiB (legacy) | `ios-27.0.1-24A446` | `16k` | `configs/peridot_d17ap_16k_defconfig` | Frozen baseline (read-only ref repo) |
| D17AP 4 KiB (backup) | `ios-27.0.1-24A446` | `4k` | `configs/peridot_d17ap_4k_defconfig` | Frozen backup (read-only ref repo) |

## Architecture invariants & red lines

1. **96 MiB `boot_a`/`boot_b` limit**: `board.toml [package].boot_partition_bytes = 100663296`. Never flash any image `> 96.00 MiB` (larger bring-up images are `fastboot boot` only).
2. **Security policies**: Never bypass or weaken MACF / Sandbox / AMFI / System Policy.
3. **ABI & `__DATA,__data` gate**: `PeridotBaseband.o` and `SNS/FRPC/BMGR/BB/CN/MPSS/IPA/AUD` must keep `(__DATA, __data) == 0 B`; `PeridotUsbSerial.o <= 8 B`. Do not change `class NativeLegacyDisplay` layout/vtable or add non-zero initialized statics.
4. **No in-tree XNU hand-edits**: All kernel modifications must live as ordered patches under `patches/xnu/` or `profiles/os/*/patches/xnu/`. Never commit `*.f*bak`, `build_f*.py`, or private Apple/vendor blobs.
5. **Pre-push gate**: Always run `python3 scripts/pre-push-check.py` before committing/pushing.
6. **Commit prefixes**: Follow official UniXNU scopes: `feat(<area>)`, `fix(<area>)`, `docs`, `build(<area>)`, `chore`.
