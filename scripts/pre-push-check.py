#!/usr/bin/env python3
"""Pre-push verification gate for UniXNU-peridot-unified."""
import argparse
import py_compile
import re
import shutil
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REQUIRED_DEFCONFIGS = {
    'peridot_defconfig': ('CONFIG_XNU_ARM64_16K_PAGES=y', 'A2237493-68A2-454A-BC51-E8F295BE13DF'),
    'peridot_d17ap_16k_defconfig': ('CONFIG_XNU_ARM64_16K_PAGES=y', 'B08D232D-F181-419C-A87D-CE38D6352193'),
    'peridot_d17ap_4k_defconfig': ('CONFIG_XNU_ARM64_16K_PAGES=n', 'B08D232D-F181-419C-A87D-CE38D6352193'),
}
BAD_SUFFIXES = ('.img', '.macho', '.dmg', '.ipsw', '.ngpu', '.bundle', '.raw', '.signed', '.stripped', '.efi', '.tar.gz', '.gz', '.zip', '.o', '.a', '.so', '.dylib', '.dtb')
BINARY_MAGICS = (
    (b'\xcf\xfa\xed\xfe', 'Mach-O 64 LE'),
    (b'\xfe\xed\xfa\xcf', 'Mach-O 64 BE'),
    (b'\xca\xfe\xba\xbe', 'Mach-O Fat'),
    (b'\x7fELF', 'ELF binary'),
    (b'MZ', 'PE/EFI binary'),
    (b'ANDROID!', 'Android bootimg'),
    (b'NGPUADD2', 'NGPU addon'),
    (b'VROOTB01', 'VerifiedRoot bundle'),
    (b'\xd0\x0d\xfe\xed', 'FDT/DTB binary'),
    (b'\x3a\xff\x26\xed', 'Android sparse img'),
    (b'!<arch>\n', 'ar static library'),
    (b'\x1f\x8b', 'gzip archive'),
    (b'PK\x03\x04', 'ZIP archive'),
)
BAK_RE = re.compile(r'\.f\d+[a-z]*bak$|\.bak\d*$|\.prevbak$')
BUILD_F_RE = re.compile(r'^build_f\d+.*\.py$')


class CheckFailure(RuntimeError):
    pass


def step(title):
    print(f'\n==> {title}')


def run_cmd(cmd, cwd=None):
    r = subprocess.run([str(c) for c in cmd], cwd=cwd, text=True, capture_output=True)
    if r.returncode != 0:
        raise CheckFailure(f'Command failed ({r.returncode}): {" ".join(map(str, cmd))}\n{(r.stdout + r.stderr)[-2500:]}')
    return r.stdout


def check_configs():
    step('1. Configs, OS profiles, boot-args budget & defconfig matrix')
    board = tomllib.loads((ROOT / 'board.toml').read_text(encoding='utf-8'))
    tomllib.loads((ROOT / 'feeds.toml').read_text(encoding='utf-8'))
    tomllib.loads((ROOT / 'components.toml').read_text(encoding='utf-8'))
    for prof in ('ios-27.0.1-24A446', 'ios-27.0.1-24A446-v57ap'):
        p = ROOT / 'profiles/os' / prof / 'profile.toml'
        if not p.is_file():
            raise CheckFailure(f'Missing OS profile: {p}')
        tomllib.loads(p.read_text(encoding='utf-8'))

    if board.get('board', {}).get('os_profile') != 'ios-27.0.1-24A446-v57ap':
        raise CheckFailure('board.toml default os_profile must be ios-27.0.1-24A446-v57ap')
    if board.get('arch', {}).get('page_size') != 16384:
        raise CheckFailure('board.toml [arch].page_size must be 16384')
    if board.get('package', {}).get('boot_partition_bytes') != 100663296:
        raise CheckFailure('board.toml [package].boot_partition_bytes must be 100663296 (96 MiB)')

    kargs = board.get('payload', {}).get('kernel_args', [])
    cmdline = ' '.join(kargs)
    if len(cmdline) >= 1000:
        raise CheckFailure(f'board.toml kernel_args too long: {len(cmdline)} B (limit < 1000)')
    for req in ('peridot-island-top=0', 'peridot-corner-r=0', 'sheng-vsync=120', 'peridot-panel-hz=120', 'peridot-audio=1', 'peridot-bt-hal=1', 'bt-transport-override=7', 'bt-transport-override=6', 'vm_compression_limit=163840'):
        if req not in kargs:
            raise CheckFailure(f'board.toml kernel_args missing {req}')
    if kargs.index('bt-transport-override=7') >= kargs.index('bt-transport-override=6'):
        raise CheckFailure('board.toml kernel_args must place bt-transport-override=7 before bt-transport-override=6')
    for banned in ('bt_pcie_srs=1', 'debug=0x14e'):
        if banned in kargs:
            raise CheckFailure(f'board.toml kernel_args should not contain {banned}')

    fx_re = re.compile(r'^[A-Za-z0-9._-]+,[0-9a-fA-F]+,[0-9a-fA-F]{8},[0-9a-fA-F]{8}$')
    for fx in board.get('payload', {}).get('text_fixups', []):
        if not fx_re.fullmatch(fx):
            raise CheckFailure(f'Malformed text_fixup: {fx!r}')

    for name, (pg_line, uuid) in REQUIRED_DEFCONFIGS.items():
        dp = ROOT / 'configs' / name
        if not dp.is_file():
            raise CheckFailure(f'Missing defconfig: {dp}')
        txt = dp.read_text(encoding='utf-8')
        if pg_line not in txt:
            raise CheckFailure(f'{name} missing {pg_line}')
        if uuid not in txt:
            raise CheckFailure(f'{name} missing UUID {uuid}')

    print(f'  OK: board.toml (kernel_args={len(cmdline)}/1000 B, text_fixups={len(board["payload"]["text_fixups"])}), 2 OS profiles, 3 defconfigs')


def check_patches():
    step('2. XNU patch series syntax validation')
    series_files = [
        (ROOT / 'patches/xnu/series', None),
        (ROOT / 'profiles/os/ios-27.0.1-24A446/patches/xnu/series', ROOT / 'profiles/arch/arm64e'),
        (ROOT / 'profiles/os/ios-27.0.1-24A446-v57ap/patches/xnu/series', ROOT / 'profiles/arch/arm64e'),
    ]
    total = 0
    for sp, arch_root in series_files:
        for ln in sp.read_text(encoding='utf-8').splitlines():
            e = ln.strip()
            if not e or e.startswith('#'):
                continue
            p = ((arch_root / e[5:]) if (arch_root and e.startswith('arch:')) else (sp.parent / e)).resolve()
            if not p.is_file():
                raise CheckFailure(f'Missing patch in {sp}: {e} -> {p}')
            run_cmd(['git', 'apply', '--stat', p], cwd=ROOT)
            total += 1
    print(f'  OK: validated {total} patch entries across device and OS series')


def check_scripts():
    step('3. Python/Bash syntax & package.sh dry-run matrix')
    py_targets = [
        ROOT / 'scripts/pre-push-check.py',
        ROOT / 'scripts/build-fileset-release-reference.py',
        *sorted((ROOT / 'scripts/unixnu').glob('*.py')),
    ]
    for p in py_targets:
        py_compile.compile(str(p), doraise=True)
    run_cmd(['bash', '-n', ROOT / 'scripts/package.sh'], cwd=ROOT)
    for os_p, pg, expect in [
        ('ios-27.0.1-24A446-v57ap', '16k', 'peridot_defconfig'),
        ('ios-27.0.1-24A446', '16k', 'peridot_d17ap_16k_defconfig'),
        ('ios-27.0.1-24A446', '4k', 'peridot_d17ap_4k_defconfig'),
    ]:
        out = run_cmd(['bash', ROOT / 'scripts/package.sh', '--os', os_p, '--page-size', pg, '--dry-run'], cwd=ROOT)
        if f'defconfig:     {expect}' not in out:
            raise CheckFailure(f'Unexpected dry-run output for {os_p}/{pg}:\n{out}')
    print(f'  OK: {len(py_targets)} Python files, package.sh syntax, and 3-target dry-run matrix passed')


def check_dts(sm8550_dir=None):
    step('4. Device tree compilation (dts/peridot.dts)')
    if not shutil.which('dtc'):
        print('  SKIP: dtc not installed')
        return
    inc_candidates = [sm8550_dir] if sm8550_dir else [
        ROOT / 'socs/sm8550/dts',
        ROOT / 'out/feeds/UniXNU-sm8550-common-1aa39214/dts',
        Path('/root/UniXNU-peridot-v57ap/out/feeds/UniXNU-sm8550-common-1aa39214/dts'),
    ]
    inc = next((Path(c) for c in inc_candidates if c and (Path(c) / 'sm8550.dtsi').is_file()), None)
    if not inc:
        print('  SKIP: sm8550.dtsi not found locally')
        return
    with tempfile.TemporaryDirectory(prefix='peridot-dtb-') as td:
        run_cmd(['dtc', '-@', '-I', 'dts', '-O', 'dtb', '-i', inc, '-o', Path(td) / 'peridot.dtb', ROOT / 'dts/peridot.dts'])
    print(f'  OK: dts/peridot.dts compiled cleanly with {inc}')


def check_hygiene():
    step('5. Repository hygiene (no bak/build_f/blobs/compiled binaries, LF endings)')
    bad_bak, bad_bf, bad_blob, bad_magic, bad_cr, bad_git = [], [], [], [], [], []
    for p in ROOT.rglob('*'):
        rel = p.relative_to(ROOT)
        if '.git' in rel.parts:
            continue
        if p.name == '.git':
            bad_git.append(str(rel))
            continue
        if not p.is_file():
            continue
        if rel.parts[0] in ('out', '.cache'):
            continue
        if BAK_RE.search(p.name):
            bad_bak.append(str(rel))
        if BUILD_F_RE.match(p.name):
            bad_bf.append(str(rel))
        low_name = p.name.lower()
        if any(low_name.endswith(s) for s in BAD_SUFFIXES):
            bad_blob.append(str(rel))
        with open(p, 'rb') as fh:
            head = fh.read(16)
        for magic, label in BINARY_MAGICS:
            if head.startswith(magic):
                bad_magic.append(f'{rel} ({label})')
                break
        if p.suffix in ('.py', '.sh') and b'\r' in p.read_bytes():
            bad_cr.append(str(rel))
    if any((bad_bak, bad_bf, bad_blob, bad_magic, bad_cr, bad_git)):
        raise CheckFailure(
            f'Hygiene issues: bak={bad_bak[:5]} build_f={bad_bf[:5]} blobs={bad_blob[:5]} '
            f'magic={bad_magic[:5]} crlf={bad_cr[:5]} nested_git={bad_git[:5]}'
        )
    print('  OK: zero bak files, zero build_f*.py, zero images/archives/compiled binaries (magic-checked), zero nested .git, pure LF .py/.sh')


def check_porting_record():
    step('6. Porting record validation')
    pr = ROOT / 'scripts/porting-record.py'
    if pr.is_file():
        run_cmd([sys.executable, pr, 'check', '--device', ROOT], cwd=ROOT)
        print('  OK: porting.toml validated cleanly by scripts/porting-record.py')
    else:
        tomllib.loads((ROOT / 'porting.toml').read_text(encoding='utf-8'))
        print('  OK: porting.toml TOML parsed cleanly')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sm8550-dts', type=Path, default=None)
    args = parser.parse_args()
    check_configs()
    check_patches()
    check_scripts()
    check_dts(args.sm8550_dts)
    check_hygiene()
    check_porting_record()
    print('\nALL PRE-PUSH CHECKS PASSED')


if __name__ == '__main__':
    try:
        main()
    except CheckFailure as exc:
        sys.exit(f'\nPRE-PUSH CHECK FAILED:\n{exc}')
