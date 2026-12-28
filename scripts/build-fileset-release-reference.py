#!/usr/bin/env python3
"""Build a symbol-bearing RELEASE comparison kernel in an isolated output tree."""
import json
import os
import platform
import re
import shutil
import hashlib
import argparse
import fnmatch
from pathlib import Path
import subprocess

repo = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--tree', required=True, type=Path, help='prepared XNU build tree of the OS profile')
parser.add_argument('--lto', action='store_true', help='enable the RELEASE default link-time optimization')
options = parser.parse_args()
mode = 'lto' if options.lto else 'snapshot'
root = options.tree.resolve()
output = root / 'build/xnu/fileset-reference'
final = output / 'mach.release.bcm2837.unstripped.noctf'
board_stamp = output/'board-archives.stamp'
board_identity = '|'.join(
    f'{path.name}:{hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else "absent"}'
    for path in (root/'build/peridot-touch/libPeridotTouch.a',
                 root/'build/native-legacy-display/libNativeLegacyDisplay.late.a',
                 root/'build/adreno740-release/libAdreno740.release.a',
                 root/'build/peridot-usb/libPeridotUsb.a',
                 root/'build/peridot-wpss/libPeridotWpss.a',
                 root/'build/peridot-wpss/libPeridotAth11k.a'))
if final.is_file() and board_stamp.is_file() and board_stamp.read_text().strip() == board_identity:
    # An earlier run of this step left the comparison kernel in place.
    print(f'reference present: {final}')
    raise SystemExit(0)
if final.is_file():
    print('relinking the comparison kernel: the board archives changed')
    for stale in output.glob('mach.release.bcm2837*'):
        stale.unlink()
output.mkdir(parents=True, exist_ok=True)
is_d17 = os.environ.get('UNIXNU_OS_PROFILE', 'ios-27.0.1-24A446-v57ap') == 'ios-27.0.1-24A446'
data_uuid = os.environ.get('XNU_OWNER_DATA_VOLUME_UUID', '2A5E9027-D9E1-40F9-983C-41BD3F1994F5')
cache_uuid = os.environ.get('XNU_OWNER_CACHE_VOLUME_UUID', '0EC65A97-A5B0-45BA-9D60-8BBDF79A8A66' if is_d17 else '1FF48D03-2062-45C0-BBAE-8E5634756B19')
root_uuid = os.environ.get('XNU_OWNER_ROOT_VOLUME_UUID', 'B08D232D-F181-419C-A87D-CE38D6352193' if is_d17 else 'A2237493-68A2-454A-BC51-E8F295BE13DF')
(output/'owner-volume.h').write_text(
    f'#define XNU_OWNER_DATA_VOLUME_UUID "{data_uuid}"' + chr(10) +
    f'#define XNU_OWNER_CACHE_VOLUME_UUID "{cache_uuid}"' + chr(10) +
    f'#define XNU_OWNER_ROOT_VOLUME_UUID "{root_uuid}"' + chr(10))

source = output / 'source'
if not source.exists():
    shutil.copytree(root/'.cache/xnu-work', source, symlinks=True,
                    ignore=shutil.ignore_patterns('.git'))
    # The shared tree currently has this observation hook at file scope. The
    # reference build disables observation hooks; repair only its private copy.
    sleh = source / 'osfmk/arm64/sleh.c'
    text = sleh.read_text()
    misplaced = '\n\tboot_progress_user_breakpoint(state, esr);\n#if __has_feature(ptrauth_calls)'
    if misplaced in text:
        sleh.write_text(text.replace(misplaced, '\n#if __has_feature(ptrauth_calls)', 1))
    manifest = {str(p.relative_to(source)): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in source.rglob('*') if p.is_file()}
    (output/'source-sha256.json').write_text(json.dumps(manifest,indent=2)+'\n')
sdk = root / '.cache/fakeroot'
archives = [root/'build/corecrypto-2023/libcorecrypto_kernel_noasm-namespaced.a']
forced = [root/f'build/{folder}/{name}' for folder,name in (
    ('libpthread-kernel','libpthread_kernel.a'),('armdt-platform','libArmDTPlatform.a'),('armcpu','libArmCpu.a'))]
source_storage = root/'build/sheng-source-storage/libShengSourceStorage.a'
if source_storage.is_file():
    archives.append(source_storage)
    forced.append(source_storage)
# Board archives whose bring-up hooks bsd_init calls (weak_import); the 09:11 kernel carried these.
board_archives = [p for p in (root/'build/peridot-touch/libPeridotTouch.a',
                              root/'build/native-legacy-display/libNativeLegacyDisplay.late.a',
                              root/'build/adreno740-release/libAdreno740.release.a',
                              root/'build/peridot-usb/libPeridotUsb.a',
                              root/'build/peridot-wpss/libPeridotWpss.a',
                              root/'build/peridot-wpss/libPeridotAth11k.a') if p.is_file()]
assert all(p.is_file() for p in archives+forced)
ios_version = os.environ.get('UNIXNU_IOS_VERSION', '26.0')
jobs = os.environ.get('JOBS', '8')
env = dict(os.environ, KERNEL_SDKROOT=str(sdk),
           XNU_AVAILABILITY_PL=str(sdk/'usr/local/libexec/availability.pl'))
arm64_16k = 1 if os.environ.get('XNU_ARM64_16K_PAGES', '1' if os.environ.get('UNIXNU_PAGE_SIZE', '16384') == '16384' else '0') in ('1', 'y', 'true', 'True') else 0
flags = f'-Wno-reserved-identifier -Wno-pre-c11-compat -Wno-missing-designated-field-initializers -Wno-suggest-override -Wno-unnecessary-virtual-specifier -Wno-suggest-destructor-override -Wno-ms-bitfield-padding -DXNU_NATIVE_PAN=1 -DXNU_SOURCE_CORECRYPTO14=1 -DXNU_BOOT_PROGRESS=0 -DXNU_ARM64_16K_PAGES={arm64_16k} -march=armv8.5-a -D__ARM_ARCH_8_2__=1 -D__ARM_ARCH_8_3__=1 -D__ARM_ARCH_8_4__=1 -D__ARM_ARCH_8_5__=1 -fsanitize-minimal-runtime -fsanitize=signed-integer-overflow'
args = ['make','-C',str(source),'build',f'SDKROOT={sdk}',
    'ARCH_CONFIGS=ARM64','MACHINE_CONFIGS=BCM2837','KERNEL_CONFIGS=RELEASE',
    'ARCH_STRING_FOR_CURRENT_MACHINE_CONFIG=arm64e','LARGE_MEMORY_DEFINE=-UARM_LARGE_MEMORY',
    'ARM64_LINK_ADDR=0xfffffff007004000','ARM64_PLKSEG_ADDR=0xfffffff004004000',
    f'DEPLOYMENT_TARGET_FLAGS=-miphoneos-version-min={ios_version} -DXNU_TARGET_OS_IOS',
    f'DEPLOYMENT_LINKER_FLAGS=-Wl,-ios_version_min,{ios_version}',
    f'RC_DARWIN_KERNEL_VERSION={os.environ.get("UNIXNU_XNU_DARWIN", "25.5.0")}',
    f'RC_ProjectSourceVersion={os.environ.get("UNIXNU_XNU_VERSION", "12377.121.6")}',
    f'BUILD_LTO={int(options.lto)}','BOUND_CHECKS=0','BUILD_WERROR=0',f'MAKEJOBS=-j{jobs}',
    'XNU_KERNEL_CHAINED_FIXUPS=1',
    f'LDFLAGS_KERNEL_LTO=-miphoneos-version-min={ios_version} -Wl,-mllvm,-inline-threshold=100',
    f'CFLAGS_EXTRA={flags}',
    'copyio.o_CFLAGS_ADD=-march=armv8.1-a','pcb.o_CFLAGS_ADD=-march=armv8.1-a',
    # The assembler needs ARMv8.5 for DIT/SSBS/TCO in cswitch.s.
    'ARM64_EXTRA_BUILD_FLAGS=-march=armv8.5-a','ASFLAGS_EXTRA=-march=armv8.5-a',
    # This object is assembled outside the usual clang path and would otherwise land as macOS arm64e.
    f'cpu_copy_in_cksum.o_CFLAGS_ADD=-target arm64e-apple-ios{ios_version}',
    'LD_KERNEL_ARCHIVES='+' '.join([f'-L{sdk}/usr/local/lib/kernel','-lfirehose_kernel',
                                    *map(str,archives),*(f'-Wl,-force_load,{p}' for p in forced),
                                    *(f'-Wl,-force_load,{p}' for p in board_archives)]),
    'bsd_init.o_CFLAGS_ADD=-DXNU_PERIDOT_TOUCH=1 -DXNU_NATIVE_LEGACY_DISPLAY=1 -DXNU_OWNER_ROOT_AUDIT=1 -DXNU_OWNER_ROOT_TRUST=1 -DXNU_VERIFIED_ROOT_PROBE=0 -DXNU_SHENG_PMGR=0 -DXNU_ADRENO_FIRMWARE_PROBE=0 -DXNU_ADRENO_PM4_PROBE=0 -DXNU_SMMU4K_PROBE=0 -DXNU_CONSTANT_UPLOADS_PROBE=0 -DXNU_NATIVE_OFFLINE_GPU=0',
    # kern_exec.c carries the SystemOS/Data mount + boot-progress hooks; without these
    # macros load_init_program compiles the mount steps out and launchd is never exec'd.
    'IOKitBSDInit.cpo_CFLAGS_ADD=-DXNU_OWNER_BOOT_MANIFEST=1',
    'vfs_syscalls.o_CFLAGS_ADD=-DCONFIG_UNION_MOUNTS=1',
    'vfs_lookup.o_CFLAGS_ADD=-DCONFIG_UNION_MOUNTS=1',
    'vfs_attrlist.o_CFLAGS_ADD=-DCONFIG_UNION_MOUNTS=1',
    'ubc_subr.o_CFLAGS_ADD=-DXNU_NATIVE_CS_HASH_CACHE=1',
    'kern_trustcache.o_CFLAGS_ADD=-DCONFIG_SECOND_STATIC_TRUST_CACHE=1',
    'pmap.o_CFLAGS_ADD=-DHAS_UCNORMAL_MEM=1',
    'loose_ends.o_CFLAGS_ADD=-DHAS_UCNORMAL_MEM=1',
    f'kern_exec.o_CFLAGS_ADD=-DCONFIG_UNION_MOUNTS=1 -DXNU_OWNER_CACHE_MOUNT=1 -DXNU_OWNER_DATA_MOUNT=1 -include {output}/owner-volume.h -DXNU_OWNER_CACHE_STARTUP=0 -DXNU_OWNER_BOOT_MANIFEST=1 -DXNU_NATIVE_RAM_BLOCK=1 -DXNU_OWNER_CRYPTEX_FILES=0 -DXNU_OWNER_UNION_SYSTEMOS=1 -DXNU_NATIVE_AIR_INIT=0 -DXNU_BOOT_PROGRESS=1 -DXNU_PERIDOT_TOUCH=1 -DXNU_NATIVE_LEGACY_DISPLAY=1',
    'XNU_EXTERNAL_KERNEL_ARCHIVES='+' '.join(map(str,archives+forced)),
    f'OBJROOT={output}/{mode}-obj',f'SYMROOT={output}/{mode}-sym',f'DSTROOT={output}/{mode}-dst']
if platform.system() == 'Linux':
    clt = os.environ.get('CLT_PREFIX', '/opt/unixnu-linux/CommandLineTools/usr')
    env['PLATFORM'] = 'iPhoneOS'
    env['HOST_CC'] = f'{clt}/bin/xnu-host-cc'
    env['MIGCOM'] = f'{clt}/libexec/migcom'
    mem_bytes = os.sysconf('SC_PHYS_PAGES') * os.sysconf('SC_PAGE_SIZE')
    cpus = str(os.cpu_count() or 4)
    args.extend([
        'TIGHTBEAMC=tightbeamc-not-supported',
        'BUILD_DSYM=0',
        f'MEMORY_SIZE={mem_bytes}',
        f'SYSCTL_HW_PHYSICALCPU={cpus}',
        f'SYSCTL_HW_LOGICALCPU={cpus}',
        f'LD_KERNEL_LIBS={sdk}/usr/local/lib/kernel/libcc_kext.a',
    ])
(output/f'{mode}-command.json').write_text(json.dumps(args,indent=2)+'\n')
with (output/f'{mode}-build.log').open('w') as log:
    result = subprocess.run(args,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT)
print('RELEASE reference exit',result.returncode,'log',output/f'{mode}-build.log',flush=True)
# The bring-up patch calls native hooks from the kernel core behind weak_import declarations; on arm64e
# the authenticated pointer of an undefined weak symbol fails the link. The private copy stubs them: this
# comparison kernel never runs, the prelink step reads its layout.
build_log = (output / f'{mode}-build.log').read_text()
# Every undefined symbol the objects cannot satisfy (weak_import hooks, sanitizer handlers): the
# comparison kernel never runs, so a no-op definition is enough to get past the link.
stub_symbols = sorted({m.group(1) for m in re.finditer(r'^\s+"(_[A-Za-z0-9_.$]+)", referenced from:', build_log, re.M)})
if stub_symbols:
    lines = ['/* Generated: no-op stubs for symbols the comparison link cannot resolve. */']
    for symbol in stub_symbols:
        identifier = symbol[1:]
        if re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', identifier):
            lines.append(f'void {identifier}(void) {{}}')
    (output / 'native-stubs.c').write_text('\n'.join(lines) + '\n')
    clang = shutil.which('clang') or '/opt/unixnu-linux/CommandLineTools/usr/bin/clang'
    subprocess.run([clang, '-target', f'arm64e-apple-ios{ios_version}', '-arch', 'arm64e', '-mkernel',
                    '-isysroot', str(sdk), '-c', '-o', str(output / 'native-stubs.o'),
                    str(output / 'native-stubs.c')], check=True)
    at = next(i for i, a in enumerate(args) if a.startswith('LD_KERNEL_ARCHIVES='))
    args[at] += f' -Wl,-force_load,{output}/native-stubs.o'
    print('stubbed', len(stub_symbols), 'undefined symbols', flush=True)
# Forced exports the built objects cannot provide: remove them from this private copy and link again
# (the symbols are absent from the comparison kernel either way; the first link can stop exactly there,
# and its file list is what names the objects that were built).
object_root = output / f'{mode}-obj/RELEASE_ARM64_BCM2837'
objects = []
for name in (output / f'{mode}-obj/RELEASE_ARM64_BCM2837/link.filelist').read_text().splitlines():
    candidate = Path(name)
    if not candidate.is_file():
        candidate = object_root / Path(name).name
    if candidate.is_file():
        objects.append(str(candidate))
nm_tool = shutil.which('nm') or '/opt/unixnu-linux/CommandLineTools/usr/bin/nm'
names = set()
try:
    for i in range(0, len(objects), 100):
        listed = subprocess.run([nm_tool, '-gUj', *objects[i:i + 100]], capture_output=True, text=True, check=True)
        names.update(symbol for symbol in listed.stdout.splitlines() if symbol.startswith('_') and ' ' not in symbol)
except (subprocess.CalledProcessError, FileNotFoundError):
    # The link already succeeded; pruning only matters when it stopped on forced exports.
    names = None
    print('export pruning skipped: nm could not read the object list', flush=True)
removed = []
for filename in (() if names is None else ('Private.exports', 'Private.arm64.exports')):
    path = output / 'source/config' / filename
    lines = path.read_text().splitlines(keepends=True)
    rejected = {line.strip() for line in lines
                if line.strip().startswith('_') and ':' not in line and not any(fnmatch.fnmatchcase(n, line.strip()) for n in names)}
    removed.extend(sorted(rejected))
    path.write_text(''.join(line for line in lines if line.strip() not in rejected))
import json as _json
record = output / 'omitted-unavailable-forced-exports.json'
previous = _json.loads(record.read_text()) if record.exists() else []
record.write_text(_json.dumps(sorted(set(previous + removed)), indent=2) + chr(10))
if names is None:
    print('keeping the linked comparison kernel without a second export pass', flush=True)
else:
    print('removed', len(removed), 'unavailable forced exports; linking again')
    with (output / f'{mode}-build.log').open('a') as log:
        result = subprocess.run(args, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT)
    print('RELEASE reference exit', result.returncode, 'log', output / f'{mode}-build.log', flush=True)
    if result.returncode:
        raise SystemExit(result.returncode)
import shutil as _shutil
built = output / f'{mode}-obj/RELEASE_ARM64_BCM2837/mach.release.bcm2837.unstripped'
_shutil.copyfile(built, final)
board_stamp.write_text(board_identity + chr(10))
print('reference', final)
