#!/usr/bin/env python3
'''Build PeridotHidInput (arm64e iOS 27 IOHIDDevice subclass) with strict 207-slot PAC audit.'''
import json
import struct
import subprocess
from pathlib import Path

from kernel_target import ARCH, IOS_VERSION, TRIPLE

if ARCH != 'arm64e' or IOS_VERSION.split('.')[0] != '27':
    raise SystemExit('PeridotHidInput builder only supports arm64e iOS 27.')

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/peridot-hid'
OUT.mkdir(parents=True, exist_ok=True)
ABI_PATH = Path(__file__).resolve().with_name('hid-device-d17ap-24A446.json')
abi = json.loads(ABI_PATH.read_text())
slide = int(abi['collection_slide'], 16)
native_slide_file = ROOT / 'build/native-legacy-display/native-slide'
native_slide = int(native_slide_file.read_text(), 16) if native_slide_file.exists() else 0
slots = [(int(t, 16), int(d, 16)) for t, d in abi['slots']]


def run(cmd, **kw):
    return subprocess.check_output([str(x) for x in cmd], timeout=300, **kw)


def require(v, why):
    if not v:
        raise SystemExit(why)


def macho(data):
    magic, cpu, _, _, count = struct.unpack_from('<5I', data)
    require(magic == 0xfeedfacf and cpu == 0x100000c, 'arm64 Mach-O object')
    commands, segments, offset = [], [], 32
    for _ in range(count):
        command, size = struct.unpack_from('<2I', data, offset)
        commands.append((command, offset, size))
        if command == 0x19:
            nsects = struct.unpack_from('<I', data, offset + 64)[0]
            sections = []
            for i in range(nsects):
                at = offset + 72 + 80 * i
                va, length, fileoff = struct.unpack_from('<QQI', data, at + 32)
                sections.append({'name': data[at:at + 16].rstrip(b'\0').decode(), 'va': va, 'size': length,
                                 'fileoff': fileoff, 'command_offset': at})
            segments.append({'sections': sections})
        offset += size
    return {'commands': commands, 'segments': segments}


renames = [f'#define {base} {name}\n' for base, (name, _) in abi['names'].items()]
header = f'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated from {ABI_PATH.name} for arm64e iOS 27 (24A446) IOHIDDevice.
#pragma once
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOReportTypes.h>
typedef enum {{
    kIOHIDReportTypeInput = 0,
    kIOHIDReportTypeOutput,
    kIOHIDReportTypeFeature,
    kIOHIDReportTypeCount
}} IOHIDReportType;
{''.join(renames)}class IOHIDDevice : public IOService {{
 OSDeclareAbstractStructors(IOHIDDevice)
 unsigned char originalPrivate[{abi['instance_size']}-sizeof(IOService)];
public:
 using IOService::setProperty;
 IOReturn Dispatch(IORPC) override;
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 bool setProperty(const OSSymbol *,OSObject *) override;
 bool willTerminate(IOService *,IOOptionBits) override;
 bool didTerminate(IOService *,IOOptionBits,bool *) override;
 IOReturn configureReport(IOReportChannelList *,IOReportConfigureAction,void *,void *) override;
 IOReturn updateReport(IOReportChannelList *,IOReportUpdateAction,void *,void *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 bool handleOpen(IOService *,IOOptionBits,void *) override;
 void handleClose(IOService *,IOOptionBits) override;
 bool handleIsOpen(const IOService *) const override;
 bool matchPropertyTable(OSDictionary *,SInt32 *) override;
 IOReturn message(UInt32,IOService *,void *) override;
 IOReturn newUserClient(task_t,void *,UInt32,OSDictionary *,IOUserClient **) override;
'''
for i in range(168, 207):
    if i == 171:
        header += ' virtual OSString *newTransportString() const;\n'
    elif i == 173:
        header += ' virtual OSString *newProductString() const;\n'
    elif i == 180:
        header += ' virtual IOReturn newReportDescriptor(IOMemoryDescriptor **) const=0;\n'
    elif i == 181:
        header += ' virtual IOReturn handleReport(IOMemoryDescriptor *,IOHIDReportType,IOOptionBits);\n'
    else:
        header += f' virtual __attribute__((deprecated("Unclassified ABI"))) void opaque{i}();\n'
header += f'}};\nstatic_assert(sizeof(IOHIDDevice)=={abi["instance_size"]},"Actual original IOHIDDevice instance extent");\n'
(OUT / 'OriginalHidDeviceABI.h').write_text(header)

r = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
cmd, args, idx = [], r['arguments'], 0
obj = OUT / 'PeridotHidInput.o'
src = ROOT / 'kits/peridot/PeridotHidInput.cpp'
while idx < len(args):
    value = args[idx]
    if value == r['file']:
        cmd.append(str(src))
    elif value == '-o':
        cmd += ['-o', str(obj)]
        idx += 1
    elif value in ('-MF', '-MT', '-MJ'):
        idx += 1
    elif value == '-Xclang' and args[idx + 1].startswith('-W'):
        idx += 1
    elif not value.startswith('-W'):
        cmd.append(value)
    idx += 1
cmd += ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unnecessary-virtual-specifier',
        '-Wno-c99-designator', '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion',
        '-I', str(OUT), '-I', str(ROOT / 'kits/peridot'), '-I', str(ROOT / '.cache/xnu-work/osfmk')]
run(cmd, cwd=r['directory'])

raw = obj.read_bytes()
image = macho(raw)
st = next(p for c, p, _ in image['commands'] if c == 2)
sy, count, strings, _ = struct.unpack_from('<4I', raw, st + 8)
symbols = []
for i in range(count):
    ix, kind, section, _, va = struct.unpack_from('<IBBHQ', raw, sy + i * 16)
    symbols.append((raw[strings + ix:raw.index(b'\0', strings + ix)].decode(), va, kind))
vtable = next(va for name, va, _ in symbols if name == '__ZTV15PeridotHidInput')
entries = {}
for segment in image['segments']:
    for sec in segment['sections']:
        if sec['va'] <= vtable < sec['va'] + sec['size']:
            ro, rc = struct.unpack_from('<2I', raw, sec['command_offset'] + 56)
            for i in range(rc):
                offset, bits = struct.unpack_from('<2I', raw, ro + i * 8)
                if bits >> 27 & 1 and bits >> 25 & 3 == 3 and bits >> 28 == 11:
                    word = struct.unpack_from('<Q', raw, sec['fileoff'] + offset)[0]
                    entries[sec['va'] + offset] = (symbols[bits & 0xffffff][0], word)

compiled = [entries.get(vtable + 16 + i * 8) for i in range(len(slots))]
require(all(compiled) and vtable + 16 + len(slots) * 8 not in entries, f'Exact owned {len(slots)}-entry HID vtable')
for i, (name, word) in enumerate(compiled):
    got_div = (word >> 32) & 0xffff
    require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and got_div == slots[i][1],
            f'HID Slot {i} ({name}) diversity mismatch: got {got_div:#x} want {slots[i][1]:#x}')

hid_family = range(0xfffffff0099ab1a0, 0xfffffff009a28270)
bindings = {name: int(va, 16) + slide for name, va in abi['bindings'].items()}
owned, native = [], []
for i, (name, _) in enumerate(compiled):
    if name.startswith(('__ZN15PeridotHidInput', '__ZNK15PeridotHidInput')):
        owned.append(i)
    elif '11IOHIDDevice' in name:
        require(i != 180, 'Pure slot 180 must be implemented')
        bindings[name] = slots[i][0] + slide
    else:
        require(i < 168 and slots[i][0] not in hid_family, f'HID Slot {i} ({name}) inherited unchanged')
        native.append(i)
undefined = {n for n, _, k in symbols if k == 1 and '11IOHIDDevice' in n}
require(undefined <= set(bindings), 'Every IOHIDDevice import bound: ' + ', '.join(sorted(undefined - set(bindings))))

DATA = {'__ZN11IOHIDDevice10gMetaClassE', '__ZTV11IOHIDDevice'}
text, addresses = '.text\n.p2align 2\n', ''
for name, va in sorted(bindings.items()):
    target = f'{(va - native_slide) & ((1 << 64) - 1):#x}'
    if name in DATA:
        addresses += f'.globl {name}\n.set {name}, {va:#x}\n'
    else:
        addresses += f'.globl {name}.original\n.set {name}.original, {target}\n'
        text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
(OUT / 'hid-original-bindings.S').write_text(text)
(OUT / 'hid-original-addresses.S').write_text(addresses)
sdk = run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c', OUT / 'hid-original-bindings.S', '-o', OUT / 'hid-original-bindings.o'])
run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c', OUT / 'hid-original-addresses.S', '-o', OUT / 'hid-original-addresses.o'])

from macho_late_init import make_late_init
late = OUT / 'PeridotHidInput.late.o'
make_late_init(obj, late, '__GLOBAL__sub_I_PeridotHidInput.cpp')
print(f'PeridotHidInput: 207-slot PAC audit passed ({len(owned)} owned, {len(native)} native, {len(bindings)} bindings, native_slide={hex(native_slide)})')
