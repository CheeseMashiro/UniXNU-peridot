#!/usr/bin/env python3
"""Route the indirect branches of the linked Rust code of an arm64e image through the stripping trampolines.

  rust-pac-rewrite.py IMAGE MAP ARCHIVE_NAME

rustc's arm64e code calls function pointers with a plain blr/br, which faults on the signed pointers the rest of an arm64e process hands
out (RustPacBoundary.c).
- Every blr Xn inside a function the link map attributes to an object of ARCHIVE_NAME becomes bl nmb_pac_call_xN (mov x16, xN; xpaci x16; br x16),
  which preserves signed pointers in callee-saved/retained registers across the call (x16/IP0 is ABI-volatile across bl).
- Intra-function jump-table br Xn (ADR xBase + ADD xN, xBase, xIdx within the same symbol) uses an unsigned PC-relative code address and
  LLVM may keep live values in x16 across br Xn (e.g. CommandPlan::prepare_batch_impl), so it is left as native br Xn.
- Every other br Xn (tail calls) becomes b nmb_pac_br_xN (xpaci xN; br xN), which NEVER clobbers x16 or any other register (falls back to
  nmb_pac_call_xN only on legacy binaries that do not export _nmb_pac_br_x0..29).
- blr/br x30 is left alone and counted."""
import re
import struct
import sys
from pathlib import Path

if len(sys.argv) != 4:
    sys.exit(__doc__)
image, link_map, archive = Path(sys.argv[1]), Path(sys.argv[2]).read_text(errors='replace'), sys.argv[3]
data = bytearray(image.read_bytes())

files, text, symbols, part = set(), None, [], None
for line in link_map.splitlines():
    if line.startswith('# Object files:'): part = 'files'; continue
    if line.startswith('# Sections:'): part = 'sections'; continue
    if line.startswith('# Symbols:'): part = 'symbols'; continue
    if line.startswith('# Dead Stripped'): part = None; continue
    if line.startswith('#') or not line.strip(): continue
    if part == 'files':
        m = re.match(r'\[\s*(\d+)\]\s+(.*)$', line)
        if m and archive in m.group(2): files.add(int(m.group(1)))
    elif part == 'sections':
        f = line.split()
        if len(f) >= 4 and f[2] == '__TEXT' and f[3] == '__text': text = (int(f[0], 16), int(f[1], 16))
    elif part == 'symbols':
        m = re.match(r'(0x[0-9A-Fa-f]+)\s+(0x[0-9A-Fa-f]+)\s+\[\s*(\d+)\]\s+(.*)$', line)
        if m: symbols.append((int(m.group(1), 16), int(m.group(2), 16), int(m.group(3)), m.group(4)))
if not files or not text:
    sys.exit('the map names no object of %s or no __TEXT,__text' % archive)
tramp = {}
br_tramp = {}
for address, size, index, name in symbols:
    m = re.fullmatch(r'_nmb_pac_call_x(\d+)', name)
    if m: tramp[int(m.group(1))] = address
    m2 = re.fullmatch(r'_nmb_pac_br_x(\d+)', name)
    if m2: br_tramp[int(m2.group(1))] = address
if sorted(tramp) != list(range(30)):
    sys.exit('trampolines missing: %s' % sorted(set(range(30)) - set(tramp)))
has_br_tramp = sorted(br_tramp) == list(range(30))
br_table = br_tramp if has_br_tramp else tramp

# __TEXT segment: virtual address to file offset.
ncmds = struct.unpack_from('<I', data, 16)[0]
at, segment = 32, None
for _ in range(ncmds):
    cmd, size = struct.unpack_from('<II', data, at)
    if cmd == 0x19 and data[at + 8:at + 24].rstrip(b'\0') == b'__TEXT':
        vmaddr, vmsize, fileoff = struct.unpack_from('<QQQ', data, at + 24)
        segment = (vmaddr, vmsize, fileoff)
    at += size
vmaddr, vmsize, fileoff = segment
lo, hi = text[0], text[0] + text[1]

def is_adr(w):
    return (w & 0x9F000000) == 0x10000000

def is_add_reg64(w):
    return (w & 0xFF200000) == 0x8B000000 or (w & 0xFFE00000) == 0x8B200000

def is_jump_table_br(sym_start, pc, reg):
    # Match LLVM AArch64 intra-function jump table: ADR xBase, label followed by ADD xReg, xBase, xIdx
    # within the preceding 6 instructions inside the same symbol, with ADD right before BR (within 1 insn).
    start = max(sym_start, pc - 24)
    prev = [struct.unpack_from('<I', data, (p - vmaddr + fileoff))[0] for p in range(start, pc, 4)]
    if not prev:
        return False
    # Require ADD xReg, xBase, xIdx in the last 2 instructions before br xReg
    add_idx = None
    base_reg = None
    for idx in range(len(prev) - 1, max(-1, len(prev) - 3), -1):
        w = prev[idx]
        if is_add_reg64(w) and (w & 31) == reg:
            add_idx = idx
            base_reg = (w >> 5) & 31
            break
    if add_idx is None:
        return False
    # Require ADR xBase strictly before that ADD
    return any(is_adr(prev[j]) and (prev[j] & 31) == base_reg for j in range(add_idx))

counts = {'blr': 0, 'br': 0, 'br_jt': 0, 'x30': 0}
for address, size, index, name in symbols:
    if index not in files or not lo <= address < hi:
        continue
    for pc in range(address, min(address + size, hi), 4):
        off = pc - vmaddr + fileoff
        word = struct.unpack_from('<I', data, off)[0]
        kind = {0xD63F0000: 'blr', 0xD61F0000: 'br'}.get(word & 0xFFFFFC1F)
        if not kind:
            continue
        reg = (word >> 5) & 31
        if reg == 30:
            counts['x30'] += 1
            continue
        if kind == 'br' and is_jump_table_br(address, pc, reg):
            counts['br_jt'] += 1
            continue
        target = tramp[reg] if kind == 'blr' else br_table[reg]
        delta = (target - pc) >> 2
        if not -(1 << 25) <= delta < (1 << 25):
            sys.exit('trampoline out of branch range at %#x' % pc)
        struct.pack_into('<I', data, off, (0x94000000 if kind == 'blr' else 0x14000000) | (delta & 0x3FFFFFF))
        counts[kind] += 1
image.write_bytes(data)
print('PASS: Rust indirect branches routed through the PAC trampolines: %d blr, %d br (%s), %d br_jt kept native, %d x30 left (%d objects)'
      % (counts['blr'], counts['br'], 'nmb_pac_br' if has_br_tramp else 'nmb_pac_call', counts['br_jt'], counts['x30'], len(files)))
