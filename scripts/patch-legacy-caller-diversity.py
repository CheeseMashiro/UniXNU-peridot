#!/usr/bin/env python3
"""Re-sign the abstract (pure) IOMobileFramebufferLegacy vtable slots of the owned NativeLegacyDisplay backend with the
discriminator the original callers authenticate with.

legacy-display-d17ap-24A446.json records, under caller_diversity, the pure slots whose original vtable entry
(__cxa_pure_virtual) carries a different diversity from the one every original call site uses. The compiler signs the
owned override with the vtable entry's diversity, so an original caller (e.g. IOMobileFramebufferUserClient calling
supportedFrameInfo through slot 216 with 0xbd70) fails authentication: "PAC failure from kernel with IA key while
branching to x9". This rewrites the diversity field of those ARM64_RELOC_AUTHENTICATED_POINTER words in place.

  patch-legacy-caller-diversity.py FILE [FILE...]   (Mach-O object or ar archive containing NativeLegacyDisplay objects)
"""
import json, struct, sys
from pathlib import Path

ABI = json.loads(Path(__file__).resolve().with_name('legacy-display-d17ap-24A446.json').read_text())
SLOTS = [(int(t, 16), int(d, 16)) for t, d in ABI['slots']]
WANT = {int(k): int(v['diversity'], 16) for k, v in ABI.get('caller_diversity', {}).items()}


def patch_object(buf, base, size):
    """Patch one arm64 Mach-O object at buf[base:base+size]; return number of slots changed."""
    magic, cpu, _, _, ncmds = struct.unpack_from('<5I', buf, base)
    if magic != 0xfeedfacf or cpu != 0x100000c:
        return 0
    off, symtab, sects = base + 32, None, []
    for _ in range(ncmds):
        cmd, cs = struct.unpack_from('<2I', buf, off)
        if cmd == 0x19:
            nsects = struct.unpack_from('<I', buf, off + 64)[0]
            for i in range(nsects):
                at = off + 72 + 80 * i
                va, length, fileoff = struct.unpack_from('<QQI', buf, at + 32)
                reloff, nreloc = struct.unpack_from('<2I', buf, at + 56)
                sects.append((va, length, fileoff, reloff, nreloc))
        elif cmd == 2:
            symtab = struct.unpack_from('<4I', buf, off + 8)
        off += cs
    if not symtab:
        return 0
    symoff, nsyms, stroff, _ = symtab
    vtable = None
    for i in range(nsyms):
        strx, _, _, _, value = struct.unpack_from('<IBBHQ', buf, base + symoff + i * 16)
        name = buf[base + stroff + strx:buf.index(b'\0', base + stroff + strx)]
        if name == b'__ZTV19NativeLegacyDisplay':
            vtable = value
            break
    if vtable is None:
        return 0
    changed = 0
    for va, length, fileoff, reloff, nreloc in sects:
        if not (va <= vtable < va + length):
            continue
        auth = set()
        for i in range(nreloc):
            roff, bits = struct.unpack_from('<2I', buf, base + reloff + i * 8)
            if bits >> 28 == 11:  # ARM64_RELOC_AUTHENTICATED_POINTER
                auth.add(roff)
        for slot, div in sorted(WANT.items()):
            entry = vtable + 16 + slot * 8 - va
            if entry not in auth:
                raise SystemExit(f'slot {slot}: no authenticated pointer relocation at the vtable entry')
            at = base + fileoff + entry
            word = struct.unpack_from('<Q', buf, at)[0]
            cur = (word >> 32) & 0xffff
            if not (word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0):
                raise SystemExit(f'slot {slot}: entry is not IA + address diversity ({word:#x})')
            if cur == div:
                continue
            if cur != SLOTS[slot][1]:
                raise SystemExit(f'slot {slot}: unexpected diversity {cur:#x} (vtable {SLOTS[slot][1]:#x}, caller {div:#x})')
            word = (word & ~(0xffff << 32)) | (div << 32)
            struct.pack_into('<Q', buf, at, word)
            print(f'  slot {slot}: diversity {cur:#06x} -> {div:#06x}')
            changed += 1
    return changed


def patch_file(path):
    buf = bytearray(Path(path).read_bytes())
    total = 0
    if buf[:8] == b'!<arch>\n':
        off = 8
        while off + 60 <= len(buf):
            hdr = buf[off:off + 60]
            name = hdr[:16].decode().strip()
            size = int(hdr[48:58].decode().strip())
            data = off + 60
            if name.startswith('#1/'):
                nlen = int(name[3:])
                mname = buf[data:data + nlen].rstrip(b'\0').decode()
                data += nlen
                msize = size - nlen
            else:
                mname, msize = name.rstrip('/'), size
            if mname.endswith('.o'):
                n = patch_object(buf, data, msize)
                if n:
                    print(f'{path}({mname}): {n} slot(s) re-signed')
                total += n
            off += 60 + size + (size & 1)
    else:
        total = patch_object(buf, 0, len(buf))
        if total:
            print(f'{path}: {total} slot(s) re-signed')
    Path(path).write_bytes(bytes(buf))
    return total


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for p in sys.argv[1:]:
        patch_file(p)
