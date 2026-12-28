#!/usr/bin/env python3
"""Remove __DATA,__mod_init_func from a Mach-O 64-bit object and globalize its init symbol.

LLVM 18's llvm-objcopy supports --remove-section on Mach-O but rejects --globalize-symbol.
This helper uses llvm-objcopy for --remove-section (or both when supported) and falls back
to updating LC_SYMTAB / LC_DYSYMTAB and section relocations directly in the Mach-O 64-bit object.
"""
from pathlib import Path
import shutil
import struct
import subprocess
import sys

MH_MAGIC_64 = 0xFEEDFACF
LC_SEGMENT_64 = 0x19
LC_SYMTAB = 0x02
LC_DYSYMTAB = 0x0B
N_EXT = 0x01
N_PEXT = 0x10


def find_objcopy():
    for candidate in (
        shutil.which('llvm-objcopy'),
        '/opt/unixnu-linux/llvm/bin/llvm-objcopy',
        '/opt/homebrew/opt/llvm/bin/llvm-objcopy',
        '/usr/local/opt/llvm/bin/llvm-objcopy',
    ):
        if candidate and Path(candidate).is_file():
            return candidate
    raise SystemExit('llvm-objcopy not found')


def globalize_macho_symbol(path: Path, symbol: str):
    data = bytearray(path.read_bytes())
    magic, _cpu, _sub, _ftype, ncmds, _sizeofcmds, _flags, _res = struct.unpack_from('<IIIIIIII', data, 0)
    if magic != MH_MAGIC_64:
        raise ValueError(f'{path}: not a 64-bit little-endian Mach-O ({magic:#x})')

    off = 32
    symtab_off = dysymtab_off = None
    sections = []
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from('<II', data, off)
        if cmd == LC_SYMTAB:
            symtab_off = off
        elif cmd == LC_DYSYMTAB:
            dysymtab_off = off
        elif cmd == LC_SEGMENT_64:
            nsects = struct.unpack_from('<I', data, off + 64)[0]
            sect_off = off + 72
            for _s in range(nsects):
                reloff, nreloc = struct.unpack_from('<II', data, sect_off + 56)
                if nreloc:
                    sections.append((reloff, nreloc))
                sect_off += 80
        off += cmdsize

    if symtab_off is None:
        raise ValueError(f'{path}: missing LC_SYMTAB')
    symoff, nsyms, stroff, strsize = struct.unpack_from('<IIII', data, symtab_off + 8)

    target_idx = None
    for idx in range(nsyms):
        n_strx, n_type, n_sect, n_desc, n_value = struct.unpack_from('<IBBHQ', data, symoff + idx * 16)
        if n_strx >= strsize:
            continue
        end = data.index(b'\0', stroff + n_strx)
        name = data[stroff + n_strx:end].decode('utf-8', 'replace')
        if name == symbol or name == '_' + symbol:
            target_idx = idx
            break
    if target_idx is None:
        raise ValueError(f'{path}: symbol {symbol} not found in LC_SYMTAB')

    entry_off = symoff + target_idx * 16
    n_strx, n_type, n_sect, n_desc, n_value = struct.unpack_from('<IBBHQ', data, entry_off)
    if n_type & N_EXT:
        return  # already external

    n_type = (n_type | N_EXT) & ~N_PEXT
    struct.pack_into('<IBBHQ', data, entry_off, n_strx, n_type, n_sect, n_desc, n_value)

    if dysymtab_off is not None:
        ilocalsym, nlocalsym, iextdefsym, nextdefsym, iundefsym, nundefsym = struct.unpack_from(
            '<IIIIII', data, dysymtab_off + 8
        )
        if ilocalsym <= target_idx < ilocalsym + nlocalsym:
            # Swap target_idx with the last local symbol so LC_DYSYMTAB partitions remain contiguous.
            swap_idx = ilocalsym + nlocalsym - 1
            if swap_idx != target_idx:
                a_off = symoff + target_idx * 16
                b_off = symoff + swap_idx * 16
                tmp = bytes(data[a_off:a_off + 16])
                data[a_off:a_off + 16] = data[b_off:b_off + 16]
                data[b_off:b_off + 16] = tmp
                # Update external relocations pointing to either swapped symbol index.
                for reloff, nreloc in sections:
                    for r in range(nreloc):
                        r_off = reloff + r * 8
                        r_addr, r_word = struct.unpack_from('<iI', data, r_off)
                        r_extern = (r_word >> 27) & 1
                        if not r_extern:
                            continue
                        r_sym = r_word & 0x00FFFFFF
                        if r_sym == target_idx:
                            r_word = (r_word & 0xFF000000) | swap_idx
                            struct.pack_into('<iI', data, r_off, r_addr, r_word)
                        elif r_sym == swap_idx:
                            r_word = (r_word & 0xFF000000) | target_idx
                            struct.pack_into('<iI', data, r_off, r_addr, r_word)
            nlocalsym -= 1
            if iextdefsym == ilocalsym + nlocalsym + 1:
                iextdefsym -= 1
                nextdefsym += 1
            elif nextdefsym == 0:
                iextdefsym = swap_idx
                nextdefsym = 1
            else:
                raise ValueError(f'{path}: non-adjacent LC_DYSYMTAB local/extdef ranges')
            struct.pack_into('<IIIIII', data, dysymtab_off + 8,
                             ilocalsym, nlocalsym, iextdefsym, nextdefsym, iundefsym, nundefsym)

    path.write_bytes(data)


def make_late_init(source: Path, destination: Path, symbol: str, objcopy: str = None):
    objcopy = objcopy or find_objcopy()
    direct = subprocess.run(
        [objcopy, '--remove-section=__DATA,__mod_init_func', f'--globalize-symbol={symbol}',
         str(source), str(destination)],
        capture_output=True, text=True,
    )
    if direct.returncode == 0:
        return
    subprocess.run(
        [objcopy, '--remove-section=__DATA,__mod_init_func', str(source), str(destination)],
        check=True,
    )
    globalize_macho_symbol(Path(destination), symbol)


if __name__ == '__main__':
    if len(sys.argv) != 4:
        raise SystemExit('usage: macho_late_init.py <src.o> <dst.o> <symbol>')
    make_late_init(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])
