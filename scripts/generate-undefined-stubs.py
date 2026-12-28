#!/usr/bin/env python3
"""Write a C file that defines the symbols the comparison link could not find.

The comparison kernel never runs - the prelink step reads its layout and symbol set - so a no-op
definition is enough to get past symbols the objects in this tree cannot provide.
"""
import re
import sys
from pathlib import Path

UNDEFINED = re.compile(r'^\s+"(_?[A-Za-z0-9_.$]+)", referenced from:', re.M)


def main() -> int:
    log, destination = Path(sys.argv[1]), Path(sys.argv[2])
    text = log.read_text(errors='replace')
    cut = text.rfind('Undefined symbols for architecture')
    if cut < 0:
        destination.write_text('')
        print('no undefined symbols')
        return 0
    names = sorted({m.group(1) for m in UNDEFINED.finditer(text[cut:])})
    if not names:
        destination.write_text('')
        print('no undefined symbols')
        return 0
    lines = ['/* Generated: no-op stubs for symbols the comparison link cannot resolve. */']
    for symbol in names:
        identifier = symbol[1:] if symbol.startswith('_') else symbol
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', identifier):
            print('skip non-C identifier:', symbol)
            continue
        lines.append(f'void {identifier}(void) {{}}')
    destination.write_text('\n'.join(lines) + '\n')
    print('stubs for', len(names), 'symbols')
    return 0


if __name__ == '__main__':
    sys.exit(main())