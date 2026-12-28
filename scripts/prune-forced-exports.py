#!/usr/bin/env python3
"""Drop the forced exports the comparison link cannot satisfy, then let the caller relink.

XNU's RELEASE link requires every symbol in config/Private.exports and Private.arm64.exports. A few of
them are not defined by the objects this tree builds, so the link stops with

    Undefined symbols for architecture arm64e:
      "___ubsan_handle_add_overflow_minimal", referenced from:
      ...
    ld: symbol(s) not found

The comparison kernel never runs - the prelink step only reads its layout - so the honest move is to
remove exactly those names from the private source copy's export lists and link again.
"""
import re
import sys
from pathlib import Path

UNDEFINED = re.compile(r'^\s+"(_?[A-Za-z0-9_.$]+)", referenced from:', re.M)


def missing_symbols(log: Path) -> list[str]:
    text = log.read_text(errors='replace')
    cut = text.rfind('Undefined symbols for architecture')
    if cut < 0:
        return []
    return sorted({m.group(1).lstrip('_') for m in UNDEFINED.finditer(text[cut:])})


def main() -> int:
    log = Path(sys.argv[1])
    source = Path(sys.argv[2])
    names = missing_symbols(log)
    if not names:
        print('no undefined symbols parsed')
        return 0
    removed = 0
    for exports in (source / 'config/Private.exports', source / 'config/Private.arm64.exports'):
        if not exports.is_file():
            continue
        lines = exports.read_text().splitlines(keepends=True)
        keep = [line for line in lines if line.strip().lstrip('_') not in names]
        if len(keep) != len(lines):
            removed += len(lines) - len(keep)
            exports.write_text(''.join(keep))
    print(f'pruned {removed} forced exports for {len(names)} undefined symbols: {", ".join(names)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())