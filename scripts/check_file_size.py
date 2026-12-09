#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Keep source files from growing past a size limit (CONTRIBUTING.md, House style).

A tracked source file may have at most LIMIT lines. The files that were larger when the
rule was introduced are listed in scripts/known-large-files.json with the line count they
may not pass (files that only the development repository holds: known-large-files.dev.json). A file that is split or shortened gets a lower number or leaves the list:
run this script with --write and commit the result. The list never gains a file without
a reviewer seeing it in the diff.

Exit 0 when every file is inside its limit, 1 otherwise, 2 on a usage error.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

LIMIT = 1500
ROOTS = ('tools', 'packages', 'scripts')
SUFFIXES = ('.py', '.cpp', '.hpp', '.h', '.c', '.sh')
KNOWN = 'scripts/known-large-files.json'
KNOWN_DEV = 'scripts/known-large-files.dev.json'


def tracked_sources(root: Path) -> list[str]:
    out = subprocess.run(['git', 'ls-files', '--', *ROOTS], cwd=root, check=True,
                         capture_output=True, text=True).stdout
    return sorted(p for p in out.splitlines() if p.endswith(SUFFIXES))


def line_count(path: Path) -> int:
    with path.open('rb') as fh:
        return sum(1 for _ in fh)


def measure(root: Path) -> dict[str, int]:
    """Line count of every tracked source file that exists in the working tree."""
    return {p: line_count(root / p) for p in tracked_sources(root) if (root / p).is_file()}


def check(sizes: dict[str, int], known: dict[str, int], limit: int = LIMIT) -> list[str]:
    """The problems as printable lines; empty when the tree is inside its limits."""
    problems = []
    for path, lines in sorted(sizes.items()):
        ceiling = known.get(path)
        if ceiling is None:
            if lines > limit:
                problems.append(f'{path}: {lines} lines, the limit is {limit}. '
                                f'Split the file.')
        elif lines > ceiling:
            problems.append(f'{path}: {lines} lines, its entry in {KNOWN} allows {ceiling}. '
                            f'Move the new code to another file.')
    return problems


def shrunk(sizes: dict[str, int], known: dict[str, int], limit: int = LIMIT) -> dict[str, int]:
    """`known` with every ceiling lowered to today's size; files at or under the limit leave.

    An entry whose file is not in this tree stays: the public tree lacks some files.
    """
    out = {}
    for path, ceiling in known.items():
        lines = sizes.get(path)
        if lines is None:
            out[path] = ceiling
        elif lines > limit:
            out[path] = min(lines, ceiling)
    return dict(sorted(out.items()))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument('--write', action='store_true',
                        help=f'lower the entries of {KNOWN} to the current sizes')
    args = parser.parse_args(argv)
    lists = {path: json.loads(path.read_text())
             for path in (args.root / KNOWN, args.root / KNOWN_DEV) if path.is_file()}
    sizes = measure(args.root)
    if args.write:
        for path, entries in lists.items():
            lists[path] = shrunk(sizes, entries)
            path.write_text(json.dumps(lists[path], indent=2) + '\n')
    known = {p: n for entries in lists.values() for p, n in entries.items()}
    problems = check(sizes, known)
    for line in problems:
        print(line)
    if problems:
        return 1
    stale = len(known) - len(shrunk(sizes, known)) + sum(
        1 for p, c in known.items() if p in sizes and LIMIT < sizes[p] < c)
    note = f', {stale} entries can be lowered with --write' if stale else ''
    print(f'file sizes: {len(sizes)} files checked, {len(known)} listed above {LIMIT} lines{note}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
