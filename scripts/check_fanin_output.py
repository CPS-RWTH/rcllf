#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Check an rcllf run of ``fanin_order_example`` ``gg.launch.py`` for the fan-in order.

Expected values come from the package, not from an earlier run.
``gg_pub_a`` and ``gg_pub_b`` publish every 20 ms (the literal in
``src/gg_publisher.cpp``), both from sequence number 0, and
``lf/gg.execution.yaml`` gives both edges into ``gg_sub`` one delay of 5 ms.
Under rcllf the two samples of one period then share a release tag, and the
fan-in group orders them by rank: ``gg_pub_a`` (rank 0) before ``gg_pub_b``
(rank 1). So delivery i (from 0) must be ``pub`` = "a" for even i and "b" for
odd i, with ``seq`` = i // 2, and its ``i`` field must be i. This is the
claim of the two-publisher run (``docs/start/how-it-works.md``).

Every line that logs ``gg_rx`` must hold exactly one JSON object that parses.
At least ``--min`` deliveries are required. Prints the counts and exits 1
naming the first violation.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

_CANDIDATE = re.compile(r"\bgg_rx\b")
_EVENT = re.compile(r"\[gg_sub\]: gg_rx (\{[^{}]*\})\s*$")


def check(text: str, minimum: int) -> tuple[list[str], int]:
    problems: list[str] = []
    delivered = 0
    for lineno, line in enumerate(text.splitlines(), start=1):
        candidates = len(_CANDIDATE.findall(line))
        if not candidates:
            continue
        m = _EVENT.search(line) if candidates == 1 else None
        try:
            event = json.loads(m.group(1)) if m else None
        except json.JSONDecodeError:
            event = None
        if not isinstance(event, dict):
            problems.append(f"line {lineno} does not parse as a gg_rx event: {line.strip()[:160]}")
            return problems, delivered
        i = delivered
        want = {"i": i, "pub": "ab"[i % 2], "seq": i // 2}
        got = {key: event.get(key) for key in want}
        if got != want:
            problems.append(f"delivery {i}: {got}, expected {want}")
            return problems, delivered
        delivered += 1
    if delivered < minimum:
        problems.append(f"{delivered} deliveries, expected at least {minimum}")
    return problems, delivered


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("log", type=Path)
    parser.add_argument("--min", type=int, default=20, help="minimum deliveries (default: 20)")
    args = parser.parse_args(argv)
    problems, delivered = check(args.log.read_text(errors="replace"), args.min)
    print(f"delivered {delivered}, order a0 b0 a1 b1 ... (rank a before b at every seq)")
    for problem in problems:
        print(f"mismatch: {problem}")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
