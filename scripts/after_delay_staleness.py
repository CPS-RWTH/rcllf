#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Analyse the logs produced by ``scripts/after_delay_staleness.sh``.

Reports, per case: how many messages were published and received, the staleness
of each received value (published counter minus received counter, so 0 means
fresh), the publish-to-callback gap, and the runtime's own take statistics.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

LINE = re.compile(
    r"\[(?P<ts>\d+\.\d+)\].*"
    r"(?P<who>publisher_node|subscriber_node)\]: "
    r"(?:Publishing|I heard): temp=(?P<temp>[\d.]+)"
)
STATS = re.compile(r"rcllf_take_stats: (?P<body>.*)$")


def analyse(path: Path) -> None:
    published: list[float] = []
    received: list[float] = []
    staleness: list[float] = []
    gaps_ms: list[float] = []
    stats_lines: list[str] = []
    last_pub: tuple[float, float] | None = None

    for line in path.read_text(encoding="utf-8").splitlines():
        stat = STATS.search(line)
        if stat:
            stats_lines.append(stat.group("body"))
            continue
        m = LINE.search(line)
        if not m:
            continue
        ts, temp = float(m.group("ts")), float(m.group("temp"))
        if m.group("who") == "publisher_node":
            last_pub = (ts, temp)
            published.append(temp)
        else:
            received.append(temp)
            if last_pub is not None:
                staleness.append(last_pub[1] - temp)
                gaps_ms.append((ts - last_pub[0]) * 1000)

    print(f"--- {path.name}")
    if not received:
        print("  no subscriber callbacks in this log")
        return
    print(f"  published={len(published)} received={len(received)} "
          f"missing={len(published) - len(received)}")
    print(f"  staleness (0 = fresh): min={min(staleness):g} max={max(staleness):g}")
    print(f"  publish->callback gap ms: min={min(gaps_ms):.3f} "
          f"mean={sum(gaps_ms) / len(gaps_ms):.3f} max={max(gaps_ms):.3f}")
    if stats_lines:
        print(f"  final take stats: {stats_lines[-1]}")


def main() -> int:
    out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("output/experiments")
    logs = sorted(out_dir.glob("issue42_*.log"))
    if not logs:
        print(f"no issue42_*.log under {out_dir}; run scripts/after_delay_staleness.sh first")
        return 1
    for log in logs:
        analyse(log)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
