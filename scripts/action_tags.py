#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Normalised outputs and callback tags of action_example runs.

Reads `ros2 launch` logs taken with RCLLF_TRACE_CALLBACKS=1 and prints, per
log, the normalised run: every `callback_start` trace line as
`<elapsed logical ns> <microstep> <node>::<callback>` (elapsed from the
earliest tag of that run, sorted by tag, then microstep, node and callback)
followed by the user lines of the action server and the clients without
their wall-clock stamps (in log order per node). Single-process and
federated logs give the same text when the system behaves the same, since
the elapsed tag does not depend on the start time.

Usage: action_tags.py [--show] LOG [LOG...]
Prints one line per log with the digest of its normalised run, then
`IDENTICAL n/n` or `DIFFERENT k distinct runs` and exits 1 on DIFFERENT.
`--show` prints the normalised text of the first log and, for every other
log that differs, a unified diff against it.
"""

from __future__ import annotations

import difflib
import hashlib
import json
import re
import sys

USER_NODES = (
    "action_server", "action_client", "cancel_client", "pair_client", "dual_server", "dual_client")
USER_LINE = re.compile(
    r"\[(?:[A-Za-z0-9_]+\.)?(" + "|".join(USER_NODES) + r")\]: (.*)$")
TRACE = re.compile(r"\[rcllf_binding\.trace\]: (\{.*\})\s*$")


def normalise(path: str) -> str:
    starts: list[tuple[int, int, str, str]] = []
    users: dict[str, list[str]] = {}
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            m = TRACE.search(line)
            if m:
                try:
                    ev = json.loads(m.group(1))
                except json.JSONDecodeError:
                    continue
                if ev.get("event") == "callback_start":
                    starts.append(
                        (int(ev["tag"]), int(ev["microstep"]), ev["node"], ev["callback"]))
                continue
            m = USER_LINE.search(line)
            if m:
                users.setdefault(m.group(1), []).append(m.group(2).rstrip())
    out: list[str] = []
    if starts:
        t0 = min(s[0] for s in starts)
        for tag, micro, node, cb in sorted(starts):
            out.append(f"{tag - t0} {micro} {node}::{cb}")
    for node in sorted(users):
        out.extend(f"[{node}] {text}" for text in users[node])
    return "\n".join(out) + "\n"


def main(argv: list[str]) -> int:
    show = "--show" in argv
    logs = [a for a in argv if a != "--show"]
    if not logs:
        print(__doc__, file=sys.stderr)
        return 2
    texts = {p: normalise(p) for p in logs}
    digests = {p: hashlib.sha256(t.encode()).hexdigest()[:16] for p, t in texts.items()}
    for p in logs:
        n = texts[p].count("::")
        print(f"{digests[p]} callbacks={n} {p}")
    first = logs[0]
    if show:
        sys.stdout.write(texts[first])
        for p in logs[1:]:
            if texts[p] != texts[first]:
                sys.stdout.writelines(difflib.unified_diff(
                    texts[first].splitlines(True), texts[p].splitlines(True), first, p, n=1))
    distinct = len(set(digests.values()))
    if distinct == 1:
        print(f"IDENTICAL {len(logs)}/{len(logs)}")
        return 0
    print(f"DIFFERENT {distinct} distinct runs")
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
