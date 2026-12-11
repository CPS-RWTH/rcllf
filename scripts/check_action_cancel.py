#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Output check for action_example's cancel launch.

Reads one `ros2 launch` log of `cancel.launch.py` (stock, or a generated
single-process or federated package) and compares the lines of the action
server and the cancel client with values derived from the two sources, not
from a run:

- goal: num_samples=N, analysis_type='cancel_test' (N=20, from the client)
- the server publishes feedback i with progress 100*i/N, appends i*1.1 to the
  result and checks is_canceling() before each sample, so it stops after k
  samples with C < k < N, where C=3 is the sample the client cancels on
- client feedback is samples_processed 0..m in order, C <= m < k, with the
  same progress values, and the cancel goes out on sample C
- cancel response return_code=0 (ERROR_NONE), goals_canceling=1
- result code=CANCELED, success=false, results=[i*1.1 for i < k] printed as
  std::ostream does by default (six significant digits)
- one "Received cancel request", one "Goal canceled", no "Goal succeeded"

Only orderings inside one process are checked: lines of two processes may
interleave in any order in the launch log.

Usage: check_action_cancel.py LOG [LOG...]
Prints one line per log and exits 1 if any log fails.
"""

from __future__ import annotations

import re
import sys

N = 20
C = 3
GOAL = f"num_samples={N}, analysis_type='cancel_test'"

LINE = re.compile(r"\[(?:action_example\.)?(action_server|cancel_client)\]: (.*)$")
FEEDBACK = re.compile(r"Feedback: samples_processed=(\d+), progress=([0-9.]+)%$")
PROGRESS = re.compile(r"Progress: ([0-9.]+)%$")
RESULT = re.compile(r"Result: code=(\w+), success=(\w+), results=\[(.*)\]$")


def _progress(i: int) -> str:
    return f"{100.0 * i / N:.1f}"


def _ostream(value: float) -> str:
    return f"{value:g}"


def check(text: str) -> list[str]:
    """Return the list of failed checks for one log (empty when it passes)."""
    server: list[str] = []
    client: list[str] = []
    for raw in text.splitlines():
        m = LINE.search(raw.rstrip())
        if m:
            (server if m.group(1) == "action_server" else client).append(m.group(2))

    errors: list[str] = []

    def once(lines: list[str], msg: str, who: str) -> None:
        n = lines.count(msg)
        if n != 1:
            errors.append(f"{who} '{msg}' seen {n} times, expected 1")

    once(client, f"Sending goal: {GOAL}", "client")
    once(server, f"Received goal: {GOAL}", "server")
    once(server, "Received cancel request", "server")
    once(server, "Goal canceled", "server")
    once(client, f"Sending cancel request after samples_processed={C}", "client")
    once(client, "Cancel response: return_code=0, goals_canceling=1", "client")
    if "Goal succeeded" in server:
        errors.append("server logged 'Goal succeeded'")

    progress = [m.group(1) for m in map(PROGRESS.match, server) if m]
    k = len(progress)
    if progress != [_progress(i) for i in range(k)]:
        errors.append(f"server progress {progress} is not 100*i/{N} for i < {k}")
    if not C < k < N:
        errors.append(f"server ran {k} samples, expected {C} < k < {N}")

    feedback = [(int(m.group(1)), m.group(2)) for m in map(FEEDBACK.match, client) if m]
    m_last = len(feedback) - 1
    if feedback != [(i, _progress(i)) for i in range(len(feedback))]:
        errors.append(f"client feedback {feedback} is not samples 0..m with 100*i/{N}")
    if not C <= m_last < k:
        errors.append(f"client saw feedback up to {m_last}, expected {C} <= m < {k}")

    results = [m for m in map(RESULT.match, client) if m]
    expected = ", ".join(_ostream(i * 1.1) for i in range(k))
    if len(results) != 1:
        errors.append(f"client logged {len(results)} results, expected 1")
    else:
        got = results[0].groups()
        if got != ("CANCELED", "false", expected):
            errors.append(
                f"result {got}, expected ('CANCELED', 'false', '{expected}')"
            )

    # Client-side order: feedback C, cancel sent, cancel response, result.
    def index(prefix: str) -> int:
        return next((i for i, s in enumerate(client) if s.startswith(prefix)), -1)

    order = [
        index(f"Feedback: samples_processed={C},"),
        index("Sending cancel request"),
        index("Cancel response:"),
        index("Result:"),
    ]
    if -1 in order or order != sorted(order):
        errors.append(f"client order (feedback {C}, cancel, response, result) at {order}")
    return errors


def main(argv: list[str]) -> int:
    if not argv:
        print(__doc__.strip().splitlines()[-2], file=sys.stderr)
        return 2
    failed = 0
    for path in argv:
        with open(path, encoding="utf-8", errors="replace") as f:
            errors = check(f.read())
        if errors:
            failed += 1
            print(f"FAIL {path}: " + "; ".join(errors))
        else:
            print(f"PASS {path}")
    print(f"RESULT {len(argv) - failed}/{len(argv)} pass")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
