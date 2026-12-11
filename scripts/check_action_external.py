#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Check the runs of scripts/action_external_runs.sh.

The expected values come from action_example's ActionServerNode::step_goals:
a goal of N samples publishes feedback samples_processed = 0..N-1 with
progress 100*i/N, then succeeds with results i*1.1 for i in 0..N-1.

With --stop-after (item 6) the launch got SIGINT while the goal was active.
ActionServerNode's pre-shutdown callback then aborts it with the results of
the samples it published so far, and under lfc that callback runs in the
node's reaction(shutdown), so the client sees the goal ABORTED.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path


def check_run(goal_text: str, run_text: str, samples: int) -> list[str]:
    errors: list[str] = []
    if "Goal accepted with ID" not in goal_text:
        errors.append("client never saw the goal accepted")
    seen = [int(m) for m in re.findall(r"samples_processed: (\d+)", goal_text)]
    if seen != list(range(samples)):
        errors.append(f"feedback samples_processed {seen}, expected {list(range(samples))}")
    progress = [float(m) for m in re.findall(r"progress_percentage: ([0-9.]+)", goal_text)]
    expected_progress = [100.0 * i / samples for i in range(samples)]
    if progress != expected_progress:
        errors.append(f"feedback progress {progress}, expected {expected_progress}")
    tail = goal_text.split("Result:", 1)
    if len(tail) < 2:
        errors.append("client printed no result")
    else:
        result = tail[1].split("Goal finished", 1)[0]
        results = [float(x) for x in re.findall(r"^\s*- ([0-9.e+-]+)\s*$", result, re.M)]
        expected = [round(i * 1.1, 6) for i in range(samples)]
        if [round(r, 6) for r in results] != expected:
            errors.append(f"results {results}, expected {expected}")
        success = re.search(r"success: (\w+)", result)
        if success is None or success.group(1) != "true":
            errors.append("result success is not true")
    if "Goal finished with status: SUCCEEDED" not in goal_text:
        errors.append("goal did not finish SUCCEEDED")
    if "has no client inside the LF system" not in run_text:
        errors.append("binding did not register the external ingress")
    if f"Received goal: num_samples={samples}, analysis_type='external'" not in run_text:
        errors.append("server never ran handle_goal for the goal")
    if run_text.count("Goal succeeded") != 1:
        errors.append(f"'Goal succeeded' {run_text.count('Goal succeeded')} times, expected 1")
    for bad in ("rcllf: refused", "LOST", "claimed by no reaction"):
        if bad in run_text:
            errors.append(f"server log contains '{bad}'")
    return errors


def check_shutdown_run(goal_text: str, run_text: str, samples: int, stop_after: int) -> list[str]:
    errors: list[str] = []
    if "Goal accepted with ID" not in goal_text:
        errors.append("client never saw the goal accepted")
    seen = [int(m) for m in re.findall(r"samples_processed: (\d+)", goal_text)]
    if len(seen) < stop_after or seen != list(range(len(seen))) or len(seen) >= samples:
        errors.append(
            f"feedback samples_processed {seen}, expected 0..k-1 with {stop_after} <= k < {samples}")
    tail = goal_text.split("Result:", 1)
    if len(tail) < 2:
        errors.append("client printed no result")
    else:
        result = tail[1].split("Goal finished", 1)[0]
        results = [float(x) for x in re.findall(r"^\s*- ([0-9.e+-]+)\s*$", result, re.M)]
        expected = [round(i * 1.1, 6) for i in range(len(results))]
        if [round(r, 6) for r in results] != expected or len(results) < len(seen):
            errors.append(f"results {results}, expected i*1.1 for at least {len(seen)} samples")
        success = re.search(r"success: (\w+)", result)
        if success is None or success.group(1) != "false":
            errors.append("result success is not false")
    if "Goal finished with status: ABORTED" not in goal_text:
        errors.append("goal did not finish ABORTED")
    if run_text.count("Goal aborted: shutting down") != 1:
        errors.append(
            f"'Goal aborted: shutting down' {run_text.count('Goal aborted: shutting down')} "
            "times, expected 1")
    if "Goal succeeded" in run_text:
        errors.append("server log contains 'Goal succeeded'")
    # lf_thread_id is -1 off an LF worker, so a match means a reaction ran it.
    if not re.search(r'"callback":"pre-shutdown callback","lf_thread_id":\d+,', run_text):
        errors.append("no reaction(shutdown) ran the pre-shutdown callback")
    for bad in ("rcllf: refused", "LOST", "claimed by no reaction", "did not finish its shutdown tag"):
        if bad in run_text:
            errors.append(f"server log contains '{bad}'")
    return errors


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", type=int, default=4)
    ap.add_argument("--stop-after", type=int, default=0)
    ap.add_argument("outdir", type=Path)
    args = ap.parse_args()
    goals = sorted(args.outdir.glob("goal_*.log"))
    failed = 0
    for goal in goals:
        run = goal.with_name(goal.name.replace("goal_", "run_"))
        if args.stop_after > 0:
            errors = check_shutdown_run(
                goal.read_text(), run.read_text(), args.samples, args.stop_after)
        else:
            errors = check_run(goal.read_text(), run.read_text(), args.samples)
        print(("PASS " if not errors else "FAIL ") + str(goal))
        for e in errors:
            print(f"  {e}")
        failed += bool(errors)
    print(f"RESULT {len(goals) - failed}/{len(goals)} pass")
    return 1 if failed or not goals else 0


if __name__ == "__main__":
    sys.exit(main())
