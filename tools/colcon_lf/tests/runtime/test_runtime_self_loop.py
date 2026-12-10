# Copyright 2026 rcllf Contributors
# SPDX-License-Identifier: Apache-2.0
"""Self edge under CPU starvation.

``self_loop_example/overload.launch.py``: ``SelfLoopOverloadNode`` publishes 0 to 19 on a
10 ms timer and subscribes the same topic, busy-waiting 15 ms of wall-clock time per
message. Under rcllf the self edge is admitted to publication correspondence and decided
when its publish returns. The run is pinned to one CPU that three busy loops share.

Expected values, derived from the node source: one ``Received: k`` line per k = 0 to 19, in
that order, and at reconcile ``MATCHED`` 20 with nothing missing.

The reactions run in tag order and each takes at least 15 ms, so the one for value k starts
at least 15k ms after the first while its tag is 10k ms later: its worker lag is at least
5k ms on any machine. ``self_loop_overload_execution.yaml`` sets the worker lag bound
``L`` = 60 ms, so it is passed from k = 13 on. That is reported, not hidden: reconcile
fails with ``worker_lag_exceeded`` as its only problem and the process exits 3.

Build: ``LF_EXEC_CONFIG=<this directory>/self_loop_overload_execution.yaml LF_LAUNCH=overload
docker/lf_build.sh self_loop_example``.
"""

from __future__ import annotations

import contextlib
import json
import os
import re
import signal
import subprocess

import pytest

from . import runtime_support as rts

pytestmark = pytest.mark.runtime

EXPECTED = list(range(20))
MS = 1_000_000
L_MS = 60  # self_loop_overload_execution.yaml; below the 5k ms lag of every k >= 13
HOGS = 3


def check_self_loop_log(log: str) -> list[str]:
    """Every problem with a loaded self-loop run log, empty when it is correct."""
    problems = []
    # A self edge: one admitted edge whose writer and reader are the same node,
    # decided locally when its publish returns (no take cutoff).
    selfs = {int(n) for n, w, r in re.findall(
        r"rcllf corr: admitted edge (\d+) (\S+) -> (\S+)", log) if w == r}
    local = {int(n) for n in re.findall(
        r"rcllf corr: edge (\d+) is local, decided when its publish returns, no cutoff", log)}
    if not selfs & local:
        problems.append(f"no self edge was decided locally: self edges {sorted(selfs)}, "
                        f"local edges {sorted(local)}")
    got = [int(v) for v in re.findall(r"\[self_loop_overload_node\]: Received: (\d+)", log)]
    if got != EXPECTED:
        problems.append(f"received {got}, expected 0..19 in order")
    rec = re.findall(r'rcllf corr: (\{"event":"reconcile".*\})', log)
    if not rec:
        problems.append("no reconcile summary")
        return problems
    r = json.loads(rec[-1])
    if r["retained"] != 0 or r["carrier"] != 0:
        problems.append(f"reconcile left samples or carrier slots: {r}")
    # Values 13 to 19 exceed the worker lag bound L (module docstring), and that
    # must be reported, not hidden. Reconcile fails, worker_lag_exceeded is its
    # only problem and the process exits 3.
    lag = re.search(r"worker_lag_exceeded edge \d+: (\d+) drain measurement\(s\) above "
                    r"L = (\d+) ns, worst lag (\d+) ns", log)
    if not lag:
        problems.append("no worker lag measurement above L was reported")
    else:
        n, bound, worst = (int(g) for g in lag.groups())
        if bound != L_MS * MS or n < 7 or worst < 5 * 19 * MS:
            problems.append(f"lag report {n} above L = {bound} ns, worst {worst} ns: expected "
                            f"L = {L_MS} ms, at least 7 above it, worst >= 95 ms")
    if r["reconciled"]:
        problems.append("reconcile passed, so the worker lag under overload was not reported")
    reported = re.findall(r"rcllf corr: reconcile: (\S+)", log)
    if set(reported) != {"worker_lag_exceeded"}:
        problems.append(f"reconcile reported {reported}, expected only worker_lag_exceeded")
    if not re.search(r"process has died \[pid \d+, exit code 3", log):
        problems.append("the process did not exit 3")
    edges = r.get("edges", [])
    if len(edges) != 1:
        problems.append(f"expected one admitted edge, got {len(edges)}")
    else:
        e = edges[0]
        if e["outcomes"] != {"MATCHED": 20} or e["missing_total"] != 0:
            problems.append(
                f"outcomes {e['outcomes']}, samples {e['samples']}, missing_total "
                f"{e['missing_total']}, expected MATCHED 20 and none missing")
    return problems


@contextlib.contextmanager
def one_loaded_cpu(cpu: int, hogs: int):
    """Pin this process (so the launch it spawns) to ``cpu`` and run ``hogs`` busy loops there."""
    before = os.sched_getaffinity(0)
    procs = []
    try:
        for _ in range(hogs):
            procs.append(subprocess.Popen(
                ["taskset", "-c", str(cpu), "bash", "-c", "while :; do :; done"],
                start_new_session=True))
        os.sched_setaffinity(0, {cpu})
        yield
    finally:
        os.sched_setaffinity(0, before)
        for p in procs:  # by the process group each loop started, never a pattern
            with contextlib.suppress(ProcessLookupError):
                os.killpg(p.pid, signal.SIGKILL)
            p.wait(timeout=5)


def test_self_edge_delivers_every_value_under_cpu_starvation():
    case = rts.require_case("self_loop_overload")
    cpu = max(os.sched_getaffinity(0))
    with one_loaded_cpu(cpu, HOGS):
        result = rts.launch_and_capture(
            case, 2.0, until=lambda log: "Received: 19" in log, until_timeout_s=40.0,
            settle_s=1.0, stop_timeout_s=20.0)
    problems = check_self_loop_log(result.log)
    assert not problems, "; ".join(problems) + "\n" + result.log[-1500:]
