# Copyright 2026 rcllf Contributors
# SPDX-License-Identifier: Apache-2.0
"""A federate that stops itself from a reaction still sends its end-of-run count.

``correspondence_fixture`` ``corr_stop`` built per node: ``corr_stop_publisher``
publishes ``t1k1`` .. ``t5k1`` on /corr/a, one per 200 ms tick, and calls
``rclcpp::shutdown()`` in the callback that published ``t5k1``.
``corr_sub_2`` subscribes /corr/a in the other federate. The run ends by itself.

Expected values from the fixture source: 5 records on the one edge, each
COMPLETE, so the publisher's end-of-run count is 5 due of 5 sent, the
subscriber matches all 5 and gets that count, and both federates exit 0.
"""

from __future__ import annotations

import json
import os
import re

import pytest

from . import runtime_support as rts

pytestmark = pytest.mark.runtime

GEN_PKG = "lf_generated_correspondence_fixture_corrstop_federated"
BUILD = "FEDERATE=per-node LF_LAUNCH=corr_stop docker/lf_build.sh correspondence_fixture"
RECONCILE_RE = re.compile(r'\[(federate__\w+?)(?:-\d+)?\].*?rcllf corr: (\{"event":"reconcile".*\})')
PROCESS_END_RE = re.compile(r"\[(federate__\w+?)-\d+\]: process has (finished cleanly|died)[^\n]*")
PAYLOADS = [f"t{tick}k1" for tick in range(1, 6)]


def federated_case() -> rts.RuntimeCase:
    install = rts._PACKAGES_ROOT / "install"
    launch = sorted((install / GEN_PKG / "share" / GEN_PKG / "launch").glob("*.launch.py"))
    if not launch:
        if os.environ.get("RCLLF_REQUIRE_RUNTIME_SMOKE") == "1":
            pytest.fail(f"{GEN_PKG} not built ({BUILD})")
        pytest.skip(f"{GEN_PKG} not built ({BUILD})")
    return rts.RuntimeCase(source_pkg="correspondence_fixture", launch_stem="corr_stop",
                           gen_pkg=GEN_PKG, launch_file=launch[0].name)


def reconcile_edges(log: str, role: str) -> list[dict]:
    return [e for _, raw in RECONCILE_RE.findall(log)
            for e in json.loads(raw)["edges"] if e.get("role") == role]


def test_corr_stop_federated_sends_the_end_count_after_a_reaction_shutdown():
    case = federated_case()
    # Nothing to wait for but the run's own end: the launch exits once both
    # federates and the RTI did.
    log = rts.launch_and_capture(case, 1.0, allow_exit=True, until=lambda _: False,
                                 until_timeout_s=60.0).log
    assert "corr_pub: last tick published, shutting down" in log, log[-2000:]
    assert "signal_handler(SIGINT" not in log, "the run did not end by itself:\n" + log[-2000:]
    not_sent = re.findall(r"complete_end NOT [^\n]*", log)
    assert not not_sent, ("the publisher's rclcpp::shutdown() in a reaction cost the end-of-run "
                          "count:\n  " + "\n  ".join(not_sent))
    missing = re.findall(r"complete_end_missing edge [^\n]*", log)
    assert not missing, "end-of-run count lost:\n  " + "\n  ".join(missing)
    assert "complete_end sent edge 0 (global 0): 5 due of 5 sent" in log, log[-3000:]
    assert re.search(r"complete_end received edge 0 \(global 0\) from epoch \d+: 5 due", log), (
        log[-3000:])

    egress = reconcile_edges(log, "egress")
    assert [(e["egress_records"], e["egress_sent"], e["egress_unsent"], e["completes_sent"])
            for e in egress] == [(5, 5, 0, 5)], egress
    ingress = reconcile_edges(log, "ingress")
    assert [(e["outcomes"], e["complete_high"], e["complete_end"], e["complete_end_due"])
            for e in ingress] == [({"MATCHED": 5}, 5, True, 5)], ingress
    heard = re.findall(r"corr_sub: node=corr_sub_2 topic=/corr/a payload=(\S+)", log)
    assert heard == PAYLOADS, f"corr_sub_2 heard {heard}, expected {PAYLOADS}"

    ends = PROCESS_END_RE.findall(log)
    assert sorted(fed for fed, _ in ends) == ["federate__corr_stop_publisher", "federate__corr_sub_2"], (
        ends)
    died = [m.group(0) for m in PROCESS_END_RE.finditer(log) if m.group(2) == "died"]
    assert not died, "a federate exited nonzero:\n  " + "\n  ".join(died)
