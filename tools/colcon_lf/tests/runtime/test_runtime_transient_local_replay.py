# Copyright 2026 rcllf Contributors
# SPDX-License-Identifier: Apache-2.0
"""A transient_local sample published in a constructor reaches the subscriber once.

``transient_local_fixture/tl_latch.launch.py``: ``tl_pub`` publishes 42 once,
in its constructor, on the transient_local KeepLast(1) ``tl_latched``, and 1,
2, ... every 100 ms on the volatile ``tl_live``; ``tl_sub`` logs every sample.
Expected from the stock ``ros2 launch`` of the same launch file:
``TL got latched 42`` exactly once, before ``TL got live 1``, and no other
latched value. The edge stays legacy (``transient_local``); the subscription
reaction also runs at the start tag and delivers the sample there
(``ros2_lf_invoke_sub_replay``), not as an untagged sample of a later trigger.
"""

from __future__ import annotations

import re

import pytest

from . import runtime_support as rts

pytestmark = pytest.mark.runtime


def test_transient_local_replay_delivers_the_constructor_sample_once_at_start():
    case = rts.require_case("tl_latch")
    result = rts.launch_and_capture(case, 1.0, until=lambda log: "TL got live 5" in log)
    assert result.finished_cleanly, "no clean shutdown:\n" + result.log[-2000:]
    log = result.log
    heard = re.findall(r"\[tl_sub\]: TL got (latched|live) (\d+)", log)
    latched = [v for kind, v in heard if kind == "latched"]
    assert latched == ["42"], f"tl_sub heard latched {latched} (stock: ['42'])"
    assert heard[0] == ("latched", "42"), f"first sample heard {heard[:3]}"
    live = [int(v) for kind, v in heard if kind == "live"]
    assert live[:5] == [1, 2, 3, 4, 5], f"tl_sub heard live {live[:5]}"
    assert re.search(
        r"ros2_lf_invoke_sub_replay: RID \d+ topic 'tl_latched': 1 transient_local sample\(s\) "
        r"published before the start tag delivered at the start tag", log), (
        "no start-tag replay line:\n" + log[-2000:])
    assert "published outside any reaction" not in log, "the sample was delivered untagged"
