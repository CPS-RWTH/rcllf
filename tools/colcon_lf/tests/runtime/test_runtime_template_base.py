# Copyright 2026 rcllf Contributors
# SPDX-License-Identifier: Apache-2.0
"""A node whose endpoints live in a template base publishes what the stock run publishes.

``template_base_fixture/tb_inherit.launch.py``: ``tb_feed`` publishes
1, 2, ... on ``tb_in`` every 100 ms; ``tb_echo`` is
``class Echo : public EchoBase<std_msgs::msg::Int32>`` and every endpoint is in the
template base: ``tb_in`` -> ``value * 10`` on ``tb_out``, and a 250 ms timer that
publishes 1, 2, ... on ``tb_beat``. ``tb_sink`` logs both. Expected from the stock
``ros2 launch`` of the same file: ``TB sink out`` 10, 20, 30, ... and
``TB sink beat`` 1, 2, 3, ..., each ``TB echo in N out 10N``.
"""

from __future__ import annotations

import re

import pytest

from . import runtime_support as rts

pytestmark = pytest.mark.runtime


def test_template_base_node_publishes_the_stock_values():
    case = rts.require_case("tb_inherit")
    result = rts.launch_and_capture(
        case, 1.0, until=lambda log: "TB sink out 50" in log and "TB sink beat 3" in log)
    assert result.finished_cleanly, "no clean shutdown:\n" + result.log[-2000:]
    log = result.log
    out = [int(v) for v in re.findall(r"\[tb_sink\]: TB sink out (\d+)", log)]
    beat = [int(v) for v in re.findall(r"\[tb_sink\]: TB sink beat (\d+)", log)]
    echo = [(int(a), int(b)) for a, b in re.findall(r"\[tb_echo\]: TB echo in (\d+) out (\d+)", log)]
    assert len(out) >= 5 and out == [10 * k for k in range(1, len(out) + 1)], (
        f"tb_sink heard out {out[:8]} (stock: [10, 20, 30, ...])")
    assert len(beat) >= 3 and beat == list(range(1, len(beat) + 1)), (
        f"tb_sink heard beat {beat[:8]} (stock: [1, 2, 3, ...])")
    assert echo and all(b == 10 * a for a, b in echo), f"tb_echo logged {echo[:5]}"
