# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""RCLLF-H018, a constructor sample on a transient_local publisher deeper than one.

The diagnostic runs on a hand-built graph through the whole registry, so the
test also fails when the module is not registered. The real-source case is the
playground example ``transient_local_fixture/tl_latch_deep``.

To falsify: remove ``transient_local_replay`` from the module imports in
``features/registry.py`` and ``test_depth_two_is_refused`` fails with
``[] == ['tl_pub']``.
"""

from __future__ import annotations

import pytest

from colcon_lf.features.diagnostics import DetectionContext
from colcon_lf.features.registry import run_detection
from colcon_lf.node_analysis.models import PublisherInfo, SubscriberInfo
from tests.features.conftest import make_graph, make_node

CODE_H018 = "RCLLF-H018"
MSG = "std_msgs::msg::Int64"


def _diags(*, depth=1, history="keep_last", in_constructor=True,
           sub_durability="transient_local", sub_topic="tl_latched"):
    pub = PublisherInfo(topic="tl_latched", message_type=MSG, qos_depth=depth,
                        qos_history=history, qos_durability="transient_local",
                        qos_reliability="reliable", published_in_constructor=in_constructor)
    sub = SubscriberInfo(topic=sub_topic, message_type=MSG, callback="on_latched",
                         qos_depth=10, qos_history="keep_last", qos_reliability="reliable",
                         qos_durability=sub_durability)
    graph = make_graph({"tl_pub": make_node("tl_pub", publishers=[pub]),
                        "tl_sub": make_node("tl_sub", subscribers=[sub])})
    return [d for d in run_detection(DetectionContext(graph=graph)) if d.code == CODE_H018]


def test_depth_two_is_refused():
    diags = _diags(depth=2)
    assert [d.node for d in diags] == ["tl_pub"], diags
    assert diags[0].message == (
        "node 'tl_pub' publishes on '/tl_latched' in its constructor, a transient_local "
        "KeepLast(2) publisher read by 'tl_sub'. rcllf replays a constructor sample at the "
        "start tag for KeepLast(1) only. Use a depth of 1, or publish from a timer.")


def test_keep_all_is_refused():
    diags = _diags(history="keep_all", depth=None)
    assert [d.node for d in diags] == ["tl_pub"], diags
    assert "transient_local KeepAll publisher" in diags[0].message


@pytest.mark.parametrize("kw", [
    {"depth": 1},
    {"depth": 2, "in_constructor": False},
    {"depth": 2, "sub_durability": "volatile"},
    {"depth": 2, "sub_topic": "other"},
], ids=["depth1_replayed", "no_constructor_publish", "volatile_reader", "no_reader"])
def test_not_refused(kw):
    assert _diags(**kw) == []
