# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""A legacy transient_local edge replays its publisher's constructor sample at the start tag.

The subscriber's legacy reaction also takes ``startup`` and, at the start tag
only, calls ``ros2_lf_invoke_sub_replay`` before the per-write loop. Only a
KeepLast(1) publisher that publishes in its constructor, read by a
transient_local subscription, gets it; the run-level check is
``tests/runtime/test_runtime_transient_local_replay.py``.

To falsify: make ``_replays_constructor_sample`` return False and
``test_constructor_sample_is_replayed_at_the_start_tag`` fails with
``reaction(startup, data) ... not in`` the subscriber's reactor.
"""

from __future__ import annotations

import pytest

from colcon_lf.generation.lf_emitter import emit_lf_system
from ..corr_declared import generate_declared
from .test_correspondence_emission import _edge, _graph, _pub, _reactor_block, _sub, _tc

REPLAY = ('if (lf_time_logical_elapsed() == 0 && lf_tag().microstep == 0) {\n'
          '            ros2_lf_invoke_sub_replay(self, RID_SubNode_on_data, "data");\n'
          '        }\n'
          '        for (stub_t rcllf_k = data->is_present ? data->value : 0; rcllf_k > 0; '
          'rcllf_k--) {\n'
          '            ros2_lf_invoke_sub_n(self, RID_SubNode_on_data, "data", rcllf_k);')


def _system(*, depth=1, history="keep_last", sub_durability="transient_local",
            in_constructor=True):
    pub = _pub("pub", "PubNode", durability="transient_local")
    pub.publishers[0].qos_depth = depth
    pub.publishers[0].qos_history = history
    pub.publishers[0].published_in_constructor = in_constructor
    sub = _sub("sub", "SubNode", durability=sub_durability)
    graph = _graph([pub, sub], [_tc("/data", ["pub"], ["sub"])])
    system = generate_declared(graph)
    return system, _reactor_block(emit_lf_system(system), "SubNode_DefaultGroup")


def test_constructor_sample_is_replayed_at_the_start_tag():
    system, block = _system()
    e = _edge(system, "pub", "sub")
    assert (e.status, e.reason, e.replay) == ("legacy", "transient_local", True), f"{e}"
    assert "start tag" in (e.note or ""), f"edge note {e.note!r}"
    assert "reaction(startup, data) rcllf_bound {=" in block, block
    assert REPLAY in block, block


@pytest.mark.parametrize("kw", [
    {"depth": 2},
    {"history": "keep_all"},
    {"sub_durability": "volatile"},
    {"in_constructor": False},
], ids=["depth2", "keep_all", "volatile_reader", "no_constructor_publish"])
def test_no_replay_without_a_replayable_constructor_sample(kw):
    system, block = _system(**kw)
    e = _edge(system, "pub", "sub")
    assert (e.status, e.reason, e.replay) == ("legacy", "transient_local", False), f"{e}"
    assert "ros2_lf_invoke_sub_replay" not in block, block
    assert "reaction(data) rcllf_bound {=" in block, block
