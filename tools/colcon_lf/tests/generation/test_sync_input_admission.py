# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""ExactTime/ApproximateTime inputs on the mf-sync/2 domain (S3).

The stock policies pair in arrival order, so a converted synchronizer is
deterministic only when both inputs are admitted correspondence edges, each
with one link delay. A legacy input arrives in wall-clock order and refuses
with ``RCLLF-H003 sync_input_legacy:<reason>`` (the BNA rule,
``bna_input_legacy``); an input fed by links with two delays refuses with
``sync_input_delay_mixed``. The two inputs may carry different delays: a
sample published at tag t reaches the policy at t + d_i. The input drains are
declared input 0 first, the same-tag arrival order the oracle domain assumes.
"""

from __future__ import annotations

import re

import pytest

from colcon_lf.comm_analysis.models import SystemCommunication, TopicConnection
from colcon_lf.generation.lf_emitter import emit_lf_system
from colcon_lf.graph.models import SystemGraph
from colcon_lf.launch_analysis.models import LaunchFileInfo, LaunchGraph
from colcon_lf.node_analysis.models import (
    CallbackInfo,
    MessageFiltersInfo,
    MessageFiltersSyncInfo,
    NodeInfo,
    PublisherInfo,
    SubscriberInfo,
    TimerInfo,
)
from ..corr_declared import generate_declared

MSG = "custom_interfaces::msg::SyncSample"


def _pub(name: str, cls: str, topic: str, durability: str | None = None) -> NodeInfo:
    return NodeInfo(
        name=name, class_name=cls, package="p", source_file=f"/fake/{name}.cpp",
        callbacks=[CallbackInfo(name="tick", publishers_used=[topic])],
        timers=[TimerInfo(period_ms=50.0, callback="tick")],
        publishers=[PublisherInfo(topic=topic, message_type=MSG, qos_durability=durability,
                                  created_in="constructor", unconditional=True)],
    )


def _sync(policy: str = "ExactTime") -> NodeInfo:
    sync = MessageFiltersSyncInfo(member_variable="sync_", policy=policy, queue_size=3,
                                  inputs=["sub_a_", "sub_b_"], callback="cb")
    return NodeInfo(
        name="join", class_name="Join", package="p", source_file="/fake/join.cpp",
        callbacks=[CallbackInfo(name="cb_via_sub_a"), CallbackInfo(name="cb_via_sub_b")],
        subscribers=[SubscriberInfo(topic="in0", message_type=MSG, callback="cb_via_sub_a"),
                     SubscriberInfo(topic="in1", message_type=MSG, callback="cb_via_sub_b")],
        message_filters=MessageFiltersInfo(synchronizers=[sync]),
    )


def _generate(durability: str | None = None, delays=(None, None), policy="ExactTime"):
    nodes = [_pub("src_a", "SrcA", "in0", durability), _pub("src_b", "SrcB", "in1"),
             _sync(policy)]
    topics = [TopicConnection(topic=t, message_type=MSG, publishers=[p], subscribers=["join"],
                              after_delay_ns=d)
              for t, p, d in (("in0", "src_a", delays[0]), ("in1", "src_b", delays[1]))]
    graph = SystemGraph(
        name="bringup",
        launch_graph=LaunchGraph(root=LaunchFileInfo(file_path="/fake/b.launch.py",
                                                     package="p"), all_nodes=[]),
        nodes={n.name: n for n in nodes},
        communication=SystemCommunication(topics=topics, services=[]),
    )
    return generate_declared(graph, after_delay_ns=0)


@pytest.mark.parametrize("policy", ["ExactTime", "ApproximateTime"])
def test_legacy_sync_input_refuses(policy):
    # Old code: generation succeeds and the input runs in wall-clock order.
    with pytest.raises(ValueError, match=(
            rf"RCLLF-H003 sync_input_legacy:transient_local: {policy} input sub_a_ is not an "
            r"admitted correspondence edge")):
        _generate(durability="transient_local", policy=policy)


def test_unequal_input_delays_generate_with_input_zero_drained_first():
    """Inputs at 20 and 40 ms (t3_split's fusion) generate.

    Old code: ``RCLLF-H003 sync_input_delay_unequal: ExactTime inputs have
    different link delays (sub_a_ 20000000 ns, sub_b_ 40000000 ns)``."""
    system = _generate(delays=(20_000_000, 40_000_000))
    edges = sorted((e.sub_callback, e.status, e.delay_ns)
                   for e in system.corr_edges if e.sub_node == "join")
    assert edges == [("cb_via_sub_a", "admitted", 20_000_000),
                     ("cb_via_sub_b", "admitted", 40_000_000)], edges
    assert _drain_order(emit_lf_system(system)) == ["cb_via_sub_a", "cb_via_sub_b"]


def _skew_warnings(recwarn, delays) -> list[str]:
    _generate(delays=delays)
    return [str(w.message) for w in recwarn if "sync_queue_skew" in str(w.message)]


def test_queue_skew_below_the_queue_size_does_not_warn(recwarn):
    """Writers every 50 ms with k = 1, queue 3. A skew of 100 ms lets input 0
    deliver ceil(100 / 50) = 2 messages before input 1's partner: 2 < 3."""
    assert _skew_warnings(recwarn, (0, 100_000_000)) == []


def test_queue_skew_at_the_queue_size_warns(recwarn):
    """A skew of 100 ms + 1 ns: ceil(100.000001 / 50) = 3 messages >= queue 3.
    The earlier input is the one with the smaller delay (here input 1)."""
    [msg] = _skew_warnings(recwarn, (100_000_001, 0))
    assert msg == (
        "Node 'join': RCLLF-H003 sync_queue_skew: ExactTime input sub_b_ arrives 100 ms "
        "before input sub_a_ (link delays sub_a_ 100000001 ns, sub_b_ 0 ns), and up to 3 of its messages "
        "arrive in that time, at least the queue size 3; the synchronizer can evict messages "
        "that a run without the delay difference would pair. Raise the queue size above 3 or "
        "give both inputs one delay")


def _drain_order(text: str) -> list[str]:
    start = text.index("reactor Join_DefaultGroup")
    block = text[start:text.index("\n}\n", start)]
    return re.findall(r"rcllf_corr_drain\(self, \d+, RID_\w+?_(cb_via_sub_[ab])", block)


def test_admitted_inputs_generate_with_input_zero_drained_first():
    system = _generate(delays=(0, 0))
    edges = [e for e in system.corr_edges if e.sub_node == "join"]
    assert [(e.status, e.delay_ns) for e in edges] == [("admitted", 0), ("admitted", 0)], edges
    assert _drain_order(emit_lf_system(system)) == ["cb_via_sub_a", "cb_via_sub_b"]


def test_reverse_drains_hook_swaps_the_declaration_order(monkeypatch):
    """``RCLLF_TEST_SYNC_REVERSE_DRAINS=1``: the converted-side falsification of
    the arrival-order check (plan output verification 3)."""
    monkeypatch.setenv("RCLLF_TEST_SYNC_REVERSE_DRAINS", "1")
    assert _drain_order(emit_lf_system(_generate(delays=(0, 0)))) == [
        "cb_via_sub_b", "cb_via_sub_a"]


def test_resolved_model_records_the_domain_and_input_delays():
    """``node:<fqn>#sync.message_filters`` carries policy, q, the inputs with
    their link delay and the library pins of mf-sync/2."""
    from colcon_lf.resolved_model.model import PROVENANCE_EXTRACTED, Record
    from colcon_lf.resolved_model.resolve import _sync_records

    def link(src, topic, ns):
        return Record(contract_id=f"link:{src}->join/{topic}#after_delay", property="after_delay",
                      subject={"kind": "link", "link": "topic", "src": src, "dst": "join",
                               "name": topic},
                      value=ns, unit="ns", provenance=PROVENANCE_EXTRACTED, evidence="t")

    node = _sync()
    [rec] = _sync_records("join", node, node.message_filters,
                          [link("src_a", "in0", 0), link("src_b", "in1", 0)])
    assert rec.contract_id == "node:join#sync.message_filters"
    assert rec.value == {
        "domain": "mf-sync/2", "member": "sync_", "policy": "ExactTime", "queue_size": 3,
        "callback": "cb",
        "inputs": [{"member": "sub_a_", "topic": "in0", "delay_ns": 0},
                   {"member": "sub_b_", "topic": "in1", "delay_ns": 0}],
        "library_pins": {"message_filters": "4.11.17", "rclcpp": "28.1.22"},
    }
    # An input no link of the system feeds has no delay (generation refuses it).
    [rec] = _sync_records("join", node, node.message_filters, [link("src_a", "in0", 0)])
    assert rec.value["inputs"][1]["delay_ns"] is None


def test_resolved_model_follows_the_remap_and_the_queue_parameter():
    """t3_split's fusion: input 0 subscribes ``/radar/range``,
    which the launch remaps to ``/radar/track``, and the queue size is the
    parameter ``queue_size`` (9 in the launch). Old code recorded the input's
    source topic with ``delay_ns: null`` and ``queue_size: null``."""
    import dataclasses

    from colcon_lf.resolved_model.model import PROVENANCE_EXTRACTED, Record
    from colcon_lf.resolved_model.resolve import _sync_records

    node = _sync()
    sync = dataclasses.replace(node.message_filters.synchronizers[0], queue_size=None,
                               queue_param="queue_size")
    node = dataclasses.replace(
        node, subscribers=[dataclasses.replace(node.subscribers[0], topic="/radar/range"),
                           node.subscribers[1]],
        message_filters=MessageFiltersInfo(synchronizers=[sync]))

    def rec(cid, prop, subject, value):
        return Record(contract_id=cid, property=prop, subject=subject, value=value,
                      provenance=PROVENANCE_EXTRACTED, evidence="t")

    links = [rec("link:tracker->join/radar/track#after_delay", "after_delay",
                 {"kind": "link", "link": "topic", "src": "tracker", "dst": "join",
                  "name": "/radar/track"}, 20_000_000),
             rec("link:src_b->join/in1#after_delay", "after_delay",
                 {"kind": "link", "link": "topic", "src": "src_b", "dst": "join",
                  "name": "in1"}, 40_000_000)]
    others = [rec("sub:join//radar/range#topic", "topic",
                  {"kind": "sub", "node": "join", "source": "/radar/range"}, "/radar/track"),
              rec("param:join/queue_size#value", "value",
                  {"kind": "param", "node": "join", "name": "queue_size"}, 9)]
    [r] = _sync_records("join", node, node.message_filters, links + others)
    assert r.value["queue_size"] == 9
    assert r.value["inputs"] == [
        {"member": "sub_a_", "topic": "/radar/track", "delay_ns": 20_000_000},
        {"member": "sub_b_", "topic": "in1", "delay_ns": 40_000_000}]


def test_inputs_declared_in_reverse_source_order_still_drain_input_zero_first(monkeypatch):
    """The subscriptions' source order is not the synchronizer's input order.

    Reactions follow ``node_info.callbacks``; a node that creates ``sub_b_``
    before ``sub_a_`` used to declare input 1's drain first, so at one tag
    input 1's samples reached the policy first, against the mf-sync/2 arrival
    order (tick + d, input, publish order) the oracle feeds.
    """
    real = _sync

    def flipped(policy="ExactTime"):
        node = real(policy)
        node.callbacks.reverse()
        assert [c.name for c in node.callbacks] == ["cb_via_sub_b", "cb_via_sub_a"]
        return node

    monkeypatch.setitem(globals(), "_sync", flipped)
    system = _generate(delays=(0, 0))
    assert _drain_order(emit_lf_system(system)) == ["cb_via_sub_a", "cb_via_sub_b"], (
        "input 1's drain is declared before input 0's")


def _corr_edge(cb: str, topic: str, pub: str, delay_ns: int, edge_id: int | None,
               reason: str | None = None):
    from colcon_lf.generation.lf_model import CorrEdge
    return CorrEdge(topic=topic, pub_node=pub, sub_node="join", pub_key=pub, sub_key="join",
                    delay_ns=delay_ns, status="admitted" if edge_id is not None else "legacy",
                    reason=reason, edge_id=edge_id, pub_topic=topic, sub_topic=topic,
                    pub_callbacks=["tick"], sub_callback=cb, role="local")


def test_fan_in_input_with_mixed_delays_refuses():
    """Two admitted edges into input 0 with delays 0 and 1 ms, input 1 at 1 ms.

    The old per-callback delay map kept the last edge's d (1 ms), so both
    inputs looked equal and the node generated with input 0's samples landing
    at two different offsets."""
    from colcon_lf.generation import lf_generator

    corr = lf_generator._node_corr_from_edges([
        _corr_edge("cb_via_sub_a", "in0", "src_a", 0, 0),
        _corr_edge("cb_via_sub_a", "in0", "src_c", 1_000_000, 1),
        _corr_edge("cb_via_sub_b", "in1", "src_b", 1_000_000, 2),
    ])["join"]
    with pytest.raises(ValueError, match=(
            r"RCLLF-H003 sync_input_delay_mixed: ExactTime input sub_a_ is fed by links with "
            r"different delays \(sub_a_ 0/1000000 ns, sub_b_ 1000000 ns\)")):
        lf_generator._check_sync_inputs(_sync(), corr)


def test_legacy_edge_next_to_an_admitted_one_refuses():
    """Input 0 has an admitted edge and a legacy one (``transient_local``).

    The old check only asked whether the callback had any admitted edge, so the
    legacy publisher's samples reached the policy in wall-clock order."""
    from colcon_lf.generation import lf_generator

    corr = lf_generator._node_corr_from_edges([
        _corr_edge("cb_via_sub_a", "in0", "src_a", 0, 0),
        _corr_edge("cb_via_sub_a", "in0", "src_c", 0, None, reason="transient_local"),
        _corr_edge("cb_via_sub_b", "in1", "src_b", 0, 1),
    ])["join"]
    with pytest.raises(ValueError, match=(
            r"RCLLF-H003 sync_input_legacy:transient_local: ExactTime input sub_a_ is not an "
            r"admitted correspondence edge")):
        lf_generator._check_sync_inputs(_sync(), corr)


def test_legacy_twin_subscription_on_the_topic_does_not_refuse_an_admitted_input():
    """A second subscription of the node on ``in0`` is legacy (no callback on
    the edge, so its reason is kept per topic); the sync input's own edge is
    admitted, and a fan-in group is admitted or refused as a unit."""
    from colcon_lf.generation import lf_generator

    corr = lf_generator._node_corr_from_edges([
        _corr_edge("cb_via_sub_a", "in0", "src_a", 0, 0),
        _corr_edge("", "in0", "src_a", 0, None, reason="subscriber_callback"),
        _corr_edge("cb_via_sub_b", "in1", "src_b", 0, 1),
    ])["join"]
    assert corr.legacy_topic_reasons == {"in0": "subscriber_callback"}
    lf_generator._check_sync_inputs(_sync(), corr)
