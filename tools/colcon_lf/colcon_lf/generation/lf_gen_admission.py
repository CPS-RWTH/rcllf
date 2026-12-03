# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Correspondence admission of the LF generator.

Concern: which topic links become correspondence edges: the refusal reasons
of one link, edge construction, unused-input-period and causality-loop
refusals, the per-node correspondence plan built from the admitted edges, and
the federated plan (``plan_federated_corr``). Split out of ``lf_generator``;
``lf_generator`` re-exports every name.
"""

from __future__ import annotations

import dataclasses
import os
import warnings
from collections import Counter

from colcon_lf.comm_analysis.endpoints import endpoint_key_map
from colcon_lf.comm_analysis.models import SystemCommunication, TopicConnection
from colcon_lf.generation.lf_model import CorrEdge
from colcon_lf.exec_config.connections import LinkDelays
from colcon_lf.exec_config.resolve import CorrBoundsConfig
from colcon_lf.generation.node_identity import NodeIdentity, build_node_identities
from colcon_lf.graph.models import SystemGraph
from colcon_lf.node_analysis.models import (
    CallbackInfo,
    NodeInfo,
    PublisherInfo,
    SubscriberInfo,
)
from colcon_lf.generation.lf_gen_common import (
    DEFAULT_AFTER_DELAY_NS,
    _NodeCorr,
    _match_endpoint_infos,
)
from colcon_lf.generation.lf_gen_fan_in import _judge_fan_in_group
from colcon_lf.generation.lf_gen_reactions import (
    _timers_first,
    _build_srv_maps,
)
from colcon_lf.generation.lf_gen_sizing import _size_corr_edges
from colcon_lf.generation.lf_gen_xfed import (
    XfedContext,
    _xfed_refusal,
    xfed_zero_link,
    xfed_flush,
)


def _link_delay_ns(tc: TopicConnection, after_delay_ns: int | None) -> int:
    """The after-delay ``_build_connections`` puts on a topic link."""
    if tc.after_delay_ns is not None:
        return tc.after_delay_ns
    if after_delay_ns is not None:
        return after_delay_ns
    return DEFAULT_AFTER_DELAY_NS


def _callback_reaction_kind(node: NodeInfo, cb: CallbackInfo) -> str | None:
    """Kind ``_build_reactions`` gives *cb*'s reaction, None if it gets none."""
    kind = None
    if any(t.callback == cb.name for t in node.timers):
        kind = "timer"
    if any(s.callback == cb.name for s in node.subscribers):
        kind = "sub"
    if kind is None:
        return None
    if kind != "timer":
        return kind  # a subscription sender keeps kind sub (O1-1)
    async_srvs = _build_srv_maps(node).async_client_services
    if any(s in async_srvs for s in cb.service_clients_used):
        kind = "srv_send"
    if cb.action_clients_used:
        kind = "action_goal_send"
    return kind


def _runs_inside_reactions(
    node: NodeInfo, cb: CallbackInfo, topic: str, _seen: tuple[str, ...] = (),
) -> bool:
    """True when helper *cb* runs only inside timer or subscription reactions.

    Every caller the analysis lists (``CallbackInfo.callers``,
    None when the set is not closed) is a timer or subscription callback that
    also lists *topic*, or another such helper. An unknown or empty caller
    set, a caller that is not a callback of the node, a cycle, or a helper
    that sends a request or a goal is refused.
    """
    if not cb.callers or cb.service_clients_used or cb.action_clients_used:
        return False
    by_name = {c.name: c for c in node.callbacks}
    seen = (*_seen, cb.name)
    for name in cb.callers:
        caller = by_name.get(name)
        if caller is None or name in seen or topic not in caller.publishers_used:
            return False
        kind = _callback_reaction_kind(node, caller)
        if kind is None:
            if not _runs_inside_reactions(node, caller, topic, seen):
                return False
        elif kind not in ("timer", "sub"):
            return False
    return True


def _tf2_static_edge(edge: CorrEdge, pub: NodeInfo, pub_info: PublisherInfo,
                     sub_info: SubscriberInfo) -> bool:
    """A /tf_static edge from a tf2 StaticTransformBroadcaster to the admitted
    TransformListener's input.

    Both endpoints are transient_local by tf2_ros's own QoS. Durability
    matters only for a reader that joins after a write: then DDS replays
    history that no publish at a tag produced. Here both nodes are
    constructed before tag 0 and the admission below still requires the
    broadcaster to publish only inside reactions, so every sample the
    listener takes is one publish at one tag, as on a volatile edge.
    """
    if edge.topic != "/tf_static" or not getattr(sub_info, "tf2_listener", None):
        return False
    tf2 = getattr(pub, "tf2", None)
    return tf2 is not None and any(
        b.static and b.member == pub_info.member_variable for b in tf2.broadcasters)


def _replays_constructor_sample(pub_info: PublisherInfo, sub_info: SubscriberInfo) -> bool:
    """A sample *pub_info*'s node publishes in its constructor, before LF time
    starts, that stock ROS 2 hands to the transient_local *sub_info* when it
    matches. The subscription takes it at the start tag. Only a KeepLast(1)
    publisher is replayed; a deeper history is refused (RCLLF-H018).
    """
    from colcon_lf.features.modules.transient_local_replay import replayable

    return (pub_info.qos_durability == "transient_local"
            and sub_info.qos_durability == "transient_local"
            and not getattr(sub_info, "tf2_listener", None)
            and getattr(pub_info, "published_in_constructor", False)
            and replayable(pub_info))


def _corr_refusal(
    edge: CorrEdge,
    pub: NodeInfo | None,
    sub: NodeInfo | None,
    *,
    federated: bool,
    admitted_subs: set[tuple[str, str]],
    sub_info: SubscriberInfo | None = None,
    pub_scope: NodeIdentity | None = None,
    sub_scope: NodeIdentity | None = None,
) -> str | None:
    """Generation-stage admission of one topic edge (D1). None = admitted.

    Fills the edge's node-local topics and callbacks when they resolve.
    *sub_info* picks one of twin subscriptions (``_twin_subscriptions``).
    """
    if pub is None or sub is None:
        return "unknown_node"
    # Resolve the node-local endpoints first, also for edges refused below:
    # a legacy edge must keep its topic's stub port alive.
    pub_infos = _match_endpoint_infos(edge.topic, pub.publishers, pub_scope)
    sub_infos = [sub_info] if sub_info is not None else _match_endpoint_infos(
        edge.topic, sub.subscribers, sub_scope)
    if len(pub_infos) == 1:
        edge.pub_topic = pub_infos[0].topic
    if len(sub_infos) == 1:
        edge.sub_topic = sub_infos[0].topic
        edge.listed_sub_callback = sub_infos[0].callback
        edge.sub_reliability = sub_infos[0].qos_reliability or ""
        edge.sub_depth = sub_infos[0].qos_depth
    elif sub_infos:
        # Twins left ambiguous. The binding cannot tell
        # them apart at startup, so the row carries the weakest QoS the
        # analysis saw on any of them (a hazard it saw is not repeated). Every
        # twin matched the graph topic, so twins spelled differently ("data",
        # "/data") leave sub_topic empty and the binding resolves the graph topic.
        if len({i.topic for i in sub_infos}) == 1:
            edge.sub_topic = sub_infos[0].topic
        rels = [i.qos_reliability or "" for i in sub_infos]
        edge.sub_reliability = "best_effort" if "best_effort" in rels else rels[0]
        depths = [i.qos_depth for i in sub_infos]
        edge.sub_depth = 1 if 1 in depths else depths[0]
    if federated:
        return "federated"
    if len(pub_infos) != 1 or len(sub_infos) != 1:
        return "ambiguous_endpoint"
    pub_info, sub_info = pub_infos[0], sub_infos[0]
    # A lifecycle node's edges are admitted. The binding binds a
    # lifecycle publisher whenever the node creates it (``pub_rebind``).
    # A lifecycle subscription made or reset in a hook is a
    # deferred binding (``sub_rebind``): the binding admits every reader the
    # node creates for it as a new generation, or refuses it with a typed
    # error when it cannot prove which twin the reader is. Every twin of such
    # a subscription is deferred too, so the run-time handle count of a twin
    # never meets a reader the node has not made yet.
    topic_subs = _match_endpoint_infos(edge.topic, sub.subscribers, sub_scope) or [sub_info]
    rebind = bool(sub.is_lifecycle and any(
        i.created_in != "constructor" or i.destroyed_in is not None for i in topic_subs
    ))
    if rebind and len(topic_subs) > 1:
        # No mechanism proves which twin a re-created
        # reader is, so the binding refuses it (rebind_identity). Twins the
        # analysis sees, one listing each, stay legacy here
        # instead of being admitted for a refusal at run time.
        return "ambiguous_endpoint"
    edge.sub_rebind = rebind
    edge.pub_rebind = bool(pub.is_lifecycle or getattr(pub_info, "is_lifecycle", False))
    # W3 slice S3: the binding classifies a serialized publish as
    # UNSUPPORTED_API, so such an edge would never reconcile.
    if getattr(pub_info, "serialized_publish", False):
        return "unsupported_api"
    if ("transient_local" in (pub_info.qos_durability, sub_info.qos_durability)
            and not _tf2_static_edge(edge, pub, pub_info, sub_info)):
        edge.replay = _replays_constructor_sample(pub_info, sub_info)
        if edge.replay:
            edge.note = ("the publisher's constructor sample is replayed to the "
                         "subscription at the start tag")
        return "transient_local"
    pub_cbs = [cb for cb in pub.callbacks if pub_info.topic in cb.publishers_used]
    # A member helper publishes inside the reactions that call it,
    # and the analysis folds its topics into theirs, so it is left out when
    # every call into it comes from a timer or subscription callback.
    pub_cbs = [
        cb for cb in pub_cbs
        if _callback_reaction_kind(pub, cb) is not None
        or not _runs_inside_reactions(pub, cb, pub_info.topic)
    ]
    # A message_filters synchronizer callback
    # runs only synchronously inside its inputs' rclcpp callbacks, which the
    # analysis models as the <cb>_via_<member> subscription callbacks
    # (message_filters_scan.py). Its publications belong to the dispatched
    # input activation, so it is not a publishing callback of its own.
    folded = {s.sync_callback for s in pub.subscribers if s.sync_callback}
    pub_cbs = [cb for cb in pub_cbs if cb.name not in folded]
    if not pub_cbs:
        return "publisher_callback"
    if any(_callback_reaction_kind(pub, cb) not in ("timer", "sub") for cb in pub_cbs):
        return "publisher_callback_kind"
    # Several publishing callbacks share the edge's one port only
    # when they run in one LF reactor, whose reactions LF serializes in
    # priority order; that order is the records' (and the ordinals') order.
    if len({_callback_reactor(pub, cb.name) for cb in pub_cbs}) != 1:
        return "publisher_callback_split"
    edge.pub_callbacks = [cb.name for cb in pub_cbs]
    sub_cb = next((cb for cb in sub.callbacks if cb.name == sub_info.callback), None)
    if sub_cb is None or _callback_reaction_kind(sub, sub_cb) != "sub":
        return "subscriber_callback"
    # A subscription callback that sends a request or goal keeps kind sub
    # (O1-1) but stays legacy: the drain writes its stub ports once per drain,
    # not once per request sent, so the server took a request that did not
    # exist on every message without one (review round 5, range_guard run:
    # request_shortfalls=43 for 14 requests in 56 messages).
    if sub_cb.service_clients_used or sub_cb.action_clients_used:
        return "subscriber_callback"
    edge.sub_callback = sub_cb.name
    if (edge.sub_node, sub_cb.name) in admitted_subs:
        return "duplicate_subscription"
    if edge.pub_node == edge.sub_node and {
        _callback_reactor(pub, cb.name) for cb in pub_cbs
    } != {_callback_reactor(sub, sub_cb.name)}:
        # A self edge has no corr_e link (it would be a zero-delay
        # cycle), its publishing reactions schedule the drain action instead,
        # and a reaction schedules only actions of its own reactor. So the
        # subscription must share the publishers' one reactor (the rule).
        return "self_loop_split"
    return None


def _twin_subscriptions(
    topic: str, sub: NodeInfo | None, listed: int, scope: NodeIdentity | None = None,
) -> list[SubscriberInfo | None]:
    """The subscription each of *listed* edges into *sub* on *topic* belongs to.

    ``map_communication`` lists a node once per subscription on a topic, so a
    node with two subscriptions on it (twins) is *listed* twice.
    The i-th listing gets the i-th subscription when provenance tells them
    apart, that is when each has its own callback and so its own RID, by
    which the binding picks the subscription handle (W3 S3). Otherwise
    every entry is ``None`` and ``_corr_refusal`` refuses ``ambiguous_endpoint``.
    """
    if sub is None or listed < 2:
        return [None] * listed
    infos = _match_endpoint_infos(topic, sub.subscribers, scope)
    callbacks = [i.callback for i in infos]
    if len(infos) != listed or "" in callbacks or len(set(callbacks)) != len(callbacks):
        return [None] * listed
    return list(infos)


def _callback_reactor(node: NodeInfo, cb_name: str) -> tuple[str, ...]:
    """The sub-reactor ``_build_reactor_with_groups`` places *cb_name* in.

    One per MutuallyExclusive group (the default group included), one per
    callback of a Reentrant group.
    """
    group = "default_group"
    for trig in (*node.timers, *node.subscribers):
        if trig.callback == cb_name:
            group = trig.callback_group or "default_group"
            break
    kinds = {g.name: g.type for g in node.callback_groups}
    if kinds.get(group) == "Reentrant":
        return (group, cb_name)
    return (group,)


def _build_corr_edges(
    communication: SystemCommunication,
    nodes: dict[str, NodeInfo],
    *,
    after_delay_ns: int | None,
    runtime_to_key: dict[str, str],
    binding_keys: dict[str, str],
    link_delays: LinkDelays | None = None,
    federated: bool = False,
    bounds: CorrBoundsConfig | None = None,
    timer_period_overrides: dict[str, dict[str, float]] | None = None,
    xfed: XfedContext | None = None,
    scopes: dict[str, NodeIdentity] | None = None,
    reaction_order: dict[str, str] | None = None,
) -> tuple[list[CorrEdge], dict[str, _NodeCorr]]:
    """Topic edge table in ``_build_connections`` order (D1).

    With *xfed* the table is the whole federated system's: an
    edge between two federates gets role ``cross``, its federate link's
    after as its delay, and the cross-federate refusals of ``_xfed_refusal``.

    Admitted edges get dense ids from 0 in that order. A topic's stub port is
    dropped only where no legacy edge still needs it. An edge whose retention
    and carrier bounds cannot be computed from the schedule is refused
    (``_size_corr_edges``).

    The edges of a topic into one subscription (one subscriber
    listing, so one twin) form a fan-in group, judged as a unit at the
    position of its first edge: a member refused for any reason keeps it and
    the others get ``fan_in_member_refused``, and a group of two or more
    can also be refused as a whole (``_fan_in_refusal``). A node listed once
    per publisher is a member on its first listing only; a repeat
    listing is judged on its own, as before, and never admitted alone next
    to its refused group.
    """
    scopes = scopes or {}
    edges: list[CorrEdge] = []
    admitted_subs: set[tuple[str, str]] = set()
    next_id = 0
    groups = 0

    def judge(edge: CorrEdge, sub_info: SubscriberInfo | None, cross: bool) -> str | None:
        reason = _corr_refusal(
            edge, nodes.get(edge.pub_node), nodes.get(edge.sub_node),
            federated=federated, admitted_subs=admitted_subs, sub_info=sub_info,
            pub_scope=scopes.get(edge.pub_node), sub_scope=scopes.get(edge.sub_node),
        )
        if reason is None and cross:
            reason = _xfed_refusal(edge, nodes[edge.pub_node], xfed)
        # LF allows zero-delay feedback loops as long as there is no causality
        # loop, so an edge is never refused for closing a loop. An
        # in-process d = 0 edge deliver at its publication tag, its port
        # triggering the reaction that runs the callback, so a loop of such
        # edges on which every subscription publishes onward into the loop at
        # that tag is a causality loop. ``_refuse_causality_loops`` makes that
        # a generation error, as lfc does, and adds no implicit microstep.
        return reason

    for tc in communication.topics:
        delay = _link_delay_ns(tc, after_delay_ns)
        pub_keys = [runtime_to_key.get(p, p) for p in tc.publishers]
        listed = Counter(runtime_to_key.get(s, s) for s in tc.subscribers)
        # The twin assignment is one per subscriber listing, built once and
        # reused for every publisher listing. A node with two publishers on the
        # topic is listed twice in pub_keys, and each of its passes walks the
        # same subscriber listings (its repeat edges then refuse as
        # duplicate_subscription).
        twins = {
            k: _twin_subscriptions(tc.topic, nodes.get(k), n, scopes.get(k))
            for k, n in listed.items()
        }
        # (edge, slot, subscription, cross, first listing of its publisher in the slot)
        rows: list[tuple[CorrEdge, tuple[str, int], SubscriberInfo | None, bool, CorrEdge | None]] = []
        members: dict[tuple[str, int], list[int]] = {}  # slot -> member rows
        for pub_key in pub_keys:
            if pub_key not in nodes:
                continue
            seen: Counter[str] = Counter()
            for sub_node in tc.subscribers:
                sub_key = runtime_to_key.get(sub_node, sub_node)
                if sub_key not in nodes:
                    continue
                slot = (sub_key, seen[sub_key])
                sub_info = twins[sub_key][seen[sub_key]]
                seen[sub_key] += 1
                cfg = link_delays.get(tc.topic, pub_key, sub_key) if link_delays else None
                edge = CorrEdge(
                    topic=tc.topic, pub_node=pub_key, sub_node=sub_key,
                    pub_key=binding_keys.get(pub_key, pub_key),
                    sub_key=binding_keys.get(sub_key, sub_key),
                    delay_ns=cfg.ns if cfg else delay,
                )
                cross = xfed is not None and xfed.federate(pub_key) != xfed.federate(sub_key)
                if cross:
                    edge.role = "cross"
                    edge.link_ports = xfed.link_ports(edge, sub_info, scopes)
                    # The in-process delay unless an override names the link.
                    edge.delay_ns = xfed.link_after_ns(*edge.link_ports, edge.delay_ns)
                slot_rows = members.setdefault(slot, [])
                first = next((rows[i][0] for i in slot_rows if rows[i][0].pub_node == pub_key), None)
                if first is None:
                    slot_rows.append(len(rows))
                rows.append((edge, slot, sub_info, cross, first))
        judged: set[tuple[str, int]] = set()
        for edge, slot, sub_info, cross, first in rows:
            if first is not None:
                reason = judge(edge, sub_info, cross)
                if reason is None and first.status != "admitted":
                    # The reader is shared with the refused group's members.
                    reason, edge.note = first.reason, first.note
                if reason is not None:
                    edge.reason = reason
            elif slot not in judged:
                judged.add(slot)
                group = [(rows[i][0], rows[i][2], rows[i][3]) for i in members[slot]]
                # A member node with two publisher objects
                # on the topic would put two writers under one rank.
                shared = [e.pub_node for e, _, _ in group if len(_match_endpoint_infos(
                    e.topic, nodes[e.pub_node].publishers, scopes.get(e.pub_node))) > 1]
                if _judge_fan_in_group(group, judge, nodes, groups, shared=shared):
                    groups += 1
                    for member, _, _ in group:
                        member.status, member.edge_id = "admitted", next_id
                        next_id += 1
                        admitted_subs.add((member.sub_node, member.sub_callback))
            edges.append(edge)

    _size_corr_edges(
        edges, nodes, communication,
        bounds=bounds or CorrBoundsConfig(),
        runtime_to_key=runtime_to_key,
        timer_period_overrides=timer_period_overrides or {},
        scopes=scopes,
    )
    _refuse_causality_loops(edges, nodes, reaction_order,
                            zero_cross=xfed is not None and not xfed.decentralized)
    if xfed is not None:
        _warn_cross_federate_join_spill(edges, xfed)
    refused = [e for e in edges if e.status != "admitted"]
    # The whole-system pass of a federated build (federated, no xfed) only
    # names the system and refuses every edge as "federated". The system
    # admission of plan_federated_corr (xfed set) is the one that counts.
    naming_pass = federated and xfed is None
    if bounds is not None and bounds.require_admitted and refused and not naming_pass:
        # The system's determinism claim needs every edge.
        raise ValueError(
            "require_admitted: refused topic edge(s) "
            + "; ".join(f"{e.topic} {e.pub_node} -> {e.sub_node}: {e.reason}" for e in refused)
        )
    if bounds is not None and bounds.require_admitted and not naming_pass:
        _refuse_unused_input_periods(edges, nodes, bounds)
    return edges, _node_corr_from_edges(edges)


def _refuse_unused_input_periods(
    edges: list[CorrEdge], nodes: dict[str, NodeInfo], bounds: CorrBoundsConfig,
) -> None:
    """Fail on a ``min_input_period_ms`` that sizes no bound.

    The binding checks only the declarations a bound was sized from (they are
    what ``register_min_input_period`` emits), so any other declaration reads
    like a contract nobody enforces. Under ``require_admitted`` that is a
    generation error naming the node, the topic and why it sizes nothing.
    """
    used = {
        key for e in edges if e.status == "admitted"
        for key in e.bound_inputs.get("min_input_periods_ns", {})
    }
    problems = []
    for (node_key, topic), period in sorted(bounds.min_input_period_ms.items()):
        if f"{node_key}:{topic}" in used:
            continue
        node = nodes.get(node_key)
        if node is None:
            why = "no node of that key is in the system"
        elif not any(sub.topic == topic for sub in node.subscribers):
            why = "the node has no subscription on that topic"
        else:
            why = ("no admitted correspondence edge is sized from this input, so the "
                   "binding would never check it")
        problems.append(f"{node_key}:{topic} (min_input_period_ms={period}): {why}")
    if problems:
        raise ValueError(
            "require_admitted: min_input_period_ms declaration(s) size no bound; "
            + "; ".join(problems)
        )


def _node_corr_from_edges(edges: list[CorrEdge]) -> dict[str, _NodeCorr]:
    """Per-node ports and reactions of the admitted edges of one process.

    An egress edge has only its publisher here, an ingress edge
    only its subscriber. A topic's stub port goes only where no legacy edge,
    local or cross-federate, still needs it.
    """
    node_corr: dict[str, _NodeCorr] = {}
    legacy_pub = {(e.pub_node, e.pub_topic) for e in edges if e.edge_id is None}
    legacy_sub = {(e.sub_node, e.sub_topic) for e in edges if e.edge_id is None}
    for e in edges:
        if e.edge_id is None:
            # An edge refused before subscriber matching has no sub_callback
            # yet; its listed subscription still carries the real reason.
            cb = e.sub_callback or e.listed_sub_callback
            if e.role != "egress" and cb:
                sc = node_corr.setdefault(e.sub_node, _NodeCorr())
                sc.legacy_reasons.setdefault(cb, e.reason or "legacy")
                if e.replay and e.role == "local":
                    sc.replay_subs.add(cb)
            elif e.role != "egress" and e.sub_topic:
                sc = node_corr.setdefault(e.sub_node, _NodeCorr())
                sc.legacy_topic_reasons.setdefault(e.sub_topic, e.reason or "legacy")
            continue
        if e.role != "ingress":
            pc = node_corr.setdefault(e.pub_node, _NodeCorr())
            for cb_name in e.pub_callbacks:
                pc.pub_edges.setdefault(cb_name, []).append(e.edge_id)
            if (e.pub_node, e.pub_topic) not in legacy_pub:
                pc.dropped_pub_topics.add(e.pub_topic)
            if e.role == "egress":
                pc.remote.add(e.edge_id)
                if not e.xfed_flush:
                    pc.zero.add(e.edge_id)
                pc.egress_close.setdefault(e.pub_callbacks[0], []).append(e.edge_id)
        if e.role != "egress":
            sc = node_corr.setdefault(e.sub_node, _NodeCorr())
            members = sc.sub_members.setdefault(e.sub_callback, [])
            members.append(e.edge_id)
            members.sort()
            sc.sub_edges[e.sub_callback] = members[0]
            sc.sub_delays.setdefault(e.sub_callback, set()).add(e.delay_ns or 0)
            if (e.sub_node, e.sub_topic) not in legacy_sub:
                sc.dropped_sub_topics.add(e.sub_topic)
            if e.role == "ingress":
                sc.remote.add(e.edge_id)
            if e.pub_node == e.sub_node and e.role == "local":
                sc.local.add(e.edge_id)
            e.same_tag = corr_same_tag(e)
            if e.same_tag:
                sc.same_tag.add(e.edge_id)
    return node_corr


def local_split_drain() -> bool:
    """Escape to the earlier in-process receiver, kept for one release.

    ``RCLLF_LOCAL_SPLIT_DRAIN=1`` at generation time gives every in-process
    d = 0 member its own arrive reaction that wakes the drain one microstep
    later, (t, m + 1).
    """
    return os.environ.get("RCLLF_LOCAL_SPLIT_DRAIN", "") == "1"


def corr_same_tag(e: CorrEdge) -> bool:
    """The first record of *e* is dispatched at its publication tag.

    An admitted edge with both ends in this process on two nodes, d = 0 and an
    immediate join. A self edge has no port, a deferred join
    releases at t + T and d > 0 at (t + d, 0): those keep the
    drain wake. A cross-federate edge has no arrive either way: its drain
    takes the link's port as a trigger, at (t, m) over a plain
    centralized d = 0 link or (t, m + 1) over a decentralized
    `after 0`.
    Fan-in admission forces one delay, one locality and no self
    member, so a group is same-tag as a unit.
    """
    return (
        e.edge_id is not None and e.role == "local" and e.pub_node != e.sub_node
        and (e.delay_ns or 0) == 0 and not e.deferred and not local_split_drain()
    )


def _feeds_topic(
    node: NodeInfo | None, sub_callback: str | None, topic: str, timers_first: bool,
) -> bool:
    """Whether a delivery to *sub_callback* reaches *node*'s *topic* output at its tag.

    LF makes a reaction depend on the reactions declared
    before it in its reactor (``_build_reactions``, ``reaction_order``), so an
    input that triggers the subscription reaction reaches an output port at
    the same tag exactly when that reaction, or one declared after it in the
    same reactor, writes the port. That is lfc's causality graph. A callback
    that only stores (a latch) declared after every reaction that publishes
    *topic* does not reach it: the stored message is read by a later tag.

    Callback groups split a node over sub-reactors (``_callback_reactor``) and
    lfc adds no dependency between two reactors, so only the subscription's
    own sub-reactor counts. A node with message_filters inputs gets extra BNA
    and sync reactions and is treated as feeding through, as is an unknown
    node or callback.
    """
    if node is None or not sub_callback:
        return True
    mf = node.message_filters
    if mf is not None and (mf.synchronizers or mf.unsupported):
        return True
    reacting = [cb for cb in node.callbacks if _callback_reaction_kind(node, cb) is not None]
    timer_rank = 0 if timers_first else 1

    def rank(cb: CallbackInfo) -> int:
        return timer_rank if _callback_reaction_kind(node, cb) == "timer" else 1 - timer_rank

    ordered = sorted(reacting, key=rank)  # stable, as _build_reactions
    names = [cb.name for cb in ordered]
    if sub_callback not in names:
        return True
    home = _callback_reactor(node, sub_callback)
    return any(
        topic in cb.publishers_used and _callback_reactor(node, cb.name) == home
        for cb in ordered[names.index(sub_callback):]
    )


def _causality_loops(
    edges: list[CorrEdge], nodes: dict[str, NodeInfo],
    reaction_order: dict[str, str] | None, *, zero_cross: bool = False,
) -> list[list[CorrEdge]]:
    """The causality loops among the same-tag edges, each a sorted edge list.

    A same-tag edge (``corr_same_tag``) delivers at its
    publication tag: its port triggers the reaction that runs the subscriber's
    callback. Edge *a* leads into edge *b* when *b* leaves *a*'s subscriber
    and *a*'s delivery reaches *b*'s topic at the same tag (``_feeds_topic``).
    A cycle of that relation is a causality loop, a reaction cycle lfc rejects
    ("Cyclic dependency"). Every other edge breaks a loop: d > 0, a deferred
    join, a legacy link or a decentralized cross-federate link (an LF
    ``after`` connection) and an edge with a split arrive (declared last, its
    only effect is an action). With *zero_cross* (centralized coordination)
    an admitted d = 0 cross-federate edge with an immediate join
    is a plain zero-delay connection whose port triggers the subscriber's
    drain at the publication tag, so it is a candidate too: a loop is then
    refused on every split exactly when it is refused in one process.
    The result is the strongly connected components of more than one edge.
    """
    cand = [e for e in edges if corr_same_tag(e) or (
        zero_cross and e.role == "cross" and e.edge_id is not None
        and (e.delay_ns or 0) == 0 and not e.deferred)]
    succ: dict[int, list[int]] = {}
    for i, a in enumerate(cand):
        node = nodes.get(a.sub_node)
        tf = _timers_first(reaction_order, a.sub_node)
        # ``publishers_used`` holds node-local names: compare *b*'s publisher
        # name as the node declared it, not the namespace- and remap-resolved
        # ``b.topic``, or a relative or remapped publisher never matches.
        succ[i] = [j for j, b in enumerate(cand)
                   if b.pub_node == a.sub_node
                   and _feeds_topic(node, a.sub_callback, b.pub_topic or b.topic, tf)]
    # Tarjan's strongly connected components, iterative.
    index: dict[int, int] = {}
    low: dict[int, int] = {}
    on_stack: set[int] = set()
    stack: list[int] = []
    comps: list[list[int]] = []
    counter = 0
    for root in range(len(cand)):
        if root in index:
            continue
        work = [(root, 0)]
        while work:
            v, k = work.pop()
            if k == 0:
                index[v] = low[v] = counter
                counter += 1
                stack.append(v)
                on_stack.add(v)
            if k < len(succ[v]):
                work.append((v, k + 1))
                w = succ[v][k]
                if w not in index:
                    work.append((w, 0))
                elif w in on_stack:
                    low[v] = min(low[v], index[w])
                continue
            if low[v] == index[v]:
                comp = []
                while True:
                    w = stack.pop()
                    on_stack.discard(w)
                    comp.append(w)
                    if w == v:
                        break
                comps.append(comp)
            if work:
                parent = work[-1][0]
                low[parent] = min(low[parent], low[v])
    loops = [sorted((cand[i] for i in comp), key=lambda e: (e.topic, e.pub_node, e.sub_node))
             for comp in comps if len(comp) > 1]
    return sorted(loops, key=lambda loop: [(e.topic, e.pub_node, e.sub_node) for e in loop])


def _ms(ns: int) -> str:
    return f"{ns / 1_000_000:g} ms"


def _warn_cross_federate_join_spill(edges: list[CorrEdge], xfed: XfedContext) -> None:
    """Warn when a blocking join's stall can push the other direction past its cutoffs.

    A blocking join on an admitted cross-federate edge x waits for an absent
    sample until its cutoff, and while it waits it holds every reaction of
    its subscriber's federate F. A publication of F at the release tag t of x
    then leaves F physically at t + T_x or later, while the cutoff of an
    admitted edge y that F publishes on counts from the tag: t + d_y + T_y.
    So a loss on x turns y's samples ``NOT_READY`` at their joins, counted
    ``late`` in the receiver's reconcile summary (late = lost + reported),
    whenever T_x > T_y + d_y. This extends the
    loop-slack rule (``cycle_slack_below_timeout``) to cross-federate loops:
    the check walks the admitted cross-federate edges as a federate graph and
    looks at every y leaving F whose subscriber federate reaches x's publisher
    federate again, so x and y lie on one cycle through the federation link.
    A deferred join never holds its federate and is skipped. A warning, not a
    refusal: a config may accept the spill.
    """
    cross = [e for e in edges if e.status == "admitted" and e.role == "cross"]
    fed = xfed.federate
    succ: dict[str | None, set[str | None]] = {}
    for e in cross:
        succ.setdefault(fed(e.pub_node), set()).add(fed(e.sub_node))

    def reaches(src: str | None, dst: str | None) -> bool:
        seen, todo = {src}, [src]
        while todo:
            f = todo.pop()
            if f == dst:
                return True
            for g in succ.get(f, ()):
                if g not in seen:
                    seen.add(g)
                    todo.append(g)
        return False

    for x in sorted(cross, key=lambda e: (e.topic, e.pub_node, e.sub_node)):
        if x.deferred:
            continue
        held, back_to = fed(x.sub_node), fed(x.pub_node)
        late = sorted(
            (y for y in cross
             if fed(y.pub_node) == held and reaches(fed(y.sub_node), back_to)
             and x.timeout_ns > y.timeout_ns + max(0, y.delay_ns or 0)),
            key=lambda e: (e.timeout_ns + max(0, e.delay_ns or 0), e.topic, e.pub_node, e.sub_node))
        if not late:
            continue
        ys = ", ".join(f"{y.label()} T = {_ms(y.timeout_ns)} + d = {_ms(max(0, y.delay_ns or 0))}"
                       for y in late)
        warnings.warn(
            f"federation: a loss on blocking edge {x.label()} holds federate {held} for its "
            f"T = {_ms(x.timeout_ns)}, longer than the slack T + d of the admitted edge(s) "
            f"{held} publishes on in the other direction of the cycle through federate "
            f"{back_to}: {ys}. Their samples published during the stall leave {held} after "
            f"their cutoffs (NOT_READY at the join, counted late in the receiver's "
            f"reconcile summary). Rule: on an admitted cycle through a "
            f"federation link, the T of a blocking edge is at most the smallest T + d of the "
            f"admitted edges leaving its subscriber's federate; raise those maxwait_ms "
            f"to at least {_ms(x.timeout_ns)} or lower this one",
            UserWarning, stacklevel=2,
        )


def _refuse_causality_loops(
    edges: list[CorrEdge], nodes: dict[str, NodeInfo],
    reaction_order: dict[str, str] | None, *, zero_cross: bool = False,
) -> None:
    """Fail generation on a zero-delay causality loop, as lfc does.

    Owner ruling 2026-11-05, after Edward Lee: "LF allows zero-delay feedback
    loops as long as there is no causality loop." A loop on which some
    subscription does not publish onward into the loop at its tag (it only
    stores) is admitted and every edge delivers at the publication tag. A
    loop on which every one does (``_causality_loops``) is refused here, with
    the links named. No implicit microstep: the user breaks the loop with a
    logical delay on one link. The execution config has no per-link knob for
    an explicit microstep delay (LF ``after 0``), so the message names d > 0.
    """
    loops = _causality_loops(edges, nodes, reaction_order, zero_cross=zero_cross)
    if not loops:
        return
    parts = []
    for loop in loops:
        links = ", ".join(f"{e.topic} ({e.pub_node} -> {e.sub_node})" for e in loop)
        parts.append(f"[{links}]")
    first = loops[0][0]
    raise ValueError(
        "zero-delay causality loop: the d = 0 link(s) "
        + "; ".join(parts)
        + " form a loop on which every subscription callback publishes onward into the "
        "loop at the tag it receives, so no reaction of the loop can run first (lfc: "
        "Cyclic dependency). LF allows a zero-delay feedback loop only when it has no "
        "causality loop, and rcllf adds no implicit microstep. Give one link of the loop "
        "a logical delay d > 0 in execution.yaml, for example connections: "
        f"{first.topic}: links: \"{first.pub_node} -> {first.sub_node}\": after_delay: "
        "\"1 msec\" (with reason and source)."
    )


def plan_federated_corr(
    graph: SystemGraph,
    *,
    federate_names: list[str],
    xfed: XfedContext,
    after_delay_ns: int | None,
    binding_keys: dict[str, str],
    peer_fqn: dict[str, str],
    bounds: CorrBoundsConfig | None = None,
    timer_period_overrides: dict[str, dict[str, float]] | None = None,
    link_delays: LinkDelays | None = None,
    reaction_order: dict[str, str] | None = None,
) -> tuple[list[CorrEdge], dict[str, list[CorrEdge]]]:
    """System-wide admission of a federated build, split per federate (D3).

    Returns the system table (admitted ids are the global ids) and, per
    federate, its rows in system order: ``local`` rows for edges inside it,
    ``egress``/``ingress`` rows for cross-federate edges, with the federate's
    own dense ids. *peer_fqn* maps a node key to its fully qualified name.
    """
    runtime_to_key = endpoint_key_map(graph)
    system_edges, _ = _build_corr_edges(
        graph.communication, graph.nodes,
        after_delay_ns=after_delay_ns, runtime_to_key=runtime_to_key,
        binding_keys=binding_keys, bounds=bounds, link_delays=link_delays,
        timer_period_overrides=timer_period_overrides, xfed=xfed,
        scopes=build_node_identities(graph), reaction_order=reaction_order,
    )
    per_fed: dict[str, list[CorrEdge]] = {}
    for fed in federate_names:
        rows: list[CorrEdge] = []
        next_id = 0
        for e in system_edges:
            pub_fed, sub_fed = xfed.federate(e.pub_node), xfed.federate(e.sub_node)
            if fed not in (pub_fed, sub_fed):
                continue
            if e.role != "cross":
                role, peer_fed, peer = "local", None, ""
            elif fed == pub_fed:
                role, peer_fed, peer = "egress", sub_fed, peer_fqn.get(e.sub_node, "")
            else:
                role, peer_fed, peer = "ingress", pub_fed, peer_fqn.get(e.pub_node, "")
            # The deferred join lives on the subscriber's ingress
            # row, the publisher's egress row has no join.
            row = dataclasses.replace(
                e, role=role, federate=fed, peer_federate=peer_fed, peer_node=peer,
                deferred=e.deferred and role != "egress",
                tardy_drop=xfed.decentralized and role == "ingress",
                control_stop=e.control_stop and role == "ingress",
                xfed_flush=role == "egress" and xfed_flush(e.delay_ns, xfed.decentralized),
                zero_link=role == "egress" and xfed_zero_link(e.delay_ns, xfed.decentralized),
                global_id=e.edge_id, edge_id=None, pub_rids=[], sub_rid=-1,
                pub_callbacks=list(e.pub_callbacks), bound_inputs=dict(e.bound_inputs),
            )
            if e.edge_id is not None:
                row.edge_id, next_id = next_id, next_id + 1
            rows.append(row)
        # A fan-in group lives where its subscriber is (all its
        # members are local or all ingress there, P5). Its rows name the lead
        # by this federate's id and keep the system-wide rank; an egress row
        # is no member, the publisher side has no shared drain or reader.
        local_id = {r.global_id: r.edge_id for r in rows if r.edge_id is not None}
        for r in rows:
            if r.group_lead is None:
                continue
            if r.role == "egress":
                r.group_lead, r.fan_in_rank, r.fan_in_group = None, 0, None
            else:
                r.group_lead = local_id[r.group_lead]
        per_fed[fed] = rows
    return system_edges, per_fed
