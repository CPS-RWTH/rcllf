# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Topic fan-in of the LF generator.

Concern: several publishers on one subscribed topic: fan-in port naming,
routing and merging, the fan-in tag and xtag publisher checks, and the
admission verdict of a fan-in group of correspondence edges. Split out of
``lf_generator``; ``lf_generator`` re-exports every name.
"""

from __future__ import annotations

from collections.abc import Callable

from colcon_lf.comm_analysis.topic_mapper import resolve_name
from colcon_lf.generation.lf_model import (
    CorrEdge,
    LFConnection,
    LFPort,
    LFReaction,
    LFReactor,
)
from colcon_lf.generation.lf_naming import sanitize_lf_identifier
from colcon_lf.generation.node_identity import NodeIdentity
from colcon_lf.node_analysis.models import (
    NodeInfo,
    SubscriberInfo,
    is_lifecycle_base,
)
from colcon_lf.generation.lf_gen_common import (
    STUB_TYPE,
    PORT_MERGE_KIND,
    _match_endpoint_infos,
)
from colcon_lf.generation.lf_gen_xfed import _bna_input_callbacks


def _sum_body(port: str, srcs: list[str], effects: list[str]) -> str:
    """Sum the write counts of the present *srcs* and set every effect to the sum.

    The sum is an int, and a checked add exits the program instead of
    letting it wrap. *port* names the merged port in the error.
    """
    adds = "\n".join(
        f"if ({src}->is_present && __builtin_add_overflow(n, {src}->value, &n)) {{\n"
        f"    lf_print_error_and_exit(\n"
        f'        "rcllf: write count of port \'{port}\' overflows int");\n'
        f"}}"
        for src in srcs
    )
    sets = " ".join(f"lf_set({e}, n);" for e in effects)
    return f"int n = 0;\n{adds}\nif (n > 0) {{ {sets} }}"


def fan_in_port_name(port: str, k: int) -> str:
    """Input port of subscriber port *port* for its *k*-th publisher node, k >= 1."""
    return port if k == 0 else f"{port}_fanin_{k}"


def topic_fan_in(connections: list[LFConnection]) -> dict[str, list[str]]:
    """Stub topic destinations linked from several publisher ports.

    Maps ``inst.port`` to its sources, sorted, so every federate of one
    system computes the same order from the whole-system links. lfc takes
    one connection into a port, so source *k* is routed to
    ``fan_in_port_name(port, k)`` (``route_fan_in``) and the subscriber node
    reactor merges those inputs (``_merge_fan_in``).
    """
    sources: dict[str, set[str]] = {}
    for conn in connections:
        if conn.topic is not None:
            sources.setdefault(conn.destination, set()).add(conn.source)
    return {dst: sorted(srcs) for dst, srcs in sources.items() if len(srcs) > 1}


def route_fan_in(connections: list[LFConnection], fan_in: dict[str, list[str]]) -> None:
    """Point every stub topic link of *fan_in* at its publisher's own input port."""
    for conn in connections:
        srcs = fan_in.get(conn.destination) if conn.topic is not None else None
        if srcs:
            inst, port = conn.destination.split(".", 1)
            conn.user_destination = conn.destination
            conn.destination = f"{inst}.{fan_in_port_name(port, srcs.index(conn.source))}"


def _landing_delay_ns(conn: LFConnection) -> int:
    """After delay that moves a write of *conn*'s source to the subscriber's tag."""
    if conn.is_cross_federate and conn.federate_after_ns is not None:
        return conn.federate_after_ns
    return conn.after_delay_ns or 0


def fan_in_tag_errors(connections: list[LFConnection], federate_of, *,
                      federated: bool = True) -> list[str]:
    """Stub fan-ins whose writers can land on different tags.

    Probe P17h. The merged input carries only a write count and the
    subscription takes its samples from one DDS queue in arrival order. The
    samples handled at a tag are the ones written for that tag only if every
    writer publishes all its samples of one tag before any writer publishes a
    later one: all writers in one federate (it advances tag by tag) with one
    after delay. With unequal delays, or writers in federates that advance
    independently (also under centralized coordination), a sample can be
    handled at another writer's tag. *federate_of* maps an instance to its
    federate (``""`` for an unfederated program). Unequal delays split an
    unfederated fan-in as well: an earlier version tried narrowing the refusal to
    federated programs, and the run swapped 287 of 500 samples per writer. *federated*
    picks the fix the message suggests: an unfederated program has no
    federates to move publishers into.
    """
    groups: dict[str, list[LFConnection]] = {}
    for conn in connections:
        if conn.user_destination is not None:
            groups.setdefault(conn.user_destination, []).append(conn)
    errors = []
    for dst, conns in sorted(groups.items()):
        conns = sorted(conns, key=lambda c: c.source)
        feds = {federate_of(c.source.split(".", 1)[0]) for c in conns}
        delays = {_landing_delay_ns(c) for c in conns}
        if len(feds) <= 1 and len(delays) <= 1:
            continue
        writers = ", ".join(
            f"{c.source} (federate {federate_of(c.source.split('.', 1)[0]) or '-'}, "
            f"after {_landing_delay_ns(c)} ns)" for c in conns)
        topic = conns[0].topic
        fix = (f"put every publisher node of {topic} into one federate with one after "
               f"delay to {dst}" if federated else
               f"give every publisher node of {topic} one equal after delay to {dst}")
        errors.append(
            f"legacy fan-in into {dst} on topic {topic}: writers {writers} can land on "
            "different tags, and the merged port carries only a write count, so the sample "
            "handled at one tag can be another writer's sample of another tag (probe P17h). "
            f"Fix: {fix}, or publish {topic} from one node")
    return errors


def xtag_publisher_errors(connections: list[LFConnection], federate_of) -> list[str]:
    """Topics with a cross-federate tag link and publisher nodes in several federates.

    A cross-federate link carries the writer federate's tag log
    events of its topic, numbered in the order that federate journaled them.
    Publisher nodes of one federate share that numbering, and each of their
    links carries the events since its own last message, so the receiver's log
    equals the writer's. Publishers in two federates number their events
    apart, and the receiver cannot interleave the two numberings in publish
    order, so the samples could not be matched to their tags.
    """
    publishers: dict[str, set[str]] = {}
    crossing: set[str] = set()
    for conn in connections:
        if conn.topic is None:
            continue
        src_inst = conn.source.split(".", 1)[0]
        publishers.setdefault(conn.topic, set()).add(src_inst)
        if federate_of(src_inst) != federate_of(conn.destination.split(".", 1)[0]):
            crossing.add(conn.topic)
    errors = []
    for topic in sorted(crossing):
        nodes = sorted(publishers[topic])
        if len({federate_of(n) for n in nodes}) < 2:
            continue
        names = ", ".join(f"{n} (federate {federate_of(n) or '-'})" for n in nodes)
        errors.append(
            f"cross-federate take link on topic {topic}: publisher nodes {names} publish "
            "from different federates, whose tag log events are numbered apart, so the "
            "receiver cannot tell which publisher's sample belongs to which tag. "
            f"Fix: publish {topic} from nodes of one federate, or generate with "
            "RCLLF_COUNT_PUBLISHES=0, whose links carry only a callback count and drop no "
            "late sample by tag")
    return errors


def xtag_publisher_count(
    info: NodeInfo | None, scope: NodeIdentity | None, topic: str,
) -> tuple[int, str | None]:
    """Gated publishers of resolved *topic* in one writer node, or why the count is not exact.

    Fourth review. The receiver waits for this many
    announced publishers before it reads an unannounced writer as plain, so
    an undercount reads a late-created gated publisher's sample as plain and
    an overcount holds a plain writer's samples for good. The count is used
    only where the analysis proves it: every publisher of the node has a
    static name, resolved with the namespace, remaps and node name the
    crossing graph resolved the topic with (``resolve_name``); without a
    launch identity that resolution must agree with the generator's endpoint
    match; every publisher of the topic is created in the constructor
    (``created_in``) on every path through it (``unconditional``, fifth
    review: a create call under a branch, loop, lambda or try block, or after
    a return, may never run).
    Otherwise the second item names the reason and the link keeps the count
    rule.
    """
    if info is None:
        return 0, "the publisher node has no analysis"
    pubs = list(getattr(info, "publishers", None) or [])
    if any(p.topic_dynamic or not (p.topic or "").strip() for p in pubs):
        return 0, f"node {info.name} has a publisher with a dynamic or unresolved topic name"
    ns = (scope.namespace or None) if scope is not None else None
    remaps = list(scope.remappings) if scope is not None else []
    node_name = scope.node_name if scope is not None else info.name
    mine = [p for p in pubs if resolve_name(p.topic, ns, remaps, node_name) == topic]
    if not (scope is not None and scope.from_launch):
        matched = _match_endpoint_infos(topic, pubs, scope)
        if len(matched) != len(mine) or any(m not in mine for m in matched):
            return 0, (f"node {info.name} has no launch namespace, and its publisher names "
                       f"match {topic} ambiguously")
    if not mine:
        return 0, f"no publisher of {topic} found in the analysis of node {info.name}"
    late = [p for p in mine if p.created_in not in (None, "constructor")]
    if late:
        return 0, (f"node {info.name} creates a publisher of {topic} in {late[0].created_in}, "
                   "which may never run")
    if is_lifecycle_base(info.base_class, info.lifecycle_callbacks) and any(
            p.created_in != "constructor" for p in mine):
        return 0, (f"lifecycle node {info.name} may create its publisher of {topic} outside "
                   "its constructor")
    # Fifth review: a publisher counts only when the analysis saw its create
    # call in the constructor, on every path through it.
    if any(p.created_in is None for p in mine):
        return 0, (f"creation site unknown: the analysis of node {info.name} does not say "
                   f"where it creates its publisher of {topic}")
    if any(p.unconditional is not True for p in mine):
        undecided = all(p.unconditional is None for p in mine if p.unconditional is not True)
        return 0, (f"conditional creation: node {info.name} may skip creating a publisher "
                   f"of {topic} (a branch, loop, lambda, try block or earlier return "
                   "encloses or precedes the call)" if not undecided else
                   f"conditional creation: the analysis of node {info.name} did not decide "
                   f"whether its constructor always creates its publisher of {topic}")
    return len(mine), None


def _merge_fan_in(reactor: LFReactor, port: str, n: int) -> None:
    """Merge the *n* fan-in inputs of stub input *port* of a node reactor.

    Several publisher nodes on one topic each get their own input port, and
    one reaction of the node reactor sums their write counts into one event
    on every group sub-reactor that the port forwarded to, consistent with
    the write count: the subscription runs once per write of
    either publisher. Writes of different publisher nodes at one tag have no
    order between them, as in ROS.
    """
    extra = [fan_in_port_name(port, k) for k in range(1, n)]
    inputs = [p for p in reactor.ports if p.name == port and p.direction == "input"]
    if len(inputs) != 1 or inputs[0].type != STUB_TYPE:
        raise ValueError(
            f"Reactor {reactor.name!r}: {n} publisher nodes link into {port!r}, "
            "which is not one stub input port, so they cannot be merged")
    taken = (
        {p.name for p in reactor.ports} | {i.name for i in reactor.instances}
        | {t.name for t in reactor.timers} | {a.name for a in reactor.physical_actions}
        | set(reactor.logical_actions)
    )
    clash = [name for name in extra if name in taken]
    if clash:
        raise ValueError(
            f"Reactor {reactor.name!r}: fan-in input {clash[0]!r} of {port!r} is already "
            "declared, rename the topic or the declared name")
    if any(port in r.triggers or port in r.sources for r in reactor.reactions):
        raise ValueError(
            f"Reactor {reactor.name!r}: a reaction of the node reactor reads {port!r}, "
            "so its publisher nodes cannot be merged")
    reactor.ports += [LFPort(name=name, type=STUB_TYPE, direction="input") for name in extra]
    forwards = [c.destination for c in reactor.connections if c.source == port]
    if not forwards:
        return
    reactor.connections[:] = [c for c in reactor.connections if c.source != port]
    reactor.reactions.append(LFReaction(
        triggers=[port, *extra], effects=forwards, body=_sum_body(port, [port, *extra], forwards),
        kind=PORT_MERGE_KIND,
    ))


def _judge_fan_in_group(
    group: list[tuple[CorrEdge, SubscriberInfo | None, bool]],
    judge: Callable[[CorrEdge, SubscriberInfo | None, bool], str | None],
    nodes: dict[str, NodeInfo],
    index: int,
    *,
    shared: list[str] | None = None,
) -> bool:
    """Admit or refuse one fan-in group as a unit. True when admitted.

    Each member ``(edge, subscription, cross)`` is judged on its own first,
    which also resolves its endpoints for a legacy stub. A group of two or
    more whose *shared* member nodes have two publisher objects on the topic
    is refused as a whole (``fan_in_shared_publisher``):
    their writers would share one rank, so (release tag, rank, ordinal)
    would not order the group. Otherwise the first refused member names
    itself in the ``fan_in_member_refused`` note of every member that
    passed. An admitted group gets ``fan_in_group`` *index*, and each member
    the rank of its publisher's LF instance name among the members' (Q1
    ruling), which survives the renumbering after refusals and the federate
    split.
    """
    edges = [e for e, _, _ in group]
    reasons = [judge(e, info, cross) for e, info, cross in group]
    for e, reason in zip(edges, reasons):
        e.reason = reason
    if len(edges) > 1 and shared:
        note = _fan_in_note(edges, f"{', '.join(shared)} publish(es) on {edges[0].topic} "
                                   f"from two publisher objects, two writers under one rank")
        for e in edges:
            e.reason, e.note = "fan_in_shared_publisher", note
        return False
    cause = next((e for e in edges if e.reason is not None), None)
    if cause is not None:
        note = _fan_in_note(edges, f"member {cause.label()} is legacy ({cause.reason})")
        for e in edges:
            if e.reason is None:
                e.reason, e.note = "fan_in_member_refused", note
        return False
    if len(edges) > 1:
        reason, why = _fan_in_refusal(edges, nodes)
        if reason is not None:
            note = _fan_in_note(edges, why)
            for e in edges:
                e.reason, e.note = reason, note
            return False
    order = sorted(edges, key=lambda e: (sanitize_lf_identifier(e.pub_node), e.pub_node))
    for e in edges:
        e.fan_in_group, e.fan_in_rank = index, order.index(e)
    return True


def _fan_in_refusal(group: list[CorrEdge], nodes: dict[str, NodeInfo]) -> tuple[str | None, str]:
    """Group-only refusal of a fan-in group of two or more.

    ``(reason, why)``, or ``(None, "")`` when the group may be admitted. The
    members share one drain, one wake and one order cursor, so they must
    release at one offset after their publication (``fan_in_release_mismatch``:
    ``d`` here, a deferred group's ``T_e`` after chaining in
    ``_size_corr_edges``). A self member's inline arrive, a
    lifecycle member that rebinds and a BoundedNearestToAnchor
    input are not supported in a group yet, nor members of which some
    cross federates and some do not (``fan_in_mixed_locality``, P5): a local
    record arrives at its publication tag, a remote one only at its release.
    """
    for e in group:
        if e.pub_node == e.sub_node:  # Known limitation: a self-edge member is refused
            return "fan_in_self_loop", f"member {e.label()} is a self edge"
    for e in group:
        if e.pub_rebind or e.sub_rebind:  # Known limitation: a rebinding member is refused
            return "fan_in_rebind", f"member {e.label()} rebinds with its lifecycle node"
    if len({e.role == "cross" for e in group}) > 1:  # Known limitation: mixed locality is refused
        crossing = ", ".join(e.pub_node for e in group if e.role == "cross")
        local = ", ".join(e.pub_node for e in group if e.role != "cross")
        return "fan_in_mixed_locality", (
            f"{crossing} publish from another federate while {local} share the "
            f"subscriber's federate, so a remote record could be dispatched at a "
            f"later local release")
    sub = group[0]
    if sub.sub_callback in _bna_input_callbacks(nodes.get(sub.sub_node)):  # Known limitation: BNA input
        return "fan_in_bna_input", f"{sub.sub_node}.{sub.sub_callback} is a BoundedNearestToAnchor input"
    if len({e.delay_ns for e in group}) > 1:  # Known limitation: unequal delays are refused
        delays = ", ".join(f"{e.pub_node} {e.delay_ns} ns" for e in group)
        return "fan_in_release_mismatch", f"the members' delays differ ({delays})"
    return None, ""


def _fan_in_note(group: list[CorrEdge], why: str) -> str:
    """The ``note`` of a refused fan-in group's members."""
    pubs = ", ".join(e.pub_node for e in group)
    return (f"the fan-in group of {pubs} into {group[0].sub_node} on {group[0].topic} is "
            f"admitted or refused as a unit, and {why}")
