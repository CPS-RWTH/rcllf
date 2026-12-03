# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Reactor ports, timers and reactions of the LF generator.

Concern: the body of one node reactor: ports, timers, physical actions,
external inputs, correspondence subscription reactions, output deadlines,
callback reactions, BNA and TF2 reactions, the lfc reaction body, and service
and action reactions. Split out of ``lf_generator``;
``lf_generator`` re-exports every name.
"""

from __future__ import annotations

import dataclasses
import os
import re

from colcon_lf.generation.lf_model import (
    LFPhysicalAction,
    LFPort,
    LFReaction,
    LFReactor,
    LFTimer,
)
from colcon_lf.generation.lf_naming import (
    action_to_cancel_req_port_name,
    action_to_cancel_resp_port_name,
    action_to_feedback_port_name,
    action_to_goal_req_port_name,
    action_to_goal_resp_port_name,
    action_to_result_port_name,
    action_to_result_req_port_name,
    callback_to_timer_name,
    deduplicate_names,
    message_type_to_lf_type,
    sanitize_lf_identifier,
    service_to_request_port_name,
    service_to_response_port_name,
    topic_to_port_name,
)
from colcon_lf.exec_config.policies import STAMP_PROVENANCE_LF_CLOCK, period_ms_to_ns
from colcon_lf.exec_config.resolve import CorrBoundsConfig
from colcon_lf.generation.node_identity import NodeIdentity
from colcon_lf.graph.models import SystemGraph
from colcon_lf.node_analysis.models import (
    CallbackInfo,
    NodeInfo,
    PublisherInfo,
    TimerInfo,
)
from colcon_lf.generation.lf_gen_common import (
    STUB_TYPE,
    XCORR_FLUSH_KIND,
    ACTION_SHUTDOWN_KIND,
    BNA_DECLARE_KIND,
    BNA_WAKE_KIND,
    BNA_CLOSE_KIND,
    BNA_WAKE_ACTION,
    TF2_WAKE_KIND,
    TF2_CLOSE_KIND,
    TF2_WAKE_ACTION,
    CORR_SILENCE_ARM_KIND,
    corr_port_name,
    xcorr_port_name,
    xcorr_flush_action_name,
    corr_drain_action_name,
    _NodeCorr,
    _NO_CORR,
    ACTION_PORT_TYPE,
    _ACTION_CHANNEL,
    _stub_add,
    _if_ran,
    _count_publishes,
    _sent_add,
    _service_sent_add,
    _per_write,
    _sub_port_name,
    bna_input_callback,
    _match_endpoint_infos,
)
from colcon_lf.generation.lf_gen_xfed import xfed_split_drain


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _build_ports(
    node_info: NodeInfo, *, stub: bool = False, corr: _NodeCorr = _NO_CORR,
) -> list[LFPort]:
    """Build input and output LFPorts from a NodeInfo.

    Stub ports of topics whose every edge is admitted are
    dropped, and the admitted edges' ``corr_e<ID>`` ports are added. Names of
    the remaining ports are deduplicated over the full list, so they do not
    change when a sibling is dropped.
    """
    ports: list[LFPort] = []
    lf_type_fn = (lambda _: STUB_TYPE) if stub else message_type_to_lf_type

    out_names = [topic_to_port_name(p.topic) for p in node_info.publishers]
    out_names = deduplicate_names(out_names)
    # One input port per topic: two subscriptions on one topic in one node
    # share the port and each gets its own reaction on it.
    in_subs = []
    for sub in node_info.subscribers:
        if all(sub.topic != seen.topic for seen in in_subs):
            in_subs.append(sub)
    in_names = deduplicate_names([_sub_port_name(node_info, s.topic) for s in in_subs])

    for i, pub in enumerate(node_info.publishers):
        if pub.topic in corr.dropped_pub_topics:
            continue
        ports.append(LFPort(
            name=out_names[i],
            type=lf_type_fn(pub.message_type),
            direction="output",
        ))

    for i, sub in enumerate(in_subs):
        if sub.topic in corr.dropped_sub_topics:
            continue
        ports.append(LFPort(
            name=in_names[i],
            type=lf_type_fn(sub.message_type),
            direction="input",
        ))

    ports += corr.ports()

    # Service and action ports are named from the full declared name, which
    # maps "/a/b" and "/a_b" both to "a_b_req". Another declared name on a
    # port, or one port in both directions (a node serving and calling one
    # service), is refused, since lfc rejects the duplicate; the same
    # declared name twice shares its ports.
    origin: dict[str, tuple[str, str]] = {}

    def add(declared: str, kind: str, name: str, direction: str,
            port_type: str = STUB_TYPE) -> None:
        other, other_dir = origin.setdefault(name, (declared, direction))
        if other != declared:
            raise ValueError(
                f"Node {node_info.name!r}: {kind} name {declared!r} and {other!r} "
                f"both give the LF port {name!r}; rename one of them"
            )
        if other_dir != direction:
            raise ValueError(
                f"Node {node_info.name!r}: {kind} {declared!r} needs the LF port "
                f"{name!r} as both input and output (the node serves and calls it)"
            )
        if name not in {p.name for p in ports}:
            ports.append(LFPort(name=name, type=port_type, direction=direction))

    # Service server ports: input request, output response
    for ss in node_info.service_servers:
        add(ss.service_name, "service", service_to_request_port_name(ss.service_name), "input")
        add(ss.service_name, "service", service_to_response_port_name(ss.service_name), "output")

    # Async service client ports: output request, input response
    for sc in node_info.service_clients:
        if sc.call_style in ("async_callback", None):
            add(sc.service_name, "service", service_to_request_port_name(sc.service_name), "output")
            add(sc.service_name, "service", service_to_response_port_name(sc.service_name), "input")

    # Action ports: counted, see ACTION_PORT_TYPE. Requests flow
    # client to server, responses, feedback and results back.
    for asrv in node_info.action_servers:
        name = asrv.action_name
        for channel in _CLIENT_SENDS:
            add(name, "action", _ACTION_PORT_NAME[channel](name), "input", ACTION_PORT_TYPE)
        for channel in _SERVER_SENDS:
            add(name, "action", _ACTION_PORT_NAME[channel](name), "output", ACTION_PORT_TYPE)
    for acli in node_info.action_clients:
        name = acli.action_name
        for channel in _CLIENT_SENDS:
            add(name, "action", _ACTION_PORT_NAME[channel](name), "output", ACTION_PORT_TYPE)
        for channel in _SERVER_SENDS:
            add(name, "action", _ACTION_PORT_NAME[channel](name), "input", ACTION_PORT_TYPE)

    return ports


def _build_timers(timer_infos: list[TimerInfo]) -> list[LFTimer]:
    """Build LFTimers from TimerInfo list."""
    return [_make_timer(t) for t in timer_infos]


def _ms_to_lf_time(ms: float) -> str:
    """A millisecond value as an LF time literal lfc accepts.

    LF time values are integers, so a fractional millisecond (10.5) is written
    in nanoseconds from the exact decimal (period_ms_to_ns), the same value the
    RID table carries, which the binding matches exactly.
    """
    ns = period_ms_to_ns(ms)
    if ns is None:
        raise ValueError(
            f"time {ms!r} ms is not a nanosecond count from 1 ns to the int64 range")
    if ms == int(ms):
        return f"{int(ms)} msec"
    return f"{ns} nsec"


def _make_timer(t: TimerInfo) -> LFTimer:
    """Convert a single TimerInfo to an LFTimer."""
    if t.period_ms is None:
        # No placeholder period. A made-up period would size the
        # correspondence bounds and the LF timer from a value nobody measured,
        # and the binding, which matches a timer handle by its exact period,
        # would refuse it at bind. The resolved-model gate refuses RCLLF-R001
        # before this point; this guards every other caller.
        raise ValueError(
            f"timer callback '{t.callback}' has no period (period_ms is null in "
            "system.json, RCLLF-R001): set it in execution.yaml "
            "(nodes.<node>.timers.<callback>.period) or run the system.json "
            "patch step before lf-generate"
        )
    period_str = _ms_to_lf_time(t.period_ms)
    # Analyzed offset (the period, as in rclcpp) or the execution.yaml offset.
    offset_ms = getattr(t, "offset_ms", 0.0) or 0.0
    if offset_ms == 0.0:
        offset_str = "0"
    else:
        offset_str = _ms_to_lf_time(offset_ms)
    return LFTimer(
        name=callback_to_timer_name(t.callback),
        offset=offset_str,
        period=period_str,
    )


def _build_physical_actions(node_info: NodeInfo) -> list[LFPhysicalAction]:
    """Build physical actions for blocking service clients."""
    actions: list[LFPhysicalAction] = []
    for sc in node_info.service_clients:
        if sc.call_style in ("blocking_spin", "blocking_future", "blocking_wait"):
            action_name = f"pa_{sanitize_lf_identifier(sc.service_name.lstrip('/'))}_resp"
            actions.append(LFPhysicalAction(name=action_name, min_delay_ns=0))
    return actions


def _build_pub_port_map(
    publishers: list[PublisherInfo], corr: _NodeCorr = _NO_CORR,
) -> dict[str, str]:
    """Map publisher topic names to output port names (stub ports only)."""
    raw_names = [topic_to_port_name(p.topic) for p in publishers]
    deduped = deduplicate_names(raw_names)
    return {
        p.topic: deduped[i] for i, p in enumerate(publishers)
        if p.topic not in corr.dropped_pub_topics
    }


def _corr_sub_triggers(corr: _NodeCorr) -> dict[str, str]:
    """Admitted subscription callbacks are triggered by their ``corr_e`` port
    (a self edge by its drain action), external ones
    by their physical action."""
    # Not emit_effect: for a remote edge that names the egress flush action,
    # and an ingress subscriber is triggered by its port.
    out = {cb: corr.sub_trigger(e) for cb, e in corr.sub_edges.items()}
    out.update(corr.external_subs)
    return out


def external_action_name(callback: str) -> str:
    """Physical action that triggers an external subscription."""
    return f"ext_{sanitize_lf_identifier(callback)}"


def external_action_server_name(short: str) -> str:
    """Physical action that triggers an external action server."""
    return f"ext_action_{sanitize_lf_identifier(short)}"


def _rid_macro(binding_key: str, callback: str) -> str:
    return f"RID_{sanitize_lf_identifier(binding_key)}_{sanitize_lf_identifier(callback)}"


def _external_inputs(
    cb_names: list[str], corr: _NodeCorr, binding_key: str,
) -> list[tuple[str, str]]:
    """``(action, RID macro)`` of the external subscriptions among *cb_names*."""
    return [
        (corr.external_subs[cb], _rid_macro(binding_key, cb))
        for cb in cb_names if cb in corr.external_subs
    ]


def _add_external_subs(
    graph: SystemGraph,
    external_topics: set[str] | None,
    runtime_to_key: dict[str, str],
    node_corr: dict[str, _NodeCorr],
    scopes: dict[str, NodeIdentity] | None = None,
) -> None:
    """Mark every subscription on a declared external topic.

    Its callback gets a physical action trigger and its node loses the
    unconnected input port of that topic.
    """
    for tc in graph.communication.topics:
        if not external_topics or tc.topic not in external_topics:
            continue
        for sub_node in tc.subscribers:
            key = runtime_to_key.get(sub_node, sub_node)
            node = graph.nodes.get(key)
            if node is None:
                continue
            nc = node_corr.get(key)
            if nc is None:
                nc = node_corr[key] = _NodeCorr()
            for info in _match_endpoint_infos(
                tc.topic, node.subscribers, (scopes or {}).get(key),
            ):
                nc.external_subs[info.callback] = external_action_name(info.callback)
                nc.dropped_sub_topics.add(info.topic)


def _add_external_actions(
    graph: SystemGraph,
    runtime_to_key: dict[str, str],
    node_corr: dict[str, _NodeCorr],
) -> None:
    """Mark every action server whose action has no client in this graph.

    Its requests come from outside the LF system (``ros2 action send_goal``,
    say), so a physical action the binding schedules at arrival triggers its
    goal, result and cancel reactions. A federate slice keeps such an action
    only when it has no client anywhere, so a cross-federate server is not
    mistaken for an external one.
    """
    for ac in graph.communication.actions:
        if not ac.server or ac.clients:
            continue
        key = runtime_to_key.get(ac.server, ac.server)
        if key not in graph.nodes:
            continue
        nc = node_corr.get(key)
        if nc is None:
            nc = node_corr[key] = _NodeCorr()
        for asrv in graph.nodes[key].action_servers:
            if _names_action(ac.action, asrv.action_name):
                nc.external_actions.add(asrv.action_name)


def _corr_logical_actions(reactions: list[LFReaction]) -> list[str]:
    """The drain and flush actions of the admitted edges handled here."""
    return [
        corr_drain_action_name(r.corr_drain_edge)
        for r in reactions if r.corr_drain_edge is not None
    ] + [r.triggers[0] for r in reactions if r.kind == XCORR_FLUSH_KIND] + (
        [BNA_WAKE_ACTION] if any(r.kind == BNA_WAKE_KIND for r in reactions) else []
    ) + ([TF2_WAKE_ACTION] if any(r.kind == TF2_WAKE_KIND for r in reactions) else [])


def _corr_emit_line(
    edge_id: int, remote: bool = False, local: bool = False, zero: bool = False,
) -> str:
    """Publisher side: forward this invoke's records of *edge_id* (D4).

    A cross-federate edge sends the records themselves (D1). By
    default (*zero*) the reaction sends the records of its
    own tag at that tag over `after d`: d = 0 lands on the publication tag
    (t, m) over a plain zero-delay connection (centralized; a
    decentralized `after 0` lands on (t, m + 1)), d > 0 on
    (t + d, k) for the k-th message of time t. A flush edge
    (``xfed_flush``) sends all records of one time in one flush at t + 1 ns,
    scheduled once per time. A self edge
     arrives them here, at the emit's tag, as its zero-delay link
    would, and schedules the drain wake at t+d itself.
    """
    if remote and zero:
        port = xcorr_port_name(edge_id)
        return (
            f"{{ rcllf_xcorr_t x; if (ros2_lf_corr_send_remote(self, {edge_id}, &x) > 0) "
            f"lf_set({port}, x); }}"
        )
    if local:
        return (
            f"{{ uint32_t n = ros2_lf_corr_emit(self, {edge_id}); "
            f"if (n > 0) {{ int64_t w = ros2_lf_corr_arrive(self, {edge_id}, n); "
            f"{_corr_resched_line(edge_id)} }} }}"
        )
    if remote:
        action = xcorr_flush_action_name(edge_id)
        return (
            f"if (ros2_lf_corr_flush_due({edge_id}) && lf_schedule({action}, NSEC(1)) <= 0) "
            f"{{ ros2_lf_corr_flush_refused({edge_id}); }}"
        )
    port = corr_port_name(edge_id)
    return (
        f"{{ uint32_t n = ros2_lf_corr_emit(self, {edge_id}); "
        f"if (n > 0) {{ rcllf_corr_t c = {{{edge_id}, n}}; lf_set({port}, c); }} }}"
    )


def _xcorr_flush_reaction(edge_id: int) -> LFReaction:
    """Send egress edge *edge_id*'s records of time t at (t + 1 ns, 0).

    `after d` maps every microstep of t to (t + d, 0), so the records of all
    the reactions at t go in one message. The link is `after d - 1 ns`.
    """
    return LFReaction(
        triggers=[xcorr_flush_action_name(edge_id)],
        effects=[xcorr_port_name(edge_id)],
        body=(
            f"{{ rcllf_xcorr_t x; if (ros2_lf_corr_flush_remote(self, {edge_id}, &x) > 0) "
            f"lf_set({xcorr_port_name(edge_id)}, x); }}"
        ),
        kind=XCORR_FLUSH_KIND,
    )


def _corr_resched_lines(edge_id: int) -> list[str]:
    """Schedule the drain wake ``w`` of *edge_id*, claimed first.

    The record wake and the logical deadline window's wake schedule one drain
    action; reactor-c refuses a second event at a tag that already holds one,
    and a refusal terminalizes the carrier. ros2_lf_corr_claim_wake returns -1
    for a wake whose tag is already queued.
    """
    action = corr_drain_action_name(edge_id)
    return [
        f"w = ros2_lf_corr_claim_wake({edge_id}, w);",
        f"if (w >= 0 && lf_schedule({action}, w) <= 0) "
        f"{{ ros2_lf_corr_schedule_refused({edge_id}); }}",
    ]


def _corr_resched_line(edge_id: int) -> str:
    """:func:`_corr_resched_lines` as one line, for an inline body."""
    return " ".join(_corr_resched_lines(edge_id))


def _build_corr_sub_reactions(
    cb: CallbackInfo,
    edge_id: int,
    effects: list[str],
    stub_effects: list[str],
    emit_edges: list[int],
    topic: str,
    binding_key: str,
    corr: _NodeCorr = _NO_CORR,
    published: dict[str, str] | None = None,
) -> list[LFReaction]:
    """Arrive, drain and close reactions replacing a legacy invoke_sub (D4).

    Only the drain dispatches user code: it keeps the subscription's RID
    (kind ``sub``, ``rid_name`` = the callback) and its outgoing effects. An
    ingress edge arrives with the publisher's records. A stub
    effect in *published* (port to topic) is raised by the publishes the
    binding saw during the drain, as a timer's or sub's is (P17e), so a drain
    that publishes nothing owes the legacy reader no sample.

    *edge_id* is the lead of the subscription's fan-in group. Each
    member gets its own arrive and close reaction, and all of them schedule
    the lead's drain action. A group of one is the reactions above.

    The arrive reactions are declared after every other reaction
    of their reactor (``_build_reactions``), the drain included. An arrive at
    tag g files records due at (t, m + 1) or (t + d, k), never at g, so a
    drain at g pops the same records whether it runs before or after the
    arrives of g. The group's one pending wake (``wake_pending``: an arrive
    returns -1 while a wake is pending, and the drain re-arms the wake for
    the earliest head when it ends) keeps it at one ``lf_schedule`` of the
    drain action per tag, in either order. Members that come at one tag
    file release tags that rise with arrival (a group shares d and T), so
    the pending wake is never later than a record it must drain.

    A cross-federate member has no
    arrive reaction of its own. Its records come at their release tag ((t + d,
    0), or for d = 0 the publication tag (t, m) itself, (t, m + 1)
    when decentralized), so the drain takes its port as a trigger,
    files the records and drains at that tag, as a one-process drain woken by
    its arrive's lf_schedule(drain, d) does. A separate arrive could only wake
    the drain one microstep later, and reactor-c refuses that wake when a
    timeout stops the program at the arrival tag. Members that come at one
    tag are all filed before the one drain pops rank 0, and the re-arm takes
    the rest one microstep each, as in one process. ``RCLLF_XFED_SPLIT_DRAIN=1``
    (``xfed_split_drain``) restores the separate arrive for one release.

    An in-process d = 0 member (``corr.same_tag``) takes the same
    merged shape. Its port comes at the publication tag (t, m), so the first
    record runs there, not one microstep later; a fan-in group's drain is
    triggered by every member port, so LF runs it after all member publishers
    of the tag and every record is filed before the first pop.
    ``RCLLF_LOCAL_SPLIT_DRAIN=1`` (``local_split_drain``) restores the arrive.
    """
    members = corr.sub_members.get(cb.name) or [edge_id]
    action = corr_drain_action_name(edge_id)
    rid_macro = f"RID_{sanitize_lf_identifier(binding_key)}_{sanitize_lf_identifier(cb.name)}"
    arrives = []
    merged_ports = []
    split = xfed_split_drain()
    for m in members:
        port = corr.port(m)
        if m in corr.local:
            continue
        if (m in corr.remote and not split) or m in corr.same_tag:
            merged_ports.append((m, port))
            continue
        arrive_line = (
            f"int64_t w = ros2_lf_corr_arrive_remote(self, {m}, &{port}->value);\n"
            if m in corr.remote else
            f"int64_t w = ros2_lf_corr_arrive(self, {m}, {port}->value.count);\n"
        )
        arrives.append(LFReaction(
            triggers=[port],
            effects=[action],
            body=arrive_line + "\n".join(_corr_resched_lines(edge_id)),
            kind="corr_arrive",
        ))
    drain_lines = [f'int64_t w = ros2_lf_corr_drain(self, {edge_id}, {rid_macro}, "{topic}");']
    drain_lines += [
        _corr_emit_line(e, e in corr.remote, e in corr.local, e in corr.zero)
        for e in emit_edges
    ]
    counted = _count_publishes()
    published = published or {}
    drain_lines += [
        _sent_add(p, rid_macro, published[p]) if counted and p in published else _stub_add(p)
        for p in stub_effects
    ]
    if merged_ports:
        # An arrive returns 0 when its records are due now and it set the
        # group's wake, a wait when they release later, -1 when a wake is
        # already pending; that pending wake drains them at its own tag. It is
        # never later than a record due now: a group's members share d and T
        # (fan_in_release_mismatch), so their release tags rise with arrival.
        drain_lines = (
            ["int64_t w = -1;"]
            + [
                f"if ({port}->is_present) {{ int64_t a = "
                + (f"ros2_lf_corr_arrive(self, {m}, {port}->value.count); "
                   if m in corr.same_tag else
                   f"ros2_lf_corr_arrive_remote(self, {m}, &{port}->value); ")
                + "if (a >= 0) { w = a; } }"
                for m, port in merged_ports
            ]
            + [f"if (w == 0 || {action}->is_present) {{"]
            + [f"    {line}" for line in [drain_lines[0].replace("int64_t w", "w", 1)]
               + drain_lines[1:]]
            + ["}"]
        )
    drain_lines += _corr_resched_lines(edge_id)
    drain_effects = [action] + [e for e in effects if e != action]
    drain = LFReaction(
        triggers=[action] + [port for _, port in merged_ports],
        effects=drain_effects,
        body="\n".join(drain_lines),
        kind="sub",
        rid_name=cb.name,
        corr_emit_edges=list(emit_edges),
        corr_drain_edge=edge_id,
        corr_drain_members=list(members),
    )
    closes = [
        LFReaction(
            triggers=["shutdown"],
            effects=[],
            body=f"ros2_lf_corr_close({m});",
            kind="corr_close",
        )
        for m in members
    ]
    # One wake at (start, 1), after every startup reaction (node
    # binding included), arms the subscription's logical deadline window in
    # the binding (silence_deadline.hpp), so a producer that never publishes
    # is reported at t0 + D. That drain finds no record; it returns the
    # window's end, or -1 for a subscription without a QoS deadline, which is
    # then never woken by it again.
    arm = LFReaction(
        triggers=["startup"],
        effects=[action],
        body="\n".join(["int64_t w = 0;"] + _corr_resched_lines(edge_id)),
        kind=CORR_SILENCE_ARM_KIND,
    )
    return [drain] + closes + [arm] + arrives


def _corr_close_reaction(edge_id: int) -> LFReaction:
    """Shutdown close of an egress edge, in its publisher's reactor."""
    return LFReaction(
        triggers=["shutdown"], effects=[], body=f"ros2_lf_corr_close({edge_id});",
        kind="corr_close",
    )


def _build_external_sub_reaction(
    cb: CallbackInfo,
    action: str,
    effects: list[str],
    stub_effects: list[str],
    emit_edges: list[int],
    binding_key: str,
    topic: str,
    corr: _NodeCorr = _NO_CORR,
) -> LFReaction:
    """The reaction of a subscription on an external topic.

    Triggered by the physical action the ingress thread schedules at arrival;
    the payload is the newest record id, and the binding runs the callback
    once per record up to it. The trailing comment carries the topic for the
    RID table (``binding_header_emitter._infer_topic``), which the binding
    needs to match the subscription handle at bind time.
    """
    # The binding returns how many callbacks ran, each a write.
    ran = "int rcllf_ran = " if stub_effects else ""
    lines = [
        f"{ran}ros2_lf_invoke_external_sub(self, {_rid_macro(binding_key, cb.name)}, "
        f'{action}->value);  /* external topic "{topic}" */'
    ]
    lines += [
        _corr_emit_line(e, e in corr.remote, e in corr.local, e in corr.zero)
        for e in emit_edges
    ]
    if stub_effects:
        lines.append(
            "if (rcllf_ran > 0) { "
            + " ".join(_stub_add(p, "rcllf_ran") for p in stub_effects) + " }"
        )
    return LFReaction(
        triggers=[action],
        effects=effects,
        body="\n".join(lines),
        kind="sub",
        corr_emit_edges=list(emit_edges),
    )


_INVOKE_RID = re.compile(r"ros2_lf_invoke_\w+\(self,\s*(RID_\w+)")


def output_deadline_arm_line(rid_macro: str, topic: str, bound_ns: int) -> str:
    """The arm call of one publisher's actuation lateness check."""
    esc = topic.replace("\\", "\\\\").replace('"', '\\"')
    return (f'ros2_lf_output_deadline_arm({rid_macro}, "{esc}", {int(bound_ns)}LL);'
            f"  /* publishers: output_deadline_ns */")


def _arm_output_deadlines(
    node_key: str,
    node_info: NodeInfo,
    binding_key: str,
    reactors: list[LFReactor],
    deadlines: dict[str, int],
) -> None:
    """Arm the actuation lateness check in every reaction that publishes a bounded topic.

    The publish itself is the
    user's ``publish()`` inside the callback that the reaction's
    ``ros2_lf_invoke_*`` call runs, so the arm line goes right before that
    call: it tells the binding the bound of each topic this reaction may
    publish, and the binding compares ``lf_time_physical() - lf_time_logical()``
    with it in the publication gate, immediately before the real
    ``rcl_publish``, and publishes anyway. No LF ``deadline`` is emitted: a
    missed LF deadline runs its handler instead of the body and would drop
    the message. A bounded topic that no reaction of the node publishes is
    refused, since its check would silently never run.
    """
    if not deadlines:
        return
    cbs = {sanitize_lf_identifier(cb.name): cb for cb in node_info.callbacks}
    prefix = f"RID_{sanitize_lf_identifier(binding_key)}_"
    armed: set[str] = set()
    for reactor in reactors:
        for reaction in reactor.reactions:
            out: list[str] = []
            for line in reaction.body.split("\n"):
                m = _INVOKE_RID.search(line)
                if m:
                    macro = m.group(1)
                    cb = cbs.get(macro[len(prefix):]) if macro.startswith(prefix) else None
                    topics = [t for t in (cb.publishers_used if cb else []) if t in deadlines]
                    out += [output_deadline_arm_line(macro, t, deadlines[t]) for t in topics]
                    armed.update(topics)
                out.append(line)
            reaction.body = "\n".join(out)
    missing = sorted(set(deadlines) - armed)
    if missing:
        raise ValueError(
            f"execution.yaml publishers: node {node_key!r} sets output_deadline_ns on "
            f"{missing}, but no reaction of the node publishes that topic in the analysis "
            f"(no callback lists it in publishers_used), so the lateness check would never "
            f"run. Remove the entry, or re-run colcon lf-analyze if the code changed."
        )


def _timers_first(reaction_order: dict[str, str] | None, node_key: str) -> bool:
    """Whether *node_key*'s ``reaction_order`` is ``timers_first``.

    A node the map does not name takes the registry default."""
    from colcon_lf.exec_config.policies import (
        KEY_REACTION_ORDER, REACTION_ORDER_TIMERS_FIRST, REGISTRY,
    )

    order = (reaction_order or {}).get(node_key, REGISTRY[KEY_REACTION_ORDER].default)
    return order == REACTION_ORDER_TIMERS_FIRST


def _build_reactions(
    callbacks: list[CallbackInfo],
    timer_trigger_map: dict[str, str],
    sub_trigger_map: dict[str, str],
    sub_topic_map: dict[str, str],
    pub_port_map: dict[str, str],
    binding_key: str,
    *,
    srv_info: "_SrvMaps | None" = None,
    corr: _NodeCorr = _NO_CORR,
    node_info: NodeInfo | None = None,
    timers_first: bool = False,
) -> list[LFReaction]:
    """Build LFReactions from CallbackInfos and trigger/effect maps.

    *binding_key* names the ``RID_*`` macros (see ``binding_key.py``); it equals
    the C++ class name only when that class has a single instance.
    *timers_first* declares the ``timer`` reactions before all
    others instead of after them.
    """
    reactions: list[LFReaction] = []

    for cb in callbacks:
        triggers: list[str] = []
        effects: list[str] = []
        kind: str = "unknown"

        # Determine trigger and kind
        if cb.name in timer_trigger_map:
            triggers.append(timer_trigger_map[cb.name])
            kind = "timer"
        if cb.name in sub_trigger_map:
            triggers.append(sub_trigger_map[cb.name])
            kind = "sub"

        if not triggers:
            continue

        # Determine effects (output ports written)
        for pub_topic in cb.publishers_used:
            port_name = pub_port_map.get(pub_topic)
            if port_name:
                effects.append(port_name)

        # A callback that calls an async service client writes its request
        # port. A timer callback gets the srv_send kind (bound as a timer); a
        # subscription callback keeps kind sub, so its RID is bound by topic
        # and its request write sits in the per-write block (review round 5,
        # O1-1: a send from a subscription callback failed at launch with "no
        # unbound timer handle").
        if srv_info and cb.service_clients_used and kind in ("timer", "sub"):
            for svc_name in cb.service_clients_used:
                if svc_name in srv_info.async_client_services:
                    req_port = service_to_request_port_name(svc_name)
                    effects.append(req_port)
            if kind == "timer" and any(
                s in srv_info.async_client_services for s in cb.service_clients_used
            ):
                kind = "srv_send"

        # The action channels it may send on are counted claims,
        # never stub writes. A callback that uses an action client keeps the
        # action_goal_send kind its RID is bound by.
        claims: list[tuple[str, str, str]] = []
        if kind in ("timer", "sub") and node_info is not None:
            claims = _callback_action_claims(cb, node_info)
        if cb.action_clients_used and kind == "timer":
            kind = "action_goal_send"

        # Admitted edges this callback publishes on (timer or sub
        # kind only, enforced by admission) get a corr port and an emit line.
        emit_edges = list(corr.pub_edges.get(cb.name, []))
        stub_effects = list(effects)
        effects += [p for p, _, _ in claims if p not in effects]
        effects += [corr.emit_effect(e) for e in emit_edges]
        claim_lines = [_action_claim_line(*c) for c in claims]

        if cb.name in corr.external_subs:
            # A callback that also sends a request or goal keeps the
            # subscription kind. The binding runs it on the arrival, and its
            # request or goal port (in the effects) triggers the server
            # reaction, as a timer sender's does.
            reactions.append(_build_external_sub_reaction(
                cb, corr.external_subs[cb.name], effects, stub_effects,
                emit_edges, binding_key, sub_topic_map.get(cb.name, ""), corr,
            ))
            reactions[-1].body += "".join("\n" + line for line in claim_lines)
            continue

        if cb.name in corr.sub_edges:
            corr_reactions = _build_corr_sub_reactions(
                cb, corr.sub_edges[cb.name], effects, stub_effects, emit_edges,
                sub_topic_map.get(cb.name, ""), binding_key, corr,
                published={
                    pub_port_map[t]: t for t in cb.publishers_used if t in pub_port_map
                },
            )
            # A claim in a reaction that ran no callback finds nothing sent.
            for r in corr_reactions:
                if claims and any(p in r.effects for p, _, _ in claims):
                    r.body += "".join("\n" + line for line in claim_lines)
            reactions += corr_reactions
            continue

        # A legacy transient_local subscription also runs at the start tag.
        replay = (kind == "sub" and cb.name in corr.replay_subs and _count_publishes()
                  and cb.name in sub_trigger_map)
        # Build reaction body
        body = _build_lfc_body(
            cb, kind, stub_effects, sub_topic_map, binding_key, srv_info=srv_info,
            emit_edges=emit_edges, remote_edges=corr.remote, local_edges=corr.local,
            zero_edges=corr.zero,
            sub_port=sub_trigger_map.get(cb.name),
            published={
                pub_port_map[t]: t for t in cb.publishers_used if t in pub_port_map
            },
            replay=replay,
        )
        body += "".join("\n" + line for line in claim_lines)
        if replay:
            triggers = ["startup", *triggers]
        reactions.append(LFReaction(
            triggers=triggers,
            effects=effects,
            body=body,
            kind=kind,
            corr_emit_edges=emit_edges,
        ))
        reactions += [_corr_close_reaction(e) for e in corr.egress_close.get(cb.name, [])]

    # LF runs the reactions of one reactor at one tag in declaration
    # order when no connection orders them. By default (timers_first) timer
    # reactions come before subscription reactions, so a timer acts on the
    # inputs of earlier tags only. subscriptions_first puts the subscription
    # reactions first, so a timer sees the subscription state of its own tag.
    # A stable sort, so source order holds within each group.
    timer_rank = 0 if timers_first else 1
    reactions.sort(key=lambda r: timer_rank if r.kind == "timer" else 1 - timer_rank)
    # Every corr_arrive reaction is declared after every other
    # reaction of the reactor. LF makes a reaction depend on the ones declared
    # before it in its reactor, so an arrive declared first would put the
    # reactor's publishing reactions after the port that triggers it, and a
    # loop of admitted zero-delay links would read as a causality cycle to
    # lfc. Declared last, an arrive depends on everything and nothing depends
    # on it: its only effect is the drain action, whose wake lands at a later
    # tag ((t, m + 1) for d = 0). The drain, not the arrive, runs user code,
    # so the output of a tag does not change with the arrive's position, and
    # a feedback loop of admitted edges is no causality loop (LF semantics:
    # every delivery is at least one microstep later than its publication).
    arrives = [r for r in reactions if r.kind == "corr_arrive"]
    reactions = [r for r in reactions if r.kind != "corr_arrive"] + arrives
    # Each egress flush comes first, so at t + 1 ns it sends the
    # records of t before a reaction of t + 1 ns commits new ones. A d = 0
    # edge has no flush.
    flushed = dict.fromkeys(
        e for r in reactions for e in r.corr_emit_edges
        if e in corr.remote and e not in corr.zero
    )
    return _add_tf2_reactions(_add_bna_reactions(
        [_xcorr_flush_reaction(e) for e in flushed] + reactions, corr, binding_key,
    ), node_info, binding_key)


def _check_bna_stamp_provenance(
    graph: SystemGraph, bounds: CorrBoundsConfig | None,
) -> None:
    """Refuse a BNA input topic without a declared stamp provenance.

    The engine pairs by header stamp, so its determinism holds only when the
    stamps themselves are deterministic. rcllf cannot check that, so the user
    declares it per input in execution.yaml.
    """
    declared = bounds.stamp_provenance if bounds is not None else {}
    for node_key, node_info in graph.nodes.items():
        mf = node_info.message_filters
        for sync in mf.synchronizers if mf else []:
            if sync.bna_params is None:
                continue
            for member in sync.inputs:
                cb = bna_input_callback(sync.callback, member)
                for sub in node_info.subscribers:
                    if sub.callback == cb and (node_key, sub.topic) not in declared:
                        raise ValueError(
                            f"Node {node_key!r}: BoundedNearestToAnchor input topic "
                            f"{sub.topic!r} has no stamp_provenance in execution.yaml "
                            "(subscriptions scope, 'lf_clock' or 'declared:<text>')"
                        )


def _mark_bna_stamp_lag(
    graph: SystemGraph, bounds: CorrBoundsConfig | None, node_corr: dict[str, _NodeCorr],
) -> None:
    """Note the BNA input callbacks with a stamp bound for a lost message.

    An input declared ``stamp_provenance: lf_clock`` and ``max_stamp_lag:
    <time>`` has every header stamp at least its publish tag minus the lag, so
    a lost message may raise the engine's watermark to that bound. ``lf_clock``
    alone is no bound (a stamp taken in an earlier reaction or forwarded by a
    relay lies below the publish tag), and a lag on a ``declared:`` input is
    refused because the publish tag says nothing about such stamps.
    """
    provenance = bounds.stamp_provenance if bounds is not None else {}
    lags = bounds.max_stamp_lag_ns if bounds is not None else {}
    matched: set[tuple[str, str]] = set()
    for node_key, node_info in graph.nodes.items():
        mf = node_info.message_filters
        for sync in mf.synchronizers if mf else []:
            if sync.bna_params is None:
                continue
            for member in sync.inputs:
                cb = bna_input_callback(sync.callback, member)
                for sub in node_info.subscribers:
                    key = (node_key, sub.topic)
                    if sub.callback != cb or key not in lags:
                        continue
                    if provenance.get(key) != STAMP_PROVENANCE_LF_CLOCK:
                        raise ValueError(
                            f"Node {node_key!r}: max_stamp_lag on BoundedNearestToAnchor "
                            f"input topic {sub.topic!r} needs stamp_provenance 'lf_clock'"
                        )
                    matched.add(key)
                    if node_key in node_corr:
                        node_corr[node_key].bna_stamp_lag[cb] = lags[key]
    # A lag on any other subscription of a node in this graph would change
    # nothing; refuse it like a misspelled key.
    for node_key, topic in sorted(set(lags) - matched):
        if node_key in graph.nodes:
            raise ValueError(
                f"Node {node_key!r}: max_stamp_lag on topic {topic!r}, which is no "
                "BoundedNearestToAnchor input; the key only applies to BNA inputs"
            )


def _with_bna_inputs(node_info: NodeInfo, corr: _NodeCorr) -> _NodeCorr:
    """*corr* with the node's BNA sync inputs, refusing unadmitted ones.

    Every input must be an admitted correspondence edge: the engine needs the drain's tag
    and key, and the missing report of its join.
    """
    mf = node_info.message_filters
    syncs = [s for s in (mf.synchronizers if mf else []) if s.bna_params is not None]
    if not syncs:
        return corr
    inputs: dict[str, int] = {}
    for i, member in enumerate(syncs[0].inputs):
        cb = bna_input_callback(syncs[0].callback, member)
        if cb not in corr.sub_edges:
            reason = ("external" if cb in corr.external_subs
                      else corr.legacy_reasons.get(cb, "no_edge"))
            raise ValueError(
                f"Node {node_info.class_name!r}: RCLLF-H003 bna_input_legacy:{reason}: "
                f"BoundedNearestToAnchor input {member} is not an admitted "
                "correspondence edge, so its admissions have no logical key"
            )
        inputs[cb] = i
    return dataclasses.replace(corr, bna_inputs=inputs)


def _check_sync_inputs(node_info: NodeInfo, corr: _NodeCorr) -> None:
    """Refuse an ExactTime or ApproximateTime input outside mf-sync/1.

    The policy pairs in arrival order, so the converted run is deterministic
    only when every input arrives in logical order: each input an admitted
    correspondence edge (a legacy edge arrives in wall-clock order) and one common
    link delay, so a pair published at one tag lands at one tag. The BNA rule
    (``bna_input_legacy``) applied to the two stock policies.
    """
    mf = node_info.message_filters
    for sync in mf.synchronizers if mf else []:
        if sync.bna_params is not None:
            continue
        delays: dict[str, set[int]] = {}
        for member in sync.inputs:
            cb = bna_input_callback(sync.callback, member)
            topic = next((s.topic for s in node_info.subscribers if s.callback == cb), "")
            # A legacy edge into the input refuses even next to an admitted one
            # into the same subscription: its samples arrive in wall-clock order.
            # The per-topic reason (an edge refused before its subscription
            # was matched) only names an input with no admitted edge: a fan-in
            # group is admitted or refused as a unit, so next to an
            # admitted input it belongs to a twin subscription on the topic.
            legacy = corr.legacy_reasons.get(cb)
            if cb not in corr.sub_edges or legacy is not None:
                reason = ("external" if cb in corr.external_subs
                          else legacy or corr.legacy_topic_reasons.get(topic, "no_edge"))
                raise ValueError(
                    f"Node {node_info.class_name!r}: RCLLF-H003 sync_input_legacy:{reason}: "
                    f"{sync.policy} input {member} is not an admitted correspondence "
                    "edge, so its arrivals have no logical order (domain mf-sync/1)"
                )
            delays[member] = corr.sub_delays.get(cb) or {0}
        if len(set().union(*delays.values())) > 1:
            listed = ", ".join(f"{m} {'/'.join(str(d) for d in sorted(ds))} ns"
                               for m, ds in delays.items())
            raise ValueError(
                f"Node {node_info.class_name!r}: RCLLF-H003 sync_input_delay_unequal: "
                f"{sync.policy} inputs have different link delays ({listed}); give "
                "both input links one after delay (domain mf-sync/1)"
            )


def _order_sync_drains(node_info: NodeInfo) -> NodeInfo:
    """Declare an ExactTime/ApproximateTime synchronizer's input drains in input
    order, input 0 first (the mf-sync/1 arrival order).

    Reactions follow ``node_info.callbacks`` order, which is the source order of
    the subscriptions, not the synchronizer's input order. The input callbacks
    keep the positions they hold and are reassigned to them input 0 first, so
    at one tag input 0's samples reach the policy before input 1's.

    Test hook ``RCLLF_TEST_SYNC_REVERSE_DRAINS=1`` (plan S5) assigns them input
    1 first instead: the converted-side falsification of the oracle's
    ``arrival_order_mismatch`` check. Never set in production.
    """
    mf = node_info.message_filters
    if not mf:
        return node_info
    reverse = os.environ.get("RCLLF_TEST_SYNC_REVERSE_DRAINS") == "1"
    callbacks = list(node_info.callbacks)
    names = [c.name for c in callbacks]
    for sync in mf.synchronizers:
        cbs = [bna_input_callback(sync.callback, m) for m in sync.inputs]
        if sync.bna_params is not None or len(cbs) != 2 or not set(cbs) <= set(names):
            continue
        slots = sorted(names.index(cb) for cb in cbs)
        by_name = {c.name: c for c in callbacks}
        for pos, cb in zip(slots, reversed(cbs) if reverse else cbs):
            callbacks[pos], names[pos] = by_name[cb], cb
    return dataclasses.replace(node_info, callbacks=callbacks)


def _add_bna_reactions(
    reactions: list[LFReaction], corr: _NodeCorr, binding_key: str,
) -> list[LFReaction]:
    """The BNA declare, wake and close reactions of the reactor that holds the
    sync input drains, and the wake loop in each drain.

    The declaration runs at startup before any drain, the wake reaction comes
    after the drains (an admission at a deadline tag is seen before the wake at
    it) and the close after the corr closes.
    """
    drains = {
        corr.bna_inputs[r.rid_name]: r for r in reactions
        if r.corr_drain_edge is not None and r.rid_name in corr.bna_inputs
    }
    if not drains:
        return reactions
    if len(drains) != len(corr.bna_inputs):
        raise ValueError(
            f"Node {binding_key!r}: RCLLF-H003 bna_split: the BoundedNearestToAnchor "
            "inputs land in different reactors (a Reentrant callback group), so "
            "their drains are not mutually exclusive"
        )
    if reactions.index(drains[0]) > reactions.index(drains[1]):
        raise ValueError(
            f"Node {binding_key!r}: BNA anchor drain is ordered after the candidate drain"
        )
    loop = (
        f'{{ int64_t bw; while ((bw = ros2_lf_bna_take_wake("{binding_key}")) >= 0) '
        f"{{ lf_schedule({BNA_WAKE_ACTION}, bw); }} }}"
    )
    for drain in drains.values():
        lines = drain.body.split("\n")
        drain.body = "\n".join(lines[:-1] + [loop, lines[-1]])
        drain.effects.append(BNA_WAKE_ACTION)
    declare = LFReaction(
        triggers=["startup"], effects=[],
        body="\n".join(
            f'ros2_lf_bna_declare_input("{binding_key}", '
            f"{_rid_macro(binding_key, drains[i].rid_name)}, {i});"
            for i in sorted(drains)
        ) + "".join(
            f"\nros2_lf_bna_input_stamp_lag({_rid_macro(binding_key, drains[i].rid_name)}, "
            f"{corr.bna_stamp_lag[drains[i].rid_name]}LL);"
            for i in sorted(drains) if drains[i].rid_name in corr.bna_stamp_lag
        ),
        kind=BNA_DECLARE_KIND,
    )
    wake = LFReaction(
        triggers=[BNA_WAKE_ACTION], effects=[BNA_WAKE_ACTION],
        body=f'ros2_lf_bna_wake("{binding_key}");\n{loop}',
        kind=BNA_WAKE_KIND,
    )
    close = LFReaction(
        triggers=["shutdown"], effects=[],
        body=f'ros2_lf_bna_close("{binding_key}");',
        kind=BNA_CLOSE_KIND,
    )
    last_drain = max(reactions.index(d) for d in drains.values())
    return ([declare] + reactions[:last_drain + 1] + [wake]
            + reactions[last_drain + 1:] + [close])


def _add_tf2_reactions(
    reactions: list[LFReaction], node_info: NodeInfo | None, binding_key: str,
) -> list[LFReaction]:
    """The tf2 wake and close reactions of a node with an
    rcllf_tf2::AcquisitionLookup, the ingest notice after its
    /tf and /tf_static reactions and the wake loop after every user reaction.

    A request made in any user reaction asks for a wake at its logical
    deadline; the loop turns it into an lf_schedule of ``tf2_wake``. An ingest
    re-evaluates the pending requests in the ingest reaction itself, so a
    transform that arrives at tag t yields ``ok`` at t. The wake reaction is
    declared after the user reactions, so an ingest at a deadline tag is seen
    before the deadline decides, and before the corr arrives.
    """
    tf2 = getattr(node_info, "tf2", None) if node_info is not None else None
    if tf2 is None or not tf2.adapters or tf2.refusals:
        return reactions
    from colcon_lf.generation.binding_header_emitter import _cb_name_from_body
    from colcon_lf.node_analysis.tf2_scan import ingest_callback, TF_STATIC_TOPIC, TF_TOPIC

    ingest = {ingest_callback(lst.member, t) for lst in tf2.listeners
              for t in (TF_TOPIC, TF_STATIC_TOPIC)}
    user = [r for r in reactions if r.kind in ("timer", "sub")]
    if not user:
        return reactions
    names = {id(r): _cb_name_from_body(r, binding_key) for r in user}
    if not any(names[id(r)] in ingest for r in user):
        raise ValueError(
            f"Node {binding_key!r}: RCLLF-H003 tf2_split: an rcllf_tf2::AcquisitionLookup "
            "request can run in a reactor that does not hold the TransformListener's "
            "/tf and /tf_static reactions (a callback group other than the default one), "
            "so an ingest and a deadline at one tag would have no order"
        )
    loop = (
        f'{{ int64_t tw; while ((tw = ros2_lf_tf2_take_wake("{binding_key}")) >= 0) '
        f"{{ lf_schedule({TF2_WAKE_ACTION}, tw); }} }}"
    )
    for r in user:
        lines = r.body.split("\n")
        extra = [loop]
        if names[id(r)] in ingest:
            extra = [f'ros2_lf_tf2_ingested("{binding_key}");', loop]
        r.body = "\n".join(lines[:-1] + extra + [lines[-1]])
        r.effects.append(TF2_WAKE_ACTION)
    wake = LFReaction(
        triggers=[TF2_WAKE_ACTION], effects=[TF2_WAKE_ACTION],
        body=f'ros2_lf_tf2_wake("{binding_key}");\n{loop}',
        kind=TF2_WAKE_KIND,
    )
    close = LFReaction(
        triggers=["shutdown"], effects=[],
        body=f'ros2_lf_tf2_close("{binding_key}");',
        kind=TF2_CLOSE_KIND,
    )
    last_user = max(reactions.index(r) for r in user)
    return reactions[:last_user + 1] + [wake] + reactions[last_user + 1:] + [close]


def _build_lfc_body(
    cb: CallbackInfo,
    kind: str,
    effects: list[str],
    sub_topic_map: dict[str, str],
    binding_key: str,
    *,
    srv_info: "_SrvMaps | None" = None,
    emit_edges: list[int] | None = None,
    remote_edges: set[int] | frozenset[int] = frozenset(),
    local_edges: set[int] | frozenset[int] = frozenset(),
    zero_edges: set[int] | frozenset[int] = frozenset(),
    sub_port: str | None = None,
    published: dict[str, str] | None = None,
    replay: bool = False,
) -> str:
    """Build the lfc-compilable reaction body using ros2_lf_invoke_*.

    A subscription (*kind* ``sub``) runs once per write its stub input
    *sub_port* carries at this tag, and every run adds a write to each stub
    effect. With *replay* it also runs at the start tag, before those writes,
    and delivers the sample its publisher published in its constructor.
    """
    rid_macro = f"RID_{sanitize_lf_identifier(binding_key)}_{sanitize_lf_identifier(cb.name)}"
    lines: list[str] = []
    # P17e: count publishes per topic instead of one write per callback run.
    counted = _count_publishes() and kind in ("timer", "sub")
    published = published or {}

    if kind == "timer":
        lines.append(f"ros2_lf_invoke_timer(self, {rid_macro});")
    elif kind == "sub":
        topic = sub_topic_map.get(cb.name, "")
        if counted and sub_port:
            lines.append(f'ros2_lf_invoke_sub_n(self, {rid_macro}, "{topic}", rcllf_k);')
        else:
            lines.append(f'ros2_lf_invoke_sub(self, {rid_macro}, "{topic}");')
    elif kind == "srv_send":
        # The user's timer/sub callback also calls async_send_request.
        # ros2_lf_invoke_srv_send re-dispatches to the same user callback.
        svc_name = ""
        if srv_info and cb.service_clients_used:
            for s in cb.service_clients_used:
                if s in srv_info.async_client_services:
                    svc_name = s
                    break
        lines.append(f'ros2_lf_invoke_srv_send(self, {rid_macro}, "{svc_name}");')
    elif kind == "action_goal_send":
        # The user's timer/sub callback calls async_send_goal on an action client.
        # ros2_lf_invoke_action_goal_send re-dispatches to the same user callback.
        action_name = cb.action_clients_used[0] if cb.action_clients_used else ""
        lines.append(f'ros2_lf_invoke_action_goal_send(self, {rid_macro}, "{action_name}");')
    else:
        lines.append(f"/* unknown kind: {kind} */")

    # Forward the invoke's records of each admitted edge.
    for edge_id in emit_edges or []:
        lines.append(_corr_emit_line(
            edge_id, edge_id in remote_edges, edge_id in local_edges, edge_id in zero_edges,
        ))

    # A request port is raised once per request really sent (O1-2).
    requested: dict[str, str] = {}
    if srv_info:
        for s in cb.service_clients_used:
            if s in srv_info.async_client_services:
                requested.setdefault(service_to_request_port_name(s), s)

    # Count the publishes seen on each stub effect, or one write per run (P17e).
    writes = [
        _service_sent_add(port_name, rid_macro, requested[port_name])
        if port_name in requested
        else _sent_add(port_name, rid_macro, published[port_name])
        if counted and port_name in published else _stub_add(port_name)
        for port_name in effects
    ]
    if kind == "sub":
        run = _if_ran(lines[0], writes)
        if sub_port:
            if replay:
                topic = sub_topic_map.get(cb.name, "")
                start = _if_ran(
                    f'ros2_lf_invoke_sub_replay(self, {rid_macro}, "{topic}");', writes)
                return "\n".join(
                    ["if (lf_time_logical_elapsed() == 0 && lf_tag().microstep == 0) {"]
                    + [f"    {line}" for line in start] + ["}"]
                    + _per_write(sub_port, run) + lines[1:])
            # The corr emit forwards every record of this tag at once,
            # so it runs after the loop.
            return "\n".join(_per_write(sub_port, run) + lines[1:])
        return "\n".join(run + lines[1:])
    return "\n".join(lines + writes)


class _SrvMaps:
    """Lookup tables for service wiring within a single NodeInfo."""

    def __init__(
        self,
        async_client_services: set[str],
        response_cb_map: dict[str, str],
        server_cb_map: dict[str, str],
    ) -> None:
        self.async_client_services = async_client_services
        # service_name → response callback name (from ServiceClientInfo.response_callback)
        self.response_cb_map = response_cb_map
        # service_name → server callback name (from ServiceServerInfo.callback)
        self.server_cb_map = server_cb_map


def _build_srv_maps(node_info: NodeInfo) -> _SrvMaps:
    """Build service lookup maps for a NodeInfo."""
    async_client_services: set[str] = set()
    response_cb_map: dict[str, str] = {}
    server_cb_map: dict[str, str] = {}

    for sc in node_info.service_clients:
        if sc.call_style in ("async_callback", None):
            async_client_services.add(sc.service_name)
            if sc.response_callback:
                response_cb_map[sc.service_name] = sc.response_callback

    for ss in node_info.service_servers:
        server_cb_map[ss.service_name] = ss.callback

    return _SrvMaps(
        async_client_services=async_client_services,
        response_cb_map=response_cb_map,
        server_cb_map=server_cb_map,
    )


def _build_srv_reactions(
    node_info: NodeInfo,
    srv_info: _SrvMaps,
    *,
    binding_key: str | None = None,
) -> list[tuple[str | None, LFReaction]]:
    """Build service-specific reactions not driven by timer/sub triggers.

    Returns a list of (callback_group_name_or_None, LFReaction) pairs so the
    caller can route each reaction into the correct group sub-reactor.

    Emits:
    - srv_server reaction (request port trigger → response port effect)
    - srv_client_cb reaction (response port trigger, no pub effects)

    Both claim every action channel of ``_node_action_claims``,
    so a service callback that finishes a goal or sends one raises the port.
    """
    tagged: list[tuple[str | None, LFReaction]] = []
    claims = _node_action_claims(node_info)
    claim_body = "".join("\n" + _action_claim_line(*c) for c in claims)
    claim_effects = [c[0] for c in claims]

    class_san = sanitize_lf_identifier(
        binding_key if binding_key is not None else node_info.class_name
    )

    # Server reactions: one per ServiceServerInfo
    for ss in node_info.service_servers:
        req_port = service_to_request_port_name(ss.service_name)
        resp_port = service_to_response_port_name(ss.service_name)
        cb_san = sanitize_lf_identifier(ss.callback)
        rid_macro = f"RID_{class_san}_{cb_san}"
        svc_esc = ss.service_name.replace('"', '\\"')
        body = "\n".join(_per_write(req_port, _if_ran(
            f'ros2_lf_invoke_srv_server(self, {rid_macro}, "{svc_esc}");',
            [_stub_add(resp_port)],
        ))) + claim_body
        tagged.append((ss.callback_group, LFReaction(
            triggers=[req_port],
            effects=[resp_port, *claim_effects],
            body=body,
            kind="srv_server",
        )))

    # Client response reactions: one per async ServiceClientInfo
    for sc in node_info.service_clients:
        if sc.call_style not in ("async_callback", None):
            continue
        resp_port = service_to_response_port_name(sc.service_name)
        cb_name = sc.response_callback or f"response_callback_{sanitize_lf_identifier(sc.service_name)}"
        cb_san = sanitize_lf_identifier(cb_name)
        rid_macro = f"RID_{class_san}_{cb_san}"
        svc_esc = sc.service_name.replace('"', '\\"')
        body = "\n".join(_per_write(
            resp_port, [f'ros2_lf_invoke_srv_client_cb(self, {rid_macro}, "{svc_esc}");'],
        )) + claim_body
        tagged.append((sc.callback_group, LFReaction(
            triggers=[resp_port],
            effects=list(claim_effects),
            body=body,
            kind="srv_client_cb",
        )))

    return tagged


def _names_action(full: str, wanted: str) -> bool:
    """*full* names the action *wanted*: equal but for a leading slash, or
    *wanted* is its last path segments. The binding's ``names_action`` matches
    a claim to the sent samples the same way."""
    f, w = full.lstrip("/"), wanted.lstrip("/")
    return f == w or f.endswith("/" + w)


def _declared_action(action_name: str, infos) -> str:
    """The declared name of the action in *infos* that *action_name* names.

    Ports, claims and the binding carry the declared name, so
    ``/rebind/fib`` binds the server declared as ``/rebind/fib``.
    ``_check_action_short_names`` keeps the match unique.
    """
    for info in infos:
        if (_names_action(info.action_name, action_name)
                or _names_action(action_name, info.action_name)):
            return info.action_name
    return action_name


_ACTION_PORT_NAME = {
    "goal_req": action_to_goal_req_port_name,
    "result_req": action_to_result_req_port_name,
    "cancel_req": action_to_cancel_req_port_name,
    "goal_resp": action_to_goal_resp_port_name,
    "result": action_to_result_port_name,
    "cancel_resp": action_to_cancel_resp_port_name,
    "feedback": action_to_feedback_port_name,
}


# What a client callback or a server reaction can send.
_CLIENT_SENDS = ("goal_req", "result_req", "cancel_req")


_SERVER_SENDS = ("goal_resp", "result", "cancel_resp", "feedback")


def _action_claims(short: str, channels: tuple[str, ...]) -> list[tuple[str, str, str]]:
    """``(port, action, channel)`` per channel of action *short*."""
    return [(_ACTION_PORT_NAME[c](short), short, c) for c in channels]


def _action_claim_line(port: str, short: str, channel: str) -> str:
    """Raise *port* by the samples this invocation sent on *channel*.

    Two claims of one reaction add up, and a reaction that sent nothing leaves
    the port absent, so a port event always stands for real samples.
    """
    esc = short.replace('"', '\\"')
    return (
        f'{{ int n = ros2_lf_action_sent("{esc}", {_ACTION_CHANNEL[channel]}); '
        f"if (n > 0) {{ {_stub_add(port, 'n')} }} }}"
    )


def _callback_action_claims(
    cb: CallbackInfo, node_info: NodeInfo,
) -> list[tuple[str, str, str]]:
    """Action channels a timer or subscription callback may send on.

    Every request channel of each action client it uses (a cancel or a result
    request may come from any client callback), and feedback and result of
    each action server it publishes on. ``?`` (the analysis could not name the
    server) claims every server of the node. A claim that sees no send costs
    nothing, so the over-approximation never fires a port.
    """
    claims: list[tuple[str, str, str]] = []
    for action_name in cb.action_clients_used:
        claims += _action_claims(
            _declared_action(action_name, node_info.action_clients), _CLIENT_SENDS)
    servers = [a.action_name for a in node_info.action_servers]
    published = dict.fromkeys([*cb.feedback_published, *cb.result_published])
    for action_name in published:
        targets = servers if action_name == "?" else [
            _declared_action(action_name, node_info.action_servers)]
        for short in targets:
            if short in servers:
                claims += _action_claims(short, ("feedback", "result"))
    return list(dict.fromkeys(claims))


def _node_action_claims(node_info: NodeInfo) -> list[tuple[str, str, str]]:
    """Every action channel a callback of *node_info* can send on.

    The request channels of each action client and feedback and result of each
    action server. A reaction that runs a service or action callback claims all
    of them: a result callback of action A may send a goal on action B, and a
    service callback may finish a goal. A claim that sees no send costs
    nothing, so the over-approximation never fires a port.
    """
    claims: list[tuple[str, str, str]] = []
    for acli in node_info.action_clients:
        claims += _action_claims(acli.action_name, _CLIENT_SENDS)
    for asrv in node_info.action_servers:
        claims += _action_claims(asrv.action_name, ("feedback", "result"))
    return list(dict.fromkeys(claims))


def _check_action_short_names(node_info: NodeInfo) -> None:
    """Refuse two actions of one node whose names end in the same segment.

    The binding matches a claim to the sent samples by name, a bare ``move``
    also naming ``/x/move``, so two such actions would share counts.
    ``/left/move`` and ``/right/move`` name neither one the other, and
    their ports carry the declared names, so they pass.
    """
    names = list(dict.fromkeys(
        a.action_name.strip("/")
        for a in (*node_info.action_servers, *node_info.action_clients)))
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if _names_action(a, b) or _names_action(b, a):
                raise ValueError(
                    f"Node {node_info.class_name!r}: action {a!r} ends in the whole name "
                    f"{b!r} or the other way round. Their send counts would be shared, so "
                    "rcllf refuses the node. Give one of them a name that is "
                    "not a path suffix of the other."
                )


def _build_action_reactions(
    node_info: NodeInfo,
    *,
    binding_key: str | None = None,
    external: set[str] | frozenset[str] = frozenset(),
) -> list[tuple[str | None, LFReaction]]:
    """Build action-specific reactions not driven by timer/sub triggers.

    Returns a list of (callback_group_name_or_None, LFReaction) pairs so the
    caller can route each reaction into the correct group sub-reactor.

    Every channel is a counted port. A receiving reaction takes
    exactly the port's count of samples, waiting a bounded time for each, and
    then claims what its callbacks sent in turn:

    - action_goal_server: goal_req, takes goal requests (handle_goal,
      handle_accepted), claims goal_resp, feedback and result
    - action_result_server: result_req, takes result requests, claims result
      (an answer for a goal that is already terminal)
    - action_cancel_server: cancel_req, takes cancel requests (handle_cancel),
      claims cancel_resp, feedback and result
    - action_goal_cb, action_feedback, action_result_cb, action_cancel_cb: the
      client's goal response, feedback, result and cancel response

    Each of them but the result server also claims every channel of
    ``_node_action_claims``, so a result callback of one action that sends a
    goal on another raises that action's port. Feedback and results a server
    sends later come from the user's own timer or subscription callbacks, which
    claim them (``_callback_action_claims``).

    A node with action servers also gets one reaction(shutdown) in its first
    server's group (item 6). It runs the pre-shutdown callbacks the binding kept
    for the node under the first goal server's RID and claims the same node-wide
    channels, so a goal those callbacks abort sends its result in a reaction.

    Two actions of the node whose names end in the same segment are refused
    (``_check_action_short_names``).

    A server whose short name is in *external* has no client inside the LF
    system. One physical action, scheduled by the binding
    when a request arrives, triggers its three reactions, and each takes the
    count of its own entity that arrived since it last ran.
    """
    tagged: list[tuple[str | None, LFReaction]] = []
    class_san = sanitize_lf_identifier(
        binding_key if binding_key is not None else node_info.class_name
    )

    def reaction(trigger: str, invoke: str, rid_cb: str, short: str,
                 sends: tuple[str, ...], kind: str,
                 ext: tuple[str, str, int] | None = None) -> LFReaction:
        rid_macro = f"RID_{class_san}_{sanitize_lf_identifier(rid_cb)}"
        esc = short.replace('"', '\\"')
        # GetResult runs no user callback, so it sends only the result.
        wide = node_claims if kind != "action_result_server" else []
        claims = list(dict.fromkeys([*_action_claims(short, sends), *wide]))
        count = f"{trigger}->value"
        ext_action = ext_rid = None
        if ext is not None:
            # ext = (physical action, goal server RID macro, entity)
            trigger, ext_rid, entity = ext
            ext_action = trigger
            count = f"ros2_lf_action_external_pending(self, {ext_rid}, {entity})"
        lines = [f'{invoke}(self, {rid_macro}, "{esc}", {count});']
        lines += [_action_claim_line(*c) for c in claims]
        return LFReaction(
            triggers=[trigger], effects=[c[0] for c in claims],
            body="\n".join(lines), kind=kind,
            external_action=ext_action, external_register_rid=ext_rid,
        )

    # A RID without a user callback gets a synthesized name. With several
    # servers (or clients) on one node it names the action too, so two RIDs
    # never share a macro.
    def synth(name: str, short: str, several: bool) -> str:
        return f"{name}_{sanitize_lf_identifier(short)}" if several else name

    _check_action_short_names(node_info)
    node_claims = _node_action_claims(node_info)
    several_srv = len(node_info.action_servers) > 1
    for asrv in node_info.action_servers:
        # Ports, claims, RIDs and the binding take the declared name.
        short = name = asrv.action_name
        grp = asrv.callback_group
        goal_cb = asrv.goal_callback or synth("handle_goal", short, several_srv)

        def ext(entity: int) -> tuple[str, str, int] | None:
            if short not in external:
                return None
            goal_rid = f"RID_{class_san}_{sanitize_lf_identifier(goal_cb)}"
            return (external_action_server_name(short), goal_rid, entity)

        tagged.append((grp, reaction(
            action_to_goal_req_port_name(name), "ros2_lf_invoke_action_goal_server",
            goal_cb, name, ("goal_resp", "feedback", "result"), "action_goal_server",
            ext(0),
        )))
        # GetResult has no user callback.
        tagged.append((grp, reaction(
            action_to_result_req_port_name(name), "ros2_lf_invoke_action_result_server",
            synth("get_result_callback", short, several_srv), name, ("result",),
            "action_result_server", ext(1),
        )))
        tagged.append((grp, reaction(
            action_to_cancel_req_port_name(name), "ros2_lf_invoke_action_cancel_server",
            asrv.cancel_callback or synth("handle_cancel", short, several_srv), name,
            ("cancel_resp", "feedback", "result"), "action_cancel_server", ext(2),
        )))

    if node_info.action_servers:
        first = node_info.action_servers[0]
        first_short = first.action_name
        first_goal = first.goal_callback or synth("handle_goal", first_short, several_srv)
        claims = node_claims
        lines = [
            "ros2_lf_action_server_shutdown(self, "
            f"RID_{class_san}_{sanitize_lf_identifier(first_goal)});"
        ]
        lines += [_action_claim_line(*c) for c in claims]
        tagged.append((first.callback_group, LFReaction(
            triggers=["shutdown"], effects=[c[0] for c in claims],
            body="\n".join(lines), kind=ACTION_SHUTDOWN_KIND,
        )))

    several_cli = len(node_info.action_clients) > 1
    for acli in node_info.action_clients:
        short = name = acli.action_name
        grp = acli.callback_group
        # async_cancel_goal returns a future, not a callback, so the cancel
        # response RID gets a synthesized name per action.
        for port, cb_name, kind in (
            (action_to_goal_resp_port_name(name),
             acli.goal_response_callback
             or synth("goal_response_callback", short, several_cli), "action_goal_cb"),
            (action_to_feedback_port_name(name),
             acli.feedback_callback or synth("feedback_callback", short, several_cli),
             "action_feedback"),
            (action_to_result_port_name(name),
             acli.result_callback or synth("result_callback", short, several_cli),
             "action_result_cb"),
            (action_to_cancel_resp_port_name(name),
             f"cancel_response_callback_{sanitize_lf_identifier(short)}", "action_cancel_cb"),
        ):
            tagged.append((grp, reaction(
                port, "ros2_lf_invoke_action_client_cb", cb_name, name, _CLIENT_SENDS, kind,
            )))

    return tagged
