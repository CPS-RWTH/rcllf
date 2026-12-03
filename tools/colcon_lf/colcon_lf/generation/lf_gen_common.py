# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Shared names of the LF generator.

Concern: the vocabulary every part of the generator uses: generated port types,
reaction kinds, correspondence port and action names, the per-node
correspondence plan (``_NodeCorr``), the emit-line helpers of reaction bodies
and the endpoint port naming. Split out of ``lf_generator``;
``lf_generator`` re-exports every name.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field

from colcon_lf.comm_analysis.topic_mapper import resolve_name
from colcon_lf.generation.lf_model import (
    LFPort,
    LFReaction,
)
from colcon_lf.generation.lf_naming import topic_to_port_name
from colcon_lf.generation.node_identity import NodeIdentity
from colcon_lf.node_analysis.models import NodeInfo


# Default declared logical-time offset (LF `after`, LET-style) used when no
# per-link value is given. Not a latency measurement; a measured DDS WCET may
# inform the choice of a link's after_delay_ns, but the value itself is the
# logical-time contract, not the measurement. See docs/concepts/time-and-coordination.md.
DEFAULT_AFTER_DELAY_NS = 0


# Stub port type: the payload goes over DDS. The value counts the writes of
# the port at one tag: LF keeps one value per port per tag, so
# every writer adds one and every reader runs once per counted write.
STUB_TYPE = "stub_t"


# Input of every group sub-reactor, written by the node reactor's
# bind startup reaction and read (non-triggering) by every reaction that runs
# user code, so bind precedes the first dispatch at tag 0 by LF precedence,
# not by timing. Prefixed so no topic port (topic_to_port_name) can collide.
BIND_PORT = "rcllf_bound"


# Publication correspondence (D4): LF type of an admitted edge's
# port (typedef in ros2_lf_binding.h) and the reaction kinds that get no RID.
CORR_PORT_TYPE = "rcllf_corr_t"


# The node reactor's merge of one output port written by several
# group sub-reactors runs no user code either.
PORT_MERGE_KIND = "port_merge"


# The reaction that sends an egress edge's records of one time.
XCORR_FLUSH_KIND = "corr_flush"


# An action server node's reaction(shutdown). It runs under
# the RID of the node's first goal server, so it gets none of its own.
ACTION_SHUTDOWN_KIND = "action_shutdown"


# The BNA synchronizer's startup input declaration, wake and
# shutdown close run no user code either.
BNA_DECLARE_KIND = "bna_declare"


BNA_WAKE_KIND = "bna_wake"


BNA_CLOSE_KIND = "bna_close"


BNA_WAKE_ACTION = "bna_wake"


# The rcllf_tf2::AcquisitionLookup deadline wake and shutdown
# reactions of a node with an adapter.
TF2_WAKE_KIND = "tf2_wake"


TF2_CLOSE_KIND = "tf2_close"


TF2_WAKE_ACTION = "tf2_wake"


# The startup wake that arms a subscription's logical deadline
# window (the drain at (start, 1)); it needs no RID and no bound node (its one
# binding call, ros2_lf_corr_claim_wake, reads neither).
CORR_SILENCE_ARM_KIND = "corr_silence_arm"


CORR_NO_RID_KINDS = frozenset({
    "corr_arrive", "corr_close", PORT_MERGE_KIND, XCORR_FLUSH_KIND, ACTION_SHUTDOWN_KIND,
    BNA_DECLARE_KIND, BNA_WAKE_KIND, BNA_CLOSE_KIND, CORR_SILENCE_ARM_KIND,
    TF2_WAKE_KIND, TF2_CLOSE_KIND,
})


# Shutdown and startup reactions that need no bound node (no BIND_PORT source).
_UNBOUND_KINDS = frozenset({
    "corr_close", BNA_DECLARE_KIND, BNA_CLOSE_KIND, CORR_SILENCE_ARM_KIND, TF2_CLOSE_KIND,
})


def corr_port_name(edge_id: int) -> str:
    """Port of admitted edge *edge_id* (publisher output, subscriber input)."""
    return f"corr_e{edge_id}"


# A cross-federate edge carries the records themselves (D1), in a
# fixed-size struct of at most RCLLF_XCORR_MAX records (ros2_lf_binding.h).
XCORR_PORT_TYPE = "rcllf_xcorr_t"


XFED_RECORD_CAP = 8


# A legacy stub topic link across federates carries its
# write count together with the writer's tag log events since its last
# trigger, so the receiver's take drops a late sample by tag (ros2_lf_binding.h).
XTAG_PORT_TYPE = "rcllf_xtag_t"


def xcorr_port_name(edge_id: int) -> str:
    """Inner port of cross-federate edge *edge_id* (the federate's local id)."""
    return f"xcorr_e{edge_id}"


def xcorr_outer_port_name(global_id: int) -> str:
    """Federate port and top-level link of cross-federate edge *global_id*."""
    return f"xcorr_g{global_id}"


def xcorr_flush_action_name(edge_id: int) -> str:
    """Logical action that sends egress edge *edge_id*'s records."""
    return f"xcorr_flush_e{edge_id}"


def corr_drain_action_name(edge_id: int) -> str:
    """Subscriber-side logical action that paces the edge's drain."""
    return f"corr_drain_e{edge_id}"


@dataclass
class _NodeCorr:
    """Per-node view of the admitted edges."""

    # publishing callback -> admitted edge ids it emits, in edge order
    pub_edges: dict[str, list[int]] = field(default_factory=dict)
    # subscription callback -> its admitted edge id, the lead (lowest id) of
    # its fan-in group, which names the drain
    sub_edges: dict[str, int] = field(default_factory=dict)
    # subscription callback -> every member edge id of its group, ascending
    sub_members: dict[str, list[int]] = field(default_factory=dict)
    # node-local topics whose stub port is gone (no legacy edge left)
    dropped_pub_topics: set[str] = field(default_factory=set)
    dropped_sub_topics: set[str] = field(default_factory=set)
    # Subscription callback on a declared external topic -> the
    # physical action (fed by the binding's ingress thread) that triggers it.
    external_subs: dict[str, str] = field(default_factory=dict)
    # Short names of this node's action servers whose action
    # has no client inside the LF system. A physical action triggers them.
    external_actions: set[str] = field(default_factory=set)
    # Edge ids whose other end is in another federate, and the
    # publishing callback -> egress edges whose close reaction it carries.
    remote: set[int] = field(default_factory=set)
    egress_close: dict[str, list[int]] = field(default_factory=dict)
    # Egress edges sent at the publishing tag, every
    # egress edge without the flush (``xfed_flush``). The publishing reaction
    # sends their records itself over `after d`, d = 0 included.
    zero: set[int] = field(default_factory=set)
    # Self edges (publisher node == subscriber node). They have no
    # port: the publishing reaction arrives its records itself and schedules
    # the drain action, so its effect is that action.
    local: set[int] = field(default_factory=set)
    # In-process d = 0 edges (``corr_same_tag``). Their drain takes
    # the port as a trigger and runs the first record at the publication tag.
    same_tag: set[int] = field(default_factory=set)
    # Subscription callback of a legacy (unadmitted) edge -> the
    # edge's reason, and the BNA sync input callbacks -> input index (0 anchor).
    legacy_reasons: dict[str, str] = field(default_factory=dict)
    # Subscription callbacks of legacy edges that replay the publisher's
    # constructor sample at the start tag (``CorrEdge.replay``).
    replay_subs: set[str] = field(default_factory=set)
    bna_inputs: dict[str, int] = field(default_factory=dict)
    # BNA input callbacks (lf_clock stamps) -> declared max_stamp_lag ns.
    bna_stamp_lag: dict[str, int] = field(default_factory=dict)
    # Subscription callback -> the link delays d in ns of every
    # admitted edge into it (a fan-in group may mix them; the mf-sync/1 domain
    # needs one common d over all edges into the inputs).
    sub_delays: dict[str, set[int]] = field(default_factory=dict)
    # A legacy edge carries no subscription callback, so its reason
    # is also kept per subscribed topic for the sync input refusal.
    legacy_topic_reasons: dict[str, str] = field(default_factory=dict)

    def port(self, edge_id: int) -> str:
        return xcorr_port_name(edge_id) if edge_id in self.remote else corr_port_name(edge_id)

    def emit_effect(self, edge_id: int) -> str:
        """What a publishing reaction writes: the port, the flush action of an
        egress edge, the port of a d = 0 egress edge, or
        the drain action of a self edge."""
        if edge_id in self.zero:
            return xcorr_port_name(edge_id)
        if edge_id in self.remote:
            return xcorr_flush_action_name(edge_id)
        if edge_id in self.local:
            return corr_drain_action_name(edge_id)
        return corr_port_name(edge_id)

    def sub_trigger(self, edge_id: int) -> str:
        """What triggers a subscription: the drain action of a self edge,
        else the edge's port (an ingress edge's ``xcorr_e``,
        never its egress flush action)."""
        if edge_id in self.local:
            return corr_drain_action_name(edge_id)
        return self.port(edge_id)

    def is_local_sub(self, cb_name: str) -> bool:
        return self.sub_edges.get(cb_name) in self.local

    def ports(self) -> list[LFPort]:
        # An edge written by several callbacks is one port.
        out_ids = dict.fromkeys(
            e for ids in self.pub_edges.values() for e in ids if e not in self.local)
        out = [LFPort(name=self.port(e), type=self._type(e), direction="output")
               for e in out_ids]
        inp = [LFPort(name=self.port(e), type=self._type(e), direction="input")
               for ids in self.sub_members.values() for e in ids if e not in self.local]
        return out + inp

    def sub_ports(self, cb_name: str) -> list[str]:
        """The input ports of a subscription's fan-in group members."""
        return [self.port(e) for e in self.sub_members.get(cb_name, []) if e not in self.local]

    def _type(self, edge_id: int) -> str:
        return XCORR_PORT_TYPE if edge_id in self.remote else CORR_PORT_TYPE


_NO_CORR = _NodeCorr()


# Every action channel is a counted port. A reaction raises it by
# the number of samples the binding saw it send on that channel during this
# invocation (ros2_lf_action_sent, fed by the executable-side action gate), so
# a port event exists only for a real send and carries how many samples the
# receiving reaction takes. There are no poll timers.
ACTION_PORT_TYPE = "int"


# rcllf_action_channel values (ros2_lf_binding/action_gate_api.h).
_ACTION_CHANNEL = {
    "goal_req": "RCLLF_ACTION_GOAL_REQ",
    "result_req": "RCLLF_ACTION_RESULT_REQ",
    "cancel_req": "RCLLF_ACTION_CANCEL_REQ",
    "goal_resp": "RCLLF_ACTION_GOAL_RESP",
    "result": "RCLLF_ACTION_RESULT_RESP",
    "cancel_resp": "RCLLF_ACTION_CANCEL_RESP",
    "feedback": "RCLLF_ACTION_FEEDBACK",
}


# Logical delay of the feedback, result and request relays (goal_req and
# goal_resp use the link delay, 0 by default). A delay on
# every action connection also keeps the request and response reactions free
# of zero-delay cycles. Why 1 msec: it is the value the action evidence
# was recorded with (identical client tags in 10 of 10 federated runs). Any other d > 0 keeps the
# order and moves the client's feedback and result tags by d; d = 0 would put
# them at (t, m + 1) and has no run, so the cross-federate rule leaves this value alone.
ACTION_ASYNC_AFTER_DELAY_NS = 1_000_000  # 1 msec


def _stub_add(port: str, n: str = "1") -> str:
    """Add *n* writes to stub port *port* at this tag.

    Reads back what earlier reactions of this reactor set at this tag, so
    several writers of one port in one callback group are all counted. A
    checked add exits the program instead of letting the count wrap, as the
    merge does.
    """
    return (
        f"{{ stub_t rcllf_c = {port}->is_present ? {port}->value : 0; "
        f"if (__builtin_add_overflow(rcllf_c, {n}, &rcllf_c)) {{ lf_print_error_and_exit("
        f'"rcllf: write count of port \'{port}\' overflows int"); }} '
        f"lf_set({port}, rcllf_c); }}"
    )


def _if_ran(invoke: str, writes: list[str]) -> list[str]:
    """Count *writes* only when the *invoke* statement ran a callback.

    The legacy invokes return 1 for a callback that ran and 0 for an empty
    take, an inactive lifecycle node or a shutdown in progress; a write
    counted for a callback that did not run would make the subscriber take a
    message of a later tag.
    """
    if not writes:
        return [invoke]
    return [f"if ({invoke.rstrip(';')} > 0) {{"] + [f"    {w}" for w in writes] + ["}"]


def _count_publishes() -> bool:
    """Count publishes, not callback runs, on legacy stub ports (P17e, default since P17f).

    A timer or subscription callback raises each publisher stub port by the
    publishes the binding saw on that topic during the invoke
    (``ros2_lf_topic_sent``), so a callback that publishes nothing triggers
    nothing downstream, and the subscription invoke learns how many writes of
    its trigger remain (``ros2_lf_invoke_sub_n``), which the take debt rule
    needs. ``RCLLF_COUNT_PUBLISHES=0`` at generation time restores one write
    per callback run, for nodes that publish from threads the binding does not
    see. Their subscriptions then call ``ros2_lf_invoke_sub``, whose misses owe
    no debt, because an empty trigger looks like a late payload (P17f).
    """
    return os.environ.get("RCLLF_COUNT_PUBLISHES", "") != "0"


def _sent_add(port: str, rid_macro: str, topic: str) -> str:
    """Raise stub *port* by the publishes on *topic* of the last invoke (P17e)."""
    esc = topic.replace('"', '\\"')
    return (
        f'{{ int n = ros2_lf_topic_sent({rid_macro}, "{esc}"); '
        f"if (n > 0) {{ {_stub_add(port, 'n')} }} }}"
    )


def _service_sent_add(port: str, rid_macro: str, service: str) -> str:
    """Raise request *port* by the requests sent on *service* (review round 5, O1-2).

    A callback that sends no request (its client found no server, a branch
    skipped the send) writes nothing, so the server runs no handler for a
    request that does not exist, and two sends write twice.
    """
    esc = service.replace('"', '\\"')
    return (
        f'{{ int n = ros2_lf_service_sent({rid_macro}, "{esc}"); '
        f"if (n > 0) {{ {_stub_add(port, 'n')} }} }}"
    )


def _per_write(port: str, lines: list[str]) -> list[str]:
    """Run *lines* once per write the present stub *port* carries."""
    return (
        [f"for (stub_t rcllf_k = {port}->is_present ? {port}->value : 0; rcllf_k > 0; "
         "rcllf_k--) {"]
        + [f"    {line}" for line in lines]
        + ["}"]
    )


def _sub_port_name(node_info: NodeInfo | None, topic: str) -> str:
    """Input port name of *node_info*'s subscription on node-local *topic*.

    A node that also publishes *topic* would declare its input
    under its output port's name, which lfc rejects as a duplicate variable,
    so that input gets an ``_in`` suffix.
    """
    name = topic_to_port_name(topic)
    if node_info is not None and any(
        topic_to_port_name(p.topic) == name for p in node_info.publishers
    ):
        return f"{name}_in"
    return name


def bna_input_callback(sync_callback: str, member: str) -> str:
    """The synthetic callback of one sync input (``message_filters_scan``)."""
    return f"{sync_callback}_via_{member.strip('_')}"


def _ports_for_reactions(
    reactions: list[LFReaction],
    port_type_map: dict[str, str],
    port_lf_type: str,
    *,
    exclude_triggers: set[str] | None = None,
) -> list[LFPort]:
    """Return the LFPort list (inputs + outputs) needed by a set of reactions.

    Used to add service/action ports to group sub-reactors that own those
    reactions. *exclude_triggers* names triggers that are actually timers.
    Without it, a reaction triggered by a timer would get a spurious ``input``
    port declared for the timer's name.
    """
    exclude = set(exclude_triggers or ())
    # External action servers are triggered by a physical action,
    # and an action server node's shutdown abort (item 6) by shutdown.
    exclude |= {r.external_action for r in reactions if r.external_action}
    exclude |= {"startup", "shutdown"}
    needed_inputs: set[str] = set()
    needed_outputs: set[str] = set()
    for r in reactions:
        for t in r.triggers:
            if t not in exclude:
                needed_inputs.add(t)
        for e in r.effects:
            needed_outputs.add(e)
    ports: list[LFPort] = []
    for inp in sorted(needed_inputs):
        lf_type = port_type_map.get(inp, port_lf_type)
        ports.append(LFPort(name=inp, type=lf_type, direction="input"))
    for out in sorted(needed_outputs):
        lf_type = port_type_map.get(out, port_lf_type)
        ports.append(LFPort(name=out, type=lf_type, direction="output"))
    return ports


def _topic_path_segments(topic: str) -> list[str]:
    """Split a topic string into its non-empty '/'-separated path segments."""
    return [seg for seg in topic.strip("/").split("/") if seg]


def _endpoint_port_names(
    resolved_topic: str,
    infos: list,
    sub_node: NodeInfo | None = None,
    scope: NodeIdentity | None = None,
) -> list[str]:
    """Declared port names of the endpoints in *infos* on *resolved_topic*.

    Every endpoint ``_match_endpoint_infos`` finds counts, so two declared
    subscriptions that a launch remap joins on one topic give two ports.
    Names follow the identical ``topic_to_port_name`` call
    ``_build_ports`` used for the declaration, in declaration order, without
    repeats (two subscriptions on one declared topic share one port). Pass
    *sub_node* when *infos* are its subscribers, so the name follows
    ``_sub_port_name``. Empty when nothing matches, the caller
    then falls back.

    Several names count only when resolved names confirm every match, that
    is with a launch identity or when every match's absolute name equals
    *resolved_topic*. Unconfirmed suffix matches with several names are
    ambiguous and give an empty list, the old fallback.
    """
    matches = _match_endpoint_infos(resolved_topic, infos, scope)
    names: list[str] = []
    for info in matches:
        name = (_sub_port_name(sub_node, info.topic) if sub_node is not None
                else topic_to_port_name(info.topic))
        if name not in names:
            names.append(name)
    confirmed = (scope is not None and scope.from_launch) or all(
        resolve_name(m.topic, None, []) == resolved_topic for m in matches)
    return names if len(names) == 1 or confirmed else []


def _match_endpoint_infos(
    resolved_topic: str, infos: list, scope: NodeIdentity | None = None,
    attr: str = "topic",
) -> list:
    """Every info of one node whose topic matches *resolved_topic*.

    *attr* names the info field holding the declared name: ``topic`` for
    publishers and subscriptions, ``service_name`` for service endpoints.

    With a launch identity (*scope* from a launch action) an endpoint matches
    when its name, resolved with the node's namespace and remaps by the
    analyzer's own ``resolve_name``, equals *resolved_topic*. Without one the node-local topic must be a path suffix of
    *resolved_topic* or vice versa, and when several
    endpoints match that way the ones whose absolute name equals
    *resolved_topic* win. A private ``~/x`` name expands with the scope's node
    name and namespace either way.
    """
    if scope is not None and scope.from_launch:
        ns = scope.namespace or None
        remaps = list(scope.remappings)
        return [i for i in infos if getattr(i, attr) and resolve_name(
            getattr(i, attr), ns, remaps, scope.node_name) == resolved_topic]

    def local_name(info) -> str:
        name = getattr(info, attr)
        if scope is not None and name and name.startswith("~"):
            return resolve_name(name, scope.namespace or None, [], scope.node_name)
        return name

    resolved_segs = _topic_path_segments(resolved_topic)
    matches = []
    for info in infos:
        local_segs = _topic_path_segments(local_name(info))
        if not local_segs:
            continue
        if (
            local_segs == resolved_segs[-len(local_segs):]
            or resolved_segs == local_segs[-len(resolved_segs):]
        ):
            matches.append(info)
    exact = [m for m in matches if resolve_name(local_name(m), None, []) == resolved_topic]
    if exact and len({getattr(m, attr) for m in matches}) > 1:
        return exact
    return matches


def _declared_stem(
    resolved: str, infos: list, scope: NodeIdentity | None, *, attr: str,
    node_key: str, kind: str,
) -> str:
    """The one declared name ``_build_ports`` named this endpoint's ports from.

    Matched like a topic endpoint (``_endpoint_port_names``), so ``/rebind/add``
    keeps ``rebind_add_req`` and a node-local ``add`` keeps ``add_req``. No match, or several declared names on *resolved*, is a generation
    error: any other stem names a port the node does not declare, which lfc
    rejects.
    """
    names = sorted({getattr(i, attr) for i in _match_endpoint_infos(
        resolved, infos, scope, attr=attr)})
    if len(names) == 1:
        return names[0]
    if names:
        raise ValueError(
            f"Node {node_key!r}: {kind} names {', '.join(map(repr, names))} all resolve "
            f"to {resolved!r}; one LF connection cannot pick between their ports, "
            "rename or remap them apart"
        )
    raise ValueError(
        f"Node {node_key!r}: no declared {kind} resolves to {resolved!r}, so there is "
        "no port to connect"
    )
