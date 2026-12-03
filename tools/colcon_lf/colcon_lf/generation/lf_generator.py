# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Convert a SystemGraph into an LF intermediate model.

Entry point: ``generate_lf_system(graph) -> LFSystem``

This module keeps the entry point, reactor assembly and the connections. The
other concerns live in ``lf_gen_common`` (shared names), ``lf_gen_reactions``
(ports, timers, reactions), ``lf_gen_fan_in``, ``lf_gen_admission``,
``lf_gen_sizing`` and ``lf_gen_xfed`` (correspondence edges); this module
re-exports every name they define.
"""

from __future__ import annotations

import dataclasses
import logging
import warnings

from colcon_lf.comm_analysis.endpoints import endpoint_key_map
from colcon_lf.comm_analysis.models import ServiceConnection, SystemCommunication
from colcon_lf.generation.binding_key import build_binding_keys
from colcon_lf.generation.lf_model import (
    CorrEdge,
    LFConnection,
    LFPhysicalAction,
    LFPort,
    LFReaction,
    LFReactor,
    LFReactorInstance,
    LFSystem,
    LFTimer,
)
from colcon_lf.generation.lf_naming import (
    callback_to_timer_name,
    class_name_to_reactor_name,
    launch_stem_to_reactor_name,
    sanitize_lf_identifier,
    service_to_request_port_name,
    service_to_response_port_name,
    topic_to_port_name,
)
from colcon_lf.exec_config.connections import LinkDelays
from colcon_lf.exec_config.resolve import CorrBoundsConfig
from colcon_lf.generation.lf_time import parse_lf_time_ns
from colcon_lf.generation.node_identity import NodeIdentity, build_node_identities
from colcon_lf.graph.models import SystemGraph
from colcon_lf.node_analysis.models import (
    ActionClientInfo,
    ActionServerInfo,
    CallbackGroupInfo,
    CallbackInfo,
    NodeInfo,
    ServiceClientInfo,
    ServiceServerInfo,
)
from colcon_lf.generation.lf_gen_common import (  # noqa: F401
    DEFAULT_AFTER_DELAY_NS,
    STUB_TYPE,
    BIND_PORT,
    CORR_PORT_TYPE,
    PORT_MERGE_KIND,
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
    CORR_NO_RID_KINDS,
    _UNBOUND_KINDS,
    corr_port_name,
    XCORR_PORT_TYPE,
    XFED_RECORD_CAP,
    XTAG_PORT_TYPE,
    xcorr_port_name,
    xcorr_outer_port_name,
    xcorr_flush_action_name,
    corr_drain_action_name,
    _NodeCorr,
    _NO_CORR,
    ACTION_PORT_TYPE,
    _ACTION_CHANNEL,
    ACTION_ASYNC_AFTER_DELAY_NS,
    _stub_add,
    _if_ran,
    _count_publishes,
    _sent_add,
    _service_sent_add,
    _per_write,
    _sub_port_name,
    bna_input_callback,
    _ports_for_reactions,
    _topic_path_segments,
    _endpoint_port_names,
    _match_endpoint_infos,
    _declared_stem,
)
from colcon_lf.generation.lf_gen_xfed import (  # noqa: F401
    XfedContext,
    _bna_input_callbacks,
    _xfed_refusal,
    xfed_zero_link,
    xfed_flush,
    xfed_split_drain,
)
from colcon_lf.generation.lf_gen_fan_in import (  # noqa: F401
    _sum_body,
    fan_in_port_name,
    topic_fan_in,
    route_fan_in,
    _landing_delay_ns,
    fan_in_tag_errors,
    xtag_publisher_errors,
    xtag_publisher_count,
    _merge_fan_in,
    _judge_fan_in_group,
    _fan_in_refusal,
    _fan_in_note,
)
from colcon_lf.generation.lf_gen_reactions import (  # noqa: F401
    _build_ports,
    _build_timers,
    _ms_to_lf_time,
    _make_timer,
    _build_physical_actions,
    _build_pub_port_map,
    _corr_sub_triggers,
    external_action_name,
    external_action_server_name,
    _rid_macro,
    _external_inputs,
    _add_external_subs,
    _add_external_actions,
    _corr_logical_actions,
    _corr_emit_line,
    _xcorr_flush_reaction,
    _corr_resched_lines,
    _corr_resched_line,
    _build_corr_sub_reactions,
    _corr_close_reaction,
    _build_external_sub_reaction,
    _INVOKE_RID,
    output_deadline_arm_line,
    _arm_output_deadlines,
    _timers_first,
    _build_reactions,
    _check_bna_stamp_provenance,
    _mark_bna_stamp_lag,
    _with_bna_inputs,
    _check_sync_inputs,
    _order_sync_drains,
    _add_bna_reactions,
    _add_tf2_reactions,
    _build_lfc_body,
    _SrvMaps,
    _build_srv_maps,
    _build_srv_reactions,
    _names_action,
    _declared_action,
    _ACTION_PORT_NAME,
    _CLIENT_SENDS,
    _SERVER_SENDS,
    _action_claims,
    _action_claim_line,
    _callback_action_claims,
    _node_action_claims,
    _check_action_short_names,
    _build_action_reactions,
)
from colcon_lf.generation.lf_gen_sizing import (  # noqa: F401
    _Unsized,
    _UINT32_MAX,
    _INT64_MAX,
    _sync_calls_per_input,
    _reader_depth,
    _CorrRates,
    _size_corr_edges,
    local_now,
    _warn_local_only_timeouts,
    _check_corr_widths,
)
from colcon_lf.generation.lf_gen_admission import (  # noqa: F401
    _link_delay_ns,
    _callback_reaction_kind,
    _runs_inside_reactions,
    _tf2_static_edge,
    _replays_constructor_sample,
    _corr_refusal,
    _twin_subscriptions,
    _callback_reactor,
    _build_corr_edges,
    _refuse_unused_input_periods,
    _node_corr_from_edges,
    local_split_drain,
    corr_same_tag,
    _feeds_topic,
    _causality_loops,
    _ms,
    _warn_cross_federate_join_spill,
    _refuse_causality_loops,
    plan_federated_corr,
)

log = logging.getLogger(__name__)


def apply_timer_period_overrides(
    node_name: str,
    node_info: NodeInfo,
    timer_period_overrides: dict[str, dict[str, float]] | None,
) -> NodeInfo:
    """Return *node_info* with the ``execution.yaml`` timer periods applied.

    ``timer_period_overrides`` is ``{node_key: {callback: period_ms}}`` from
    ``nodes.<node>.timers.<timer>.period``. The override wins over
    the analyzed ``period_ms``, null or not. The generator's timers and the
    binding's RID table both take their periods from here, so the timer the LF
    program fires and the period the binding matches handles by agree.
    """
    node_overrides = (timer_period_overrides or {}).get(node_name)
    if not node_overrides or not node_info.timers:
        return node_info
    return dataclasses.replace(
        node_info,
        timers=[
            dataclasses.replace(t, period_ms=node_overrides[t.callback])
            if t.callback in node_overrides else t
            for t in node_info.timers
        ],
    )


def apply_timer_offset_overrides(
    graph: SystemGraph,
    timer_offset_overrides: dict[str, dict[str, float]] | None,
) -> SystemGraph:
    """Return *graph* with the ``execution.yaml`` timer start offsets applied.

    ``timer_offset_overrides`` is ``{node_key: {callback: offset_ms}}`` from
    ``nodes.<node>.timers.<timer>.offset``. The override wins over
    the analyzed ``offset_ms``. The LF timer reads it in ``_make_timer``. The
    binding matches timer handles by period only, so the RID table needs no
    offset.
    """
    if not timer_offset_overrides:
        return graph
    nodes = dict(graph.nodes)
    for node_key, offsets in timer_offset_overrides.items():
        node_info = nodes[node_key]
        nodes[node_key] = dataclasses.replace(
            node_info,
            timers=[
                dataclasses.replace(t, offset_ms=offsets[t.callback])
                if t.callback in offsets else t
                for t in node_info.timers
            ],
        )
    return dataclasses.replace(graph, nodes=nodes)


def apply_sync_queue_params(graph: SystemGraph, resolved_model) -> SystemGraph:
    """Return *graph* with each synchronizer's parameter-read queue size resolved.

    A policy built as ``Policy(q)`` with
    ``q = declare_parameter("name", ...)`` records ``queue_param`` (the
    analysis cannot read the value). The resolved model holds the value the
    node gets at run time (launch inline, params file or the declared default,
    ``param:<node>/<name>#value``), so it becomes ``queue_size``, the Q of the
    ApproximateTime burst bound in ``_CorrRates.k``. An unresolved value
    leaves ``queue_size`` None and the edge without a proven bound.
    """
    values = {}
    for r in getattr(resolved_model, "records", None) or ():
        subj = r.subject or {}
        if subj.get("kind") == "param" and r.property == "value" and isinstance(r.value, int) \
                and not isinstance(r.value, bool):
            values[(subj.get("node"), subj.get("name"))] = r.value
    nodes = dict(graph.nodes)
    changed = False
    for key, info in graph.nodes.items():
        mf = info.message_filters
        if mf is None:
            continue
        syncs = []
        for s in mf.synchronizers:
            if s.queue_size is None and s.queue_param is not None:
                q = values.get((key, s.queue_param), values.get((info.name, s.queue_param)))
                if q is not None and q > 0:
                    s = dataclasses.replace(s, queue_size=q)
                    changed = True
            syncs.append(s)
        nodes[key] = dataclasses.replace(
            info, message_filters=dataclasses.replace(mf, synchronizers=syncs))
    return dataclasses.replace(graph, nodes=nodes) if changed else graph


def run_mode_target_options(*, fast: bool = False, timeout: str | None = None) -> dict:
    """Target options of the run mode. ``timeout`` ends the
    generated program at that logical time; it is validated and canonicalised
    (``20000 msec`` -> ``20 sec``). ``fast`` emits NO target property: lfc
    0.12 refuses ``fast: true`` in a program with physical actions, and every
    rcllf node reactor has one (the ``ingress_wake`` action). Fast mode is a
    reactor-c runtime argument instead, see :func:`run_mode_launch_args`;
    ``fast`` is accepted here so one call validates the whole option set."""
    from colcon_lf.generation.lf_time import format_lf_time_ns, parse_lf_time_ns

    del fast  # validated as a bool by argparse; no target property, see above
    options: dict = {}
    timeout_ns = parse_lf_time_ns(timeout, source="--timeout")
    if timeout_ns is not None:
        options["timeout"] = format_lf_time_ns(timeout_ns)
    return options


def run_mode_launch_args(*, fast: bool = False) -> list[str]:
    """reactor-c arguments the generated launch files bake in:
    ``-f true`` runs logical time as fast as the reactions allow instead of
    waiting for physical time. reactor-c reads the last ``-f`` it sees, so
    ``RCLLF_LF_ARGS="-f false"`` at launch turns a fast-generated program
    back to real time, and ``RCLLF_LF_ARGS="-f true"`` runs any program
    fast without regeneration."""
    return ["-f", "true"] if fast else []


LAUNCH_WORKERS_ARG = "rcllf_workers"


def launch_workers(graph: SystemGraph) -> int | None:
    """The ``rcllf_workers`` launch argument of the analyzed launch file, or None.

    A launch file can pin the LF worker count of the program
    generated from it by declaring ``DeclareLaunchArgument('rcllf_workers',
    default_value='<n>')``. Only the root file (the one passed to
    ``lf-analyze``) counts, so a launch file that includes it keeps the
    reactor-c default. A stock ``ros2 launch`` of the same file ignores the
    argument. reactor-c's ``-w`` (``RCLLF_LF_ARGS="-w N"`` at launch, or on the
    program's command line) still wins: ``determine_number_of_workers`` in
    ``reactor_threaded.c`` reads the target property only when no ``-w`` was
    given.
    """
    launch_graph = getattr(graph, "launch_graph", None)
    root = getattr(launch_graph, "root", None)
    for arg in getattr(root, "arguments", None) or []:
        if arg.name != LAUNCH_WORKERS_ARG:
            continue
        value = arg.default_value
        if value is None or not str(value).strip().isdigit() or int(value) <= 0:
            raise ValueError(
                f"launch argument '{LAUNCH_WORKERS_ARG}' in {root.file_path} must default "
                f"to an integer > 0, got {value!r}")
        return int(value)
    return None


def resolve_workers(graph: SystemGraph, config_workers: int | None) -> int | None:
    """The LF worker count from the execution config and the launch file.

    Either may set it; both set to different counts is a generation error
    rather than a silent choice.
    """
    from_launch = launch_workers(graph)
    if config_workers is not None and from_launch is not None and config_workers != from_launch:
        raise ValueError(
            f"the execution config sets workers: {config_workers}, the launch argument "
            f"'{LAUNCH_WORKERS_ARG}' {from_launch}; set one, or both to the same count")
    return config_workers if config_workers is not None else from_launch


def generate_lf_system(
    graph: SystemGraph,
    *,
    after_delay: str = "",  # Kept for backwards compat; after_delay_ns preferred
    after_delay_ns: int | None = None,
    target_lfc: bool = True,
    binding_keys: dict[str, str] | None = None,
    timer_period_overrides: dict[str, dict[str, float]] | None = None,
    federated: bool = False,
    external_topics: set[str] | None = None,
    corr_bounds: CorrBoundsConfig | None = None,
    corr_plan: list[CorrEdge] | None = None,
    ingress_capacity: dict[str, int] | None = None,
    stub_fan_in: dict[str, list[str]] | None = None,
    link_delays: LinkDelays | None = None,
    reaction_order: dict[str, str] | None = None,
    runtime_offsets: dict[str, set[str]] | None = None,
    output_deadlines: dict[str, dict[str, int]] | None = None,
) -> LFSystem:
    """Build an LFSystem from a SystemGraph.

    Parameters
    ----------
    graph:
        The extracted ROS2 system model.
    after_delay:
        String delay, e.g. "1 msec". Parsed into nanoseconds when
        *after_delay_ns* is None. Parsing happens here rather than only in the
        callers so no call path can silently drop the value.
    after_delay_ns:
        Default declared logical-time offset (LF ``after``, LET-style), in
        nanoseconds, for inter-node connections. This is a contract, not a
        latency measurement. When None, per-link TopicConnection.after_delay_ns
        is used if set, otherwise DEFAULT_AFTER_DELAY_NS.
    target_lfc:
        Deprecated and ignored: the output is always the
        lfc-compilable .lf (stub_t ports, startup/ingress reactions,
        ros2_lf_invoke_* bodies). The stock abstract rendering is gone.
    binding_keys:
        Pre-computed ``{node_key: binding_key}``.  Federation passes the
        **system-wide** map so every federate agrees with ``exec_config.json``
        (which is resolved once against the whole graph and shipped whole to
        each federate — 00_design.md section 2.4 S6).  Synthesizing per-slice
        would key a class plain in a federate that holds one instance while the
        resolved table used the per-instance key, and the lookup would miss.
        When None, keys are synthesized from *graph* alone.
    timer_period_overrides:
        ``{node_key: {callback: period_ms}}`` from ``execution.yaml``'s
        ``nodes.<node>.timers.<timer>.period`` (maintainer
        decision P3). Applied before building each node's reactor, so it
        wins over a null (or even a literal) ``period_ms`` — matching the
        resolved-model gate's RCLLF-R001 check, which reads the same
        override. Silently a no-op for a timer callback it does not name.
    federated:
        True when the system is (a slice of) a federated program. Every topic
        edge then stays on the legacy path with reason ``federated`` (the cross-federate link stays an LF connection).
    external_topics:
        Resolved topic names declared in ``execution.yaml``'s
        ``external_topics``. Each subscription on one of them is
        triggered by a physical action that the binding's ingress thread
        schedules at message arrival, instead of an unconnected input port.
    corr_bounds:
        Exec-config inputs of the correspondence bounds: declared
        burst bounds, take timeouts, input periods and the worker lag bound.
        None means nothing is declared, so a topic edge relies on the burst
        bound the analyzer proves (W3 slice S3) and stays legacy
        (``burst_unbounded``) when there is none.
    corr_plan:
        This federate's rows of the system-wide admission
        (``plan_federated_corr``), local ids already assigned. Replaces the
        per-slice admission, so ``federated`` no longer refuses its edges.
    ingress_capacity:
        ``{node_key: capacity}`` from ``execution.yaml``'s ``ingress_capacity``.
        Set on the node's drain host, which then sets the
        mailbox capacity before it registers. A node it does not name keeps
        the binding default.
    link_delays:
        Per-connection after-delays from ``execution.yaml``'s
        ``connections:``. A configured pair or name beats every other source.
    stub_fan_in:
        ``topic_fan_in`` of the whole system's links. Federation
        passes it so a federate routes and merges the publisher nodes of a
        subscriber whose other publishers live in other federates. None
        computes it from this system's links.
    reaction_order:
        ``{node_key: order}`` from ``execution.yaml``'s
        ``reaction_order``, ``subscriptions_first`` or ``timers_first``: which
        group of the node's reactions is declared first. A node it does not
        name takes the registry default, ``timers_first``.
    runtime_offsets:
        ``{node_key: {callback}}`` from ``execution.yaml``'s
        ``nodes.<node>.timers.<timer>.offset_runtime: true``. Each such timer
        reads its offset from a parameter of the main reactor, which the
        program takes on its command line (see ``_apply_runtime_offsets``).
        Nodes not in *graph* (another federate's) are skipped.
    output_deadlines:
        ``{node_key: {topic: output_deadline_ns}}`` from
        ``execution.yaml``'s ``publishers:``. Every reaction of the node whose
        callback publishes the topic arms the binding's actuation lateness
        check just before its ``ros2_lf_invoke_*`` call (see
        ``_arm_output_deadlines``). Nodes not in *graph* are skipped.
    """
    from colcon_lf.exec_config.policies import REACTION_ORDERS

    for node_name, order in (reaction_order or {}).items():
        if order not in REACTION_ORDERS:
            raise ValueError(
                f"Node {node_name!r}: unknown reaction order {order!r}, "
                f"expected one of {REACTION_ORDERS!r}"
            )
    # Resolve the string form into nanoseconds when no explicit ns value was
    # given. Doing it here means every caller — single-process, federated, and
    # any future one — gets the flag honored without repeating the parse.
    if after_delay_ns is None and after_delay:
        after_delay_ns = parse_lf_time_ns(after_delay, source="--after-delay")

    # Build one reactor definition per *binding key*: plain class name for a
    # single-instance class (byte-identical to the pre-per-instance output),
    # one definition per node instance for a class with N >= 2 instances.
    class_to_reactor: dict[str, LFReactor] = {}
    instance_list: list[LFReactorInstance] = []

    if binding_keys is None:
        binding_keys = build_binding_keys(graph.nodes)

    # Sanitize launch-level dict keys → valid LF instance names.
    key_to_instance: dict[str, str] = {}
    for node_name in graph.nodes:
        key_to_instance[node_name] = sanitize_lf_identifier(node_name)

    # Endpoint → launch-key mapping for connections: the identity on node
    # keys, or the node name of a system.json written before endpoints carried the node key.
    runtime_to_key = endpoint_key_map(graph)

    # Launch namespace and remaps per node: a remapped endpoint
    # is matched to its edge by the name the analyzer resolved it to.
    scopes = build_node_identities(graph)

    # Publication correspondence (D1): generation-stage admission
    # per topic edge, before the reactors, which carry the admitted ports.
    if corr_plan is not None:
        node_corr = _node_corr_from_edges(corr_plan)
        topic_edges = [e for e in corr_plan if not e.remote]
        # A refused cross-federate edge is listed once, by its publisher's federate.
        corr_edges = [e for e in corr_plan if e.role != "ingress" or e.edge_id is not None]
        corr_legacy_ingress = [e for e in corr_plan if e.role == "ingress" and e.edge_id is None]
    else:
        corr_legacy_ingress = []
        corr_edges, node_corr = _build_corr_edges(
            graph.communication,
            graph.nodes,
            after_delay_ns=after_delay_ns,
            link_delays=link_delays,
            runtime_to_key=runtime_to_key,
            binding_keys=binding_keys,
            federated=federated,
            bounds=corr_bounds,
            timer_period_overrides=timer_period_overrides,
            scopes=scopes,
            reaction_order=reaction_order,
        )
        topic_edges = corr_edges

    _add_external_subs(graph, external_topics, runtime_to_key, node_corr, scopes)
    _add_external_actions(graph, runtime_to_key, node_corr)
    _check_bna_stamp_provenance(graph, corr_bounds)
    _mark_bna_stamp_lag(graph, corr_bounds, node_corr)

    for node_name, node_info in graph.nodes.items():
        binding_key = binding_keys[node_name]
        reactor_class = class_name_to_reactor_name(binding_key)

        node_info = apply_timer_period_overrides(node_name, node_info, timer_period_overrides)

        if reactor_class not in class_to_reactor:
            reactor, sub_defs = _build_reactor(
                node_info, binding_key=binding_key,
                corr=node_corr.get(node_name, _NO_CORR),
                # The whole-system pass of a federated build (no plan) only
                # names the system. Each federate's pass checks its BNA inputs.
                check_bna=not (federated and corr_plan is None),
                timers_first=_timers_first(reaction_order, node_name),
            )
            _arm_output_deadlines(
                node_name, node_info, binding_key, [reactor, *sub_defs],
                (output_deadlines or {}).get(node_name, {}),
            )
            class_to_reactor[reactor_class] = reactor
            for sub in sub_defs:
                if sub.name not in class_to_reactor:
                    class_to_reactor[sub.name] = sub

        instance_list.append(
            LFReactorInstance(
                name=key_to_instance[node_name],
                reactor_class=reactor_class,
            )
        )

    # Build inter-node connections from topic communication
    main_connections = _build_connections(
        graph.communication,
        set(graph.nodes.keys()),
        after_delay_ns=after_delay_ns,
        link_delays=link_delays,
        runtime_to_key=runtime_to_key,
        key_to_instance=key_to_instance,
        nodes=graph.nodes,
        topic_edges=topic_edges,
        scopes=scopes,
    )
    # Several publisher nodes into one stub input.
    if stub_fan_in is None:
        stub_fan_in = topic_fan_in(main_connections)
    route_fan_in(main_connections, stub_fan_in)
    if not federated:
        # Probe P17h: unequal per-writer delays split one program's fan-in too.
        split = fan_in_tag_errors(main_connections, lambda _inst: "", federated=False)
        if split:
            raise ValueError(split[0])
    inst_to_key = {inst: key for key, inst in key_to_instance.items()}
    for dst, srcs in stub_fan_in.items():
        inst, port = dst.split(".", 1)
        if inst in inst_to_key:
            reactor = class_to_reactor[class_name_to_reactor_name(binding_keys[inst_to_key[inst]])]
            _merge_fan_in(reactor, port, len(srcs))

    # De-conflict main reactor name with reactor class names.
    # The check must be case-insensitive: lfc's C codegen lowercases reactor
    # names when emitting typedefs (e.g. `Foo` and `foo` both become `foo_t`),
    # so if the wrapper name and an inner class share a lowercased form lfc
    # produces a duplicate-typedef compile error.  This bites the per-node
    # federation mode where the federate name (e.g. `FrontLidarDriver`) is
    # also the inner reactor class name.
    main_name = launch_stem_to_reactor_name(graph.name)
    inner_lower = {n.lower() for n in class_to_reactor}
    if main_name.lower() in inner_lower:
        main_name = f"{main_name}System"

    # The drain host of each node carries its ingress capacity.
    for node_name, capacity in (ingress_capacity or {}).items():
        if node_name not in binding_keys:
            continue
        for reactor in class_to_reactor.values():
            if reactor.ingress_key == binding_keys[node_name]:
                reactor.ingress_capacity = capacity

    # Assign reaction IDs (DFS over nodes, then declaration order per reactor)
    _assign_reaction_ids(class_to_reactor, graph, binding_keys=binding_keys)
    _fill_corr_rids(corr_edges, class_to_reactor)

    target_options: dict = {}
    preamble: str = ""
    target_options = {
        "build-type": "RelWithDebInfo",
        "keepalive": True,
    }
    # The execution config's 'workers' pins the LF worker
    # count; unset, reactor-c picks min(host cores, reaction graph breadth).
    # So does the analyzed launch file's own rcllf_workers argument.
    workers = resolve_workers(graph, corr_bounds.workers if corr_bounds is not None else None)
    if workers is not None:
        target_options["workers"] = workers
    preamble = (
        '#include "ros2_lf_binding/ros2_lf_binding.h"\n'
        '#include "ros2_lf_reaction_ids.h"\n'
        "typedef int32_t stub_t;\n"
        "// Ingress wake thunk: called by the binding's ingress\n"
        "// thread; returns the lf_schedule handle, <= 0 means refused.\n"
        "// Guarded: federated codegen includes this preamble twice in one TU.\n"
        "#ifndef RCLLF_INGRESS_WAKE_DEFINED\n"
        "#define RCLLF_INGRESS_WAKE_DEFINED\n"
        "static inline int rcllf_ingress_wake(void * action) {\n"
        "    return (int) lf_schedule(action, 0);\n"
        "}\n"
        "// External input wake: schedules the subscription's\n"
        "// physical action at arrival with the 64-bit record id as payload.\n"
        "static inline int rcllf_external_wake(void * action, int64_t record) {\n"
        "    return (int) lf_schedule_copy(action, 0, &record, 1);\n"
        "}\n"
        "#endif"
    )

    system = LFSystem(
        name=main_name,
        target="CCpp",
        target_options=target_options,
        preamble=preamble,
        reactors=list(class_to_reactor.values()),
        main_instances=instance_list,
        main_connections=main_connections,
        corr_edges=corr_edges,
        corr_legacy_ingress=corr_legacy_ingress,
    )
    _apply_runtime_offsets(system, runtime_offsets, graph, key_to_instance)
    return system


def runtime_offset_parameter(instance: str, callback: str) -> str:
    """Name of the main-reactor parameter that sets the offset of the timer
    *callback* of node instance *instance*. It is also the
    command-line option: ``--<name> <value> <unit>``."""
    return f"{instance}__{callback_to_timer_name(callback)}_offset"


def _apply_runtime_offsets(
    system: LFSystem,
    runtime_offsets: dict[str, set[str]] | None,
    graph: SystemGraph,
    key_to_instance: dict[str, str],
) -> None:
    """Turn the offset of every run-time timer into a reactor parameter.

    The timer keeps its built offset as the parameter's default, so a run that
    sets nothing has the tags of the baked build. The value flows down
    main (or federate) reactor -> node instance -> group sub-reactor that
    declares the timer, as ``timer t(<param>, period)``. A main-reactor
    parameter is a command-line option of the lfc program: reactor-c sets it in
    ``main()`` before the start tag, so the offset is fixed before logical
    time starts. With no run-time timer nothing changes, and the
    emitted .lf stays byte-identical.
    """
    if not runtime_offsets:
        return
    classes = {r.name: r for r in system.reactors}

    def path_to(cls_name: str, timer: str) -> list[tuple[LFReactor, LFReactorInstance | None]]:
        """``[(class, instance in it to descend into), ..., (owner, None)]``."""
        reactor = classes[cls_name]
        if any(t.name == timer for t in reactor.timers):
            return [(reactor, None)]
        for inst in reactor.instances:
            if inst.reactor_class in classes:
                sub = path_to(inst.reactor_class, timer)
                if sub:
                    return [(reactor, inst)] + sub
        return []

    instances = {i.name: i for i in system.main_instances}
    for node_key in graph.nodes:
        callbacks = runtime_offsets.get(node_key)
        if not callbacks:
            continue
        inst = instances[key_to_instance[node_key]]
        for callback in sorted(callbacks):
            timer = callback_to_timer_name(callback)
            path = path_to(inst.reactor_class, timer)
            if not path:
                raise ValueError(
                    f"offset_runtime: node {node_key!r} has no LF timer {timer!r} "
                    f"(callback {callback!r})")
            owner = path[-1][0]
            lf_timer = next(t for t in owner.timers if t.name == timer)
            local = f"{timer}_offset"
            # A class shared by two run-time instances is converted once.
            done = next((p for p in owner.parameters if p[0] == local), None)
            default = done[2] if done else lf_timer.offset
            lf_timer.offset = local
            for reactor, child in path:
                if all(p[0] != local for p in reactor.parameters):
                    reactor.parameters.append((local, "time", default))
                if child is not None and all(a[0] != local for a in child.args):
                    child.args.append((local, local))
            name = runtime_offset_parameter(inst.name, callback)
            system.parameters.append((name, "time", default))
            inst.args.append((local, name))
            system.runtime_offsets.append((node_key, callback, name))


# ---------------------------------------------------------------------------
# Reaction-ID assignment
# ---------------------------------------------------------------------------

def _assign_reaction_ids(
    class_to_reactor: dict[str, LFReactor],
    graph: SystemGraph,
    *,
    binding_keys: dict[str, str] | None = None,
) -> None:
    """Assign sequential reaction IDs across all reactors in DFS order.

    Traversal order: nodes in graph.nodes insertion order, then within each
    reactor its reactions in declaration order (the startup reaction has no
    RID). ``_build_reactions`` sets that order: egress flush reactions first,
    then timer reactions before subscription reactions (the default), or the
    reverse with ``reaction_order: subscriptions_first``, source
    order within each,
    then the service and action reactions.
    IDs are sequential integers starting at 0, stable across regenerations
    for the same SystemGraph.

    Dedup is keyed on the **binding key** (``binding_key.py``) so a class with
    N >= 2 instances gets N disjoint RID ranges, one per instance.
    """
    rid = 0
    seen_reactors: set[str] = set()
    if binding_keys is None:
        binding_keys = build_binding_keys(graph.nodes)

    for node_name, node_info in graph.nodes.items():
        reactor_class = class_name_to_reactor_name(binding_keys[node_name])
        if reactor_class in seen_reactors:
            continue
        seen_reactors.add(reactor_class)

        reactor = class_to_reactor.get(reactor_class)
        if reactor is None:
            continue

        # Startup reaction gets ID 0 within the reactor (but global counter)
        if reactor.startup_body is not None:
            # Startup is not in reactor.reactions; it has no RID in the table
            # (it calls ros2_lf_bind_node, not ros2_lf_invoke_*)
            pass

        for reaction in reactor.reactions:
            if reaction.kind in CORR_NO_RID_KINDS:
                continue
            reaction.reaction_id = rid
            rid += 1

        # Recurse into sub-reactors (instances)
        for inst in reactor.instances:
            sub = class_to_reactor.get(inst.reactor_class)
            if sub is None or inst.reactor_class in seen_reactors:
                continue
            seen_reactors.add(inst.reactor_class)
            for reaction in sub.reactions:
                if reaction.kind in CORR_NO_RID_KINDS:
                    continue
                reaction.reaction_id = rid
                rid += 1


def _fill_corr_rids(
    corr_edges: list[CorrEdge], class_to_reactor: dict[str, LFReactor],
) -> None:
    """Copy the publishing and drain reactions' RIDs onto the admitted edges."""
    by_id = {e.edge_id: e for e in corr_edges if e.edge_id is not None}
    for edge in by_id.values():
        edge.pub_rids = []
    for reactor in class_to_reactor.values():
        for reaction in reactor.reactions:
            for eid in reaction.corr_emit_edges:
                by_id[eid].pub_rids.append(reaction.reaction_id)
            for eid in reaction.corr_drain_members or [reaction.corr_drain_edge]:
                if eid is not None:
                    by_id[eid].sub_rid = reaction.reaction_id
    for edge in by_id.values():
        edge.pub_rids.sort()
        # An egress edge has no drain here, an ingress edge no publisher.
        pubs = 0 if edge.role == "ingress" else len(edge.pub_callbacks)
        if len(edge.pub_rids) != pubs or (edge.sub_rid < 0) != (edge.role == "egress"):
            raise RuntimeError(
                f"admitted correspondence edge {edge.edge_id} {edge.label()}: "
                f"{len(edge.pub_rids)} publishing reaction(s) for callbacks "
                f"{edge.pub_callbacks} (pub_rids={edge.pub_rids}), "
                f"sub_rid={edge.sub_rid}"
            )


# ---------------------------------------------------------------------------
# Reactor building
# ---------------------------------------------------------------------------


def _build_reactor(
    node_info: NodeInfo,
    *,
    binding_key: str | None = None,
    corr: _NodeCorr = _NO_CORR,
    check_bna: bool = True,
    timers_first: bool = False,
) -> tuple[LFReactor, list[LFReactor]]:
    """Build an LFReactor (and optional sub-reactors) from a NodeInfo.

    *binding_key* is the per-instance key from ``binding_key.py``; it names the
    reactor, the ``ros2_lf_bind_node`` string, and every ``RID_*`` macro.
    Defaults to the plain class name (single-instance behavior).
    *timers_first* declares timer reactions before subscription reactions
    (``reaction_order``).
    """
    key = binding_key if binding_key is not None else node_info.class_name
    if check_bna:
        corr = _with_bna_inputs(node_info, corr)
        _check_sync_inputs(node_info, corr)
        node_info = _order_sync_drains(node_info)
    if not node_info.callbacks:
        return _build_reactor_simple(node_info, binding_key=key, corr=corr), []
    return _build_reactor_with_groups(
        node_info, binding_key=key, corr=corr, timers_first=timers_first,
    )


def _build_reactor_simple(
    node_info: NodeInfo,
    *,
    binding_key: str | None = None,
    corr: _NodeCorr = _NO_CORR,
) -> LFReactor:
    """Build a flat reactor (no nested sub-reactors)."""
    key = binding_key if binding_key is not None else node_info.class_name
    reactor_name = class_name_to_reactor_name(key)

    # --- Ports ---
    ports = _build_ports(node_info, stub=True, corr=corr)

    # --- Timers ---
    timers = _build_timers(node_info.timers)

    # --- Physical actions for blocking service clients ---
    physical_actions: list[LFPhysicalAction] = []
    physical_actions = _build_physical_actions(node_info)

    # --- Build lookup maps for reaction wiring ---
    timer_trigger_map: dict[str, str] = {}
    for t in node_info.timers:
        timer_trigger_map[t.callback] = callback_to_timer_name(t.callback)

    sub_trigger_map: dict[str, str] = {}
    for s in node_info.subscribers:
        port_name = _sub_port_name(node_info, s.topic)
        sub_trigger_map[s.callback] = port_name
    sub_trigger_map.update(_corr_sub_triggers(corr))

    # subscriber callback → topic name (for ros2_lf_invoke_sub)
    sub_topic_map: dict[str, str] = {}
    for s in node_info.subscribers:
        sub_topic_map[s.callback] = s.topic

    pub_port_map = _build_pub_port_map(node_info.publishers, corr)

    srv_info = _build_srv_maps(node_info)

    # --- Reactions ---
    reactions = _build_reactions(
        node_info.callbacks,
        timer_trigger_map,
        sub_trigger_map,
        sub_topic_map,
        pub_port_map,
        key,
        srv_info=srv_info,
        corr=corr,
        node_info=node_info,
    )

    reactions += [
        r for _, r in _build_srv_reactions(
            node_info, srv_info, binding_key=key,
        )
    ]
    reactions += [
        r for _, r in _build_action_reactions(
            node_info, binding_key=key, external=corr.external_actions,
        )
    ]

    startup_body: str | None = None
    startup_body = f'ros2_lf_bind_node(self, "{key}");'

    return LFReactor(
        name=reactor_name,
        ports=ports,
        timers=timers,
        physical_actions=physical_actions,
        reactions=reactions,
        logical_actions=_corr_logical_actions(reactions),
        startup_body=startup_body,
        ingress_key=key,
        external_inputs=_external_inputs(
            [cb.name for cb in node_info.callbacks], corr, key,
        ),
    )


def _build_sub_ports_and_timers(
    cb_names: list[str],
    node_info: NodeInfo,
    timer_trigger_map: dict[str, str],
    sub_trigger_map: dict[str, str],
    pub_port_map: dict[str, str],
    port_type_map: dict[str, str],
    port_lf_type: str,
    srv_info: "_SrvMaps | None" = None,
    corr: _NodeCorr = _NO_CORR,
) -> tuple[list[LFPort], list[LFTimer]]:
    """Build ports and timers for a sub-reactor containing the given callbacks."""
    needed_inputs: set[str] = set()
    needed_outputs: set[str] = set()
    sub_timers: list[LFTimer] = []

    cb_map_local = {cb.name: cb for cb in node_info.callbacks}
    for cb_name in cb_names:
        if cb_name in timer_trigger_map:
            for t in node_info.timers:
                if t.callback == cb_name:
                    sub_timers.append(_make_timer(t))
                    break
        if (
            cb_name in sub_trigger_map and cb_name not in corr.external_subs
            and not corr.is_local_sub(cb_name)
        ):
            needed_inputs.add(sub_trigger_map[cb_name])
        # Every member port of an admitted fan-in group.
        needed_inputs.update(corr.sub_ports(cb_name))
        cb_info = cb_map_local.get(cb_name)
        if cb_info:
            for pub_topic in cb_info.publishers_used:
                port_name = pub_port_map.get(pub_topic)
                if port_name:
                    needed_outputs.add(port_name)
            for edge_id in corr.pub_edges.get(cb_name, []):
                if edge_id not in corr.local:
                    needed_outputs.add(corr.port(edge_id))
            # Add service request output ports for async service client sends
            if srv_info:
                for svc_name in cb_info.service_clients_used:
                    if svc_name in srv_info.async_client_services:
                        needed_outputs.add(service_to_request_port_name(svc_name))
            # The action channels a timer or subscription
            # callback may send on (requests of its clients, feedback and
            # results of its node's servers).
            if cb_name in timer_trigger_map or cb_name in sub_trigger_map:
                for port, _, _ in _callback_action_claims(cb_info, node_info):
                    needed_outputs.add(port)

    sub_ports: list[LFPort] = []
    for inp in sorted(needed_inputs):
        lf_type = port_type_map.get(inp, port_lf_type)
        sub_ports.append(LFPort(name=inp, type=lf_type, direction="input"))
    for out in sorted(needed_outputs):
        lf_type = port_type_map.get(out, port_lf_type)
        sub_ports.append(LFPort(name=out, type=lf_type, direction="output"))
    return sub_ports, sub_timers


def _add_forwarding_connections(
    node_connections: list[LFConnection],
    sub_ports: list[LFPort],
    inst_name: str,
) -> None:
    """Append outer↔sub port-forwarding connections for every port on the sub."""
    for port in sub_ports:
        if port.direction == "input":
            node_connections.append(
                LFConnection(source=port.name, destination=f"{inst_name}.{port.name}")
            )
        else:
            node_connections.append(
                LFConnection(source=f"{inst_name}.{port.name}", destination=port.name)
            )


def _drop_unwritten_outputs(
    instances: list[LFReactorInstance],
    sub_reactors: list[LFReactor],
    node_connections: list[LFConnection],
) -> None:
    """Remove sub-reactor output ports that no reaction of the sub-reactor writes.

    A port comes from the callbacks placed in a group, but a callback without a
    trigger yields no reaction: a helper that lambda timers call (``on_b``) is
    analyzed as a callback with the lambdas' publishers and lands in the default
    group. lfc leaves the container's pointer to such an output NULL in a
    federate, so a merge reaction that reads it segfaults. Its forwarding
    connection goes too, so the port is never counted as a writer.
    """
    for inst, sub in zip(instances, sub_reactors):
        written = {e for r in sub.reactions for e in r.effects}
        dead = {
            p.name for p in sub.ports if p.direction == "output" and p.name not in written
        }
        if not dead:
            continue
        sub.ports[:] = [p for p in sub.ports if p.name not in dead]
        node_connections[:] = [
            c for c in node_connections
            if c.source not in {f"{inst.name}.{name}" for name in dead}
        ]


def _merge_shared_outputs(node_connections: list[LFConnection]) -> list[LFReaction]:
    """Merge outer output ports that more than one sub-reactor writes.

    lfc allows one connection into a port. When callbacks of several
    sub-reactors publish one topic (two groups, or a Reentrant group with
    two callbacks), their forwarding connections are replaced by a reaction
    of the node reactor that writes the outer port once per tag with the sum
    of the writers' counts, so a stub subscriber takes one
    message per write. One event per tag also survives an ``after d`` link,
    which maps every microstep of a time to one tag. Each sub-reactor keeps
    its own logical order. Writes of different sub-reactors at the same tag
    have no order between them, as in ROS, because their reactions run in
    parallel and publish to DDS directly.

    The sum is an int, and a checked add exits the program instead of
    letting it wrap.
    """
    writers: dict[str, list[str]] = {}
    for conn in node_connections:
        if "." in conn.source and "." not in conn.destination:
            writers.setdefault(conn.destination, []).append(conn.source)
    shared = {port: srcs for port, srcs in writers.items() if len(srcs) > 1}
    if not shared:
        return []
    node_connections[:] = [
        c for c in node_connections if c.destination not in shared or "." not in c.source
    ]
    return [
        LFReaction(triggers=list(srcs), effects=[port], body=_sum_body(port, srcs, [port]),
                   kind=PORT_MERGE_KIND)
        for port, srcs in shared.items()
    ]


def _build_reactor_with_groups(
    node_info: NodeInfo,
    *,
    binding_key: str | None = None,
    corr: _NodeCorr = _NO_CORR,
    timers_first: bool = False,
) -> tuple[LFReactor, list[LFReactor]]:
    """Build a node-shell reactor whose callbacks live in per-group sub-reactors.

    Mapping:
    - MutuallyExclusive group  → one sub-reactor per group (LF serializes
      reactions within a reactor, preserving within-group mutex).
    - Reentrant group          → one sub-reactor per *callback* in the group
      (sibling reactors run in parallel under reactor-c's multi-threaded
      scheduler, preserving cross-callback reentrant concurrency).
    - default / implicit group → treated as MutuallyExclusive.

    The outer reactor holds only external ports, a startup reaction, and
    port-forwarding connections.  All user reactions live in sub-reactors,
    including service server/client and action server/client reactions which
    are routed into the group sub-reactor that matches their callback_group.

    Physical actions (for blocking service clients) are kept on the outer
    reactor as node-level resources; revisit in Phase 6 (service semantics).
    """
    key = binding_key if binding_key is not None else node_info.class_name
    reactor_name = class_name_to_reactor_name(key)

    # External ports visible to the main reactor (unchanged)
    ports = _build_ports(node_info, stub=True, corr=corr)
    port_type_map = {p.name: p.type for p in ports}
    port_lf_type = STUB_TYPE

    group_map: dict[str, CallbackGroupInfo] = {
        g.name: g for g in node_info.callback_groups
    }

    # Map each callback to its group name.
    # None (no explicit group) is normalized to "default_group" so it merges
    # with the synthesized implicit-default group from the analyzer.
    _DEFAULT = "default_group"
    callback_to_group: dict[str, str] = {}
    for t in node_info.timers:
        callback_to_group[t.callback] = t.callback_group or _DEFAULT
    for s in node_info.subscribers:
        callback_to_group[s.callback] = s.callback_group or _DEFAULT

    # Bucket callbacks by group name, preserving node_info.callbacks order
    group_callbacks: dict[str, list[str]] = {}
    for cb in node_info.callbacks:
        grp = callback_to_group.get(cb.name, _DEFAULT)
        group_callbacks.setdefault(grp, []).append(cb.name)

    timer_trigger_map: dict[str, str] = {
        t.callback: callback_to_timer_name(t.callback) for t in node_info.timers
    }
    sub_trigger_map: dict[str, str] = {
        s.callback: _sub_port_name(node_info, s.topic) for s in node_info.subscribers
    }
    sub_trigger_map.update(_corr_sub_triggers(corr))
    sub_topic_map: dict[str, str] = {
        s.callback: s.topic for s in node_info.subscribers
    }
    pub_port_map = _build_pub_port_map(node_info.publishers, corr)
    cb_map: dict[str, CallbackInfo] = {cb.name: cb for cb in node_info.callbacks}
    srv_info_grp = _build_srv_maps(node_info)

    # Build tagged (group_name, reaction) pairs for service/action reactions.
    # These are bucketed into the same sub-reactors as timer/sub reactions.
    srv_action_tagged = (
        _build_srv_reactions(
            node_info, srv_info_grp, binding_key=key,
        )
        + _build_action_reactions(
            node_info, binding_key=key, external=corr.external_actions,
        )
    )
    # Bucket by group name; reactions with no group join "default_group".
    srv_action_by_group: dict[str, list[LFReaction]] = {}
    for grp, reaction in srv_action_tagged:
        srv_action_by_group.setdefault(grp or _DEFAULT, []).append(reaction)

    # Ensure every group that has srv/action reactions appears in ordered_group_names
    # (even if no timer/sub callback lives in that group).
    all_groups_needed: set[str] = (
        set(group_callbacks.keys()) | set(srv_action_by_group.keys())
    )

    instances: list[LFReactorInstance] = []
    sub_reactors: list[LFReactor] = []
    node_connections: list[LFConnection] = []
    default_group_reactor: LFReactor | None = None

    # Groups are emitted in node_info.callback_groups order; any group needed
    # but not explicitly declared (e.g. "default_group" from hand-built fixtures
    # that omit the CallbackGroupInfo) is appended at the end.
    ordered_group_names: list[str] = [
        g.name for g in node_info.callback_groups
    ]
    for grp in all_groups_needed:
        if grp not in ordered_group_names:
            ordered_group_names.append(grp)

    for group_name in ordered_group_names:
        cb_names = group_callbacks.get(group_name, [])
        extra_reactions = srv_action_by_group.get(group_name, [])
        if not cb_names and not extra_reactions:
            continue

        group_info = group_map.get(group_name)
        is_reentrant = group_info is not None and group_info.type == "Reentrant"

        if is_reentrant:
            # One sub-reactor per callback within the Reentrant group.
            # Service/action reactions for this group share the per-group sub-reactor
            # (they cannot self-concur anyway, so no per-reaction split needed).
            for cb_name in cb_names:
                sub_class = f"{reactor_name}_{_to_pascal(cb_name)}"
                inst_name = sanitize_lf_identifier(cb_name)
                cb_info = cb_map.get(cb_name)

                sub_ports, sub_timers = _build_sub_ports_and_timers(
                    [cb_name], node_info, timer_trigger_map, sub_trigger_map,
                    pub_port_map, port_type_map, port_lf_type, srv_info=srv_info_grp,
                    corr=corr,
                )
                sub_reactions = _build_reactions(
                    [cb_info] if cb_info else [],
                    {cb_name: timer_trigger_map[cb_name]} if cb_name in timer_trigger_map else {},
                    {cb_name: sub_trigger_map[cb_name]} if cb_name in sub_trigger_map else {},
                    {cb_name: sub_topic_map[cb_name]} if cb_name in sub_topic_map else {},
                    pub_port_map,
                    key,
                    srv_info=srv_info_grp,
                    corr=corr,
                    node_info=node_info,
                    timers_first=timers_first,
                )

                warnings.warn(
                    f"Node {node_info.class_name!r}: reentrant callback "
                    f"{cb_name!r} cannot be invoked concurrently with itself "
                    f"under LF (reactor instances are singletons). If parallel "
                    f"self-invocation is required, declare a reactor bank in "
                    f"your .lf source. "
                    f"See docs/design/callback-groups.md#reactor-bank-escape-hatch.",
                    UserWarning,
                    stacklevel=2,
                )

                sub_reactors.append(LFReactor(
                    name=sub_class,
                    ports=sub_ports,
                    timers=sub_timers,
                    reactions=sub_reactions,
                    logical_actions=_corr_logical_actions(sub_reactions),
                    external_inputs=_external_inputs([cb_name], corr, key),
                ))
                instances.append(LFReactorInstance(name=inst_name, reactor_class=sub_class))
                _add_forwarding_connections(
                    node_connections, sub_ports, inst_name,
                )

            # Service/action reactions for this reentrant group go into a shared
            # MutuallyExclusive sub-reactor (they cannot be self-concurrent).
            if extra_reactions:
                sa_sub_name = f"{sanitize_lf_identifier(group_name.rstrip('_'))}_sa"
                sa_sub_class = f"{reactor_name}_{_to_pascal(sa_sub_name)}"
                sa_ports = _ports_for_reactions(
                    extra_reactions, port_type_map, port_lf_type,
                )
                sub_reactors.append(LFReactor(
                    name=sa_sub_class,
                    ports=sa_ports,
                    reactions=extra_reactions,
                ))
                instances.append(LFReactorInstance(name=sa_sub_name, reactor_class=sa_sub_class))
                _add_forwarding_connections(node_connections, sa_ports, sa_sub_name)
        else:
            # One sub-reactor for the whole MutuallyExclusive group
            sub_name = sanitize_lf_identifier(group_name.rstrip("_"))
            sub_class = f"{reactor_name}_{_to_pascal(sub_name)}"

            sub_ports, sub_timers = _build_sub_ports_and_timers(
                cb_names, node_info, timer_trigger_map, sub_trigger_map,
                pub_port_map, port_type_map, port_lf_type, srv_info=srv_info_grp,
                corr=corr,
            )
            sub_reactions = _build_reactions(
                [cb_map[n] for n in cb_names if n in cb_map],
                {cb: timer_trigger_map[cb] for cb in cb_names if cb in timer_trigger_map},
                {cb: sub_trigger_map[cb] for cb in cb_names if cb in sub_trigger_map},
                {cb: sub_topic_map[cb] for cb in cb_names if cb in sub_topic_map},
                pub_port_map,
                key,
                srv_info=srv_info_grp,
                corr=corr,
                node_info=node_info,
                timers_first=timers_first,
            )

            # Merge in service/action reactions and their ports for this group.
            if extra_reactions:
                sub_reactions += extra_reactions
                extra_ports = _ports_for_reactions(
                    extra_reactions, port_type_map, port_lf_type,
                )
                existing_port_names = {p.name for p in sub_ports}
                for p in extra_ports:
                    if p.name not in existing_port_names:
                        sub_ports.append(p)

            sub_reactors.append(LFReactor(
                name=sub_class,
                ports=sub_ports,
                timers=sub_timers,
                reactions=sub_reactions,
                logical_actions=_corr_logical_actions(sub_reactions),
                external_inputs=_external_inputs(cb_names, corr, key),
            ))
            if group_name == _DEFAULT:
                # Drain host: the MutuallyExclusive default group, so ingress
                # requests keep ROS exclusion with its callbacks (R11).
                default_group_reactor = sub_reactors[-1]
                default_group_reactor.ingress_key = key
            instances.append(LFReactorInstance(name=sub_name, reactor_class=sub_class))
            _add_forwarding_connections(
                node_connections, sub_ports, sub_name,
            )

    # Physical actions stay on the outer reactor (node-level resource)
    physical_actions: list[LFPhysicalAction] = _build_physical_actions(node_info)

    _drop_unwritten_outputs(instances, sub_reactors, node_connections)
    merge_reactions = _merge_shared_outputs(node_connections)
    for reaction in merge_reactions:
        if any(
            port_type_map.get(port) not in (STUB_TYPE, ACTION_PORT_TYPE)
            for port in reaction.effects[:1]
        ):
            raise ValueError(
                f"Node {node_info.class_name!r}: port {reaction.effects[0]!r} is written by "
                "several sub-reactors but is not a stub port, so it cannot be merged"
            )

    # Order bind before every group's first dispatch. Added after
    # the forwarding connections, BIND_PORT is written by the outer startup
    # reaction directly (never forwarded from an outer port).
    bind_lines = [f'ros2_lf_bind_node(self, "{key}");']
    startup_effects: list[str] = []
    for inst, sub in zip(instances, sub_reactors):
        sub.ports.append(LFPort(name=BIND_PORT, type=STUB_TYPE, direction="input"))
        for reaction in sub.reactions:
            # The corr and BNA startup and shutdown reactions run no user code.
            if reaction.kind in _UNBOUND_KINDS:
                continue
            if BIND_PORT not in reaction.sources:
                reaction.sources.append(BIND_PORT)
        if sub.ingress_key is not None:
            sub.ingress_bound = True
        startup_effects.append(f"{inst.name}.{BIND_PORT}")
        bind_lines.append(f"lf_set({inst.name}.{BIND_PORT}, 1);")

    startup_body: str | None = "\n".join(bind_lines)

    # Reentrant or empty default group: the outer node reactor hosts the
    # drain (R11). It has no user reactions, so it serializes only the drain.
    outer_ingress_key = key if default_group_reactor is None else None
    return (
        LFReactor(
            name=reactor_name,
            ports=ports,
            physical_actions=physical_actions,
            reactions=merge_reactions,
            instances=instances,
            connections=node_connections,
            startup_body=startup_body,
            startup_effects=startup_effects,
            ingress_key=outer_ingress_key,
        ),
        sub_reactors,
    )


def _build_connections(
    communication: SystemCommunication,
    node_names: set[str],
    after_delay_ns: int | None = None,
    runtime_to_key: dict[str, str] | None = None,
    key_to_instance: dict[str, str] | None = None,
    nodes: dict[str, NodeInfo] | None = None,
    topic_edges: list[CorrEdge] | None = None,
    scopes: dict[str, NodeIdentity] | None = None,
    link_delays: LinkDelays | None = None,
) -> list[LFConnection]:
    """Build main-reactor LFConnections from TopicConnections and ServiceConnections.

    *topic_edges* is ``_build_corr_edges``'s table, in this function's topic
    loop order: an admitted edge becomes a zero-delay ``corr_e<ID>`` link
    (D4) instead of its stub link. *scopes* are the nodes' launch
    identities, so a launch-remapped endpoint keeps its declared port name.
    *link_delays* gives a configured link its own
    delay and a comment line stating why.
    """
    connections: list[LFConnection] = []
    ld = link_delays or LinkDelays()
    edge_iter = iter(topic_edges) if topic_edges is not None else None
    r2k = runtime_to_key or {}
    k2i = key_to_instance or {}
    nodes = nodes or {}
    scopes = scopes or {}

    for tc in communication.topics:
        # Fallback: last path segment of the resolved topic, matching what
        # _build_ports emits when it can't be resolved from node info either
        # (see _endpoint_port_names for the real per-endpoint match).
        short_topic = tc.topic.rstrip("/").rsplit("/", 1)[-1]
        fallback_port_name = topic_to_port_name(short_topic)

        # Resolve per-link declared logical-time offset: prefer
        # TopicConnection.after_delay_ns, then the caller-supplied default,
        # then the global default. None of these are latency measurements;
        # a measured value may have informed the choice upstream.
        link_delay_ns = tc.after_delay_ns
        if link_delay_ns is None:
            link_delay_ns = after_delay_ns
        if link_delay_ns is None:
            link_delay_ns = DEFAULT_AFTER_DELAY_NS
            log.debug(
                "No declared after_delay_ns for topic %s; using default logical "
                "offset %d ns",
                tc.topic, DEFAULT_AFTER_DELAY_NS,
            )

        for pub_node in tc.publishers:
            pub_key = r2k.get(pub_node, pub_node)
            if pub_key not in node_names:
                continue
            pub_inst = k2i.get(pub_key, pub_key)
            pub_info = nodes.get(pub_key)
            pub_ports = _endpoint_port_names(
                tc.topic, pub_info.publishers if pub_info else [], scope=scopes.get(pub_key),
            )
            if len(pub_ports) > 1:
                # Several outputs into one stub input are not representable,
                # lfc takes one connection per input.
                raise ValueError(
                    f"Node {pub_key!r}: publishers {', '.join(pub_ports)} all resolve to "
                    f"{tc.topic!r}, and one stub input port cannot take several outputs"
                )
            pub_port_name = pub_ports[0] if pub_ports else fallback_port_name
            for sub_node in tc.subscribers:
                sub_key = r2k.get(sub_node, sub_node)
                if sub_key not in node_names:
                    continue
                sub_inst = k2i.get(sub_key, sub_key)
                cfg = ld.get(tc.topic, pub_key, sub_key)
                comment = cfg.comment() if cfg else None
                edge = next(edge_iter) if edge_iter is not None else None
                if edge is not None:
                    assert (edge.pub_node, edge.sub_node) == (pub_key, sub_key), edge.label()
                if edge is not None and edge.edge_id is not None:
                    if pub_key == sub_key:
                        continue  # a self edge has no link
                    port = corr_port_name(edge.edge_id)
                    connections.append(LFConnection(
                        source=f"{pub_inst}.{port}",
                        destination=f"{sub_inst}.{port}",
                        after_delay_ns=None,
                        comment=comment,
                    ))
                    continue
                sub_info = nodes.get(sub_key)
                sub_ports = _endpoint_port_names(
                    tc.topic, sub_info.subscribers if sub_info else [], sub_info,
                    scope=scopes.get(sub_key),
                ) or [_sub_port_name(sub_info, short_topic)]
                for sub_port_name in sub_ports:
                    stub_connection = LFConnection(
                        source=f"{pub_inst}.{pub_port_name}",
                        destination=f"{sub_inst}.{sub_port_name}",
                        after_delay_ns=cfg.ns if cfg else link_delay_ns,
                        topic=tc.topic,
                        link=("topic", pub_key, sub_key, tc.topic),
                        comment=comment,
                    )
                    # A node with two subscriptions on one topic is listed
                    # once per subscription, each port is linked once.
                    if stub_connection not in connections:
                        connections.append(stub_connection)

    # Service connections: client.req → server.req after delay;
    #                      server.resp → client.resp after delay.
    link_delay_ns = after_delay_ns if after_delay_ns is not None else DEFAULT_AFTER_DELAY_NS
    for sc in communication.services:
        server_key = r2k.get(sc.server, sc.server)
        if server_key not in node_names:
            continue
        server_inst = k2i.get(server_key, server_key)
        # Each side links the ports _build_ports emitted from its own declared
        # name: "process_data" for the resolved "/service_example/process_data",
        # "rebind_add" for a declared "/rebind/add".
        server_info = nodes.get(server_key)
        server_stem = _declared_stem(
            sc.service, server_info.service_servers if server_info else [],
            scopes.get(server_key), attr="service_name", node_key=server_key,
            kind="service server")
        for client_node in sc.clients:
            client_key = r2k.get(client_node, client_node)
            if client_key not in node_names:
                continue
            client_inst = k2i.get(client_key, client_key)
            client_info = nodes.get(client_key)
            # Only async clients have ports; a blocking client gets none and
            # stops generation as RCLLF-H009, so it gets no link either.
            client_infos = [c for c in (client_info.service_clients if client_info else [])
                            if c.call_style in ("async_callback", None)]
            if client_info and client_info.service_clients and not client_infos:
                continue
            client_stem = _declared_stem(
                sc.service, client_infos, scopes.get(client_key),
                attr="service_name", node_key=client_key, kind="service client")
            cfg = ld.get(sc.service, client_key, server_key)
            delay_ns = cfg.ns if cfg else link_delay_ns
            comment = cfg.comment() if cfg else None
            connections.append(LFConnection(
                source=f"{client_inst}.{service_to_request_port_name(client_stem)}",
                destination=f"{server_inst}.{service_to_request_port_name(server_stem)}",
                after_delay_ns=delay_ns,
                link=("service request", client_key, server_key, sc.service),
                comment=comment,
            ))
            connections.append(LFConnection(
                source=f"{server_inst}.{service_to_response_port_name(server_stem)}",
                destination=f"{client_inst}.{service_to_response_port_name(client_stem)}",
                after_delay_ns=delay_ns,
                link=("service response", server_key, client_key, sc.service),
                comment=comment,
            ))

    # Action connections: every channel is a counted port, see
    # ACTION_PORT_TYPE. goal_req and goal_resp keep the link delay, the other
    # channels use ACTION_ASYNC_AFTER_DELAY_NS.
    async_delay_ns = ACTION_ASYNC_AFTER_DELAY_NS
    for ac in communication.actions:
        if not ac.server:
            continue
        server_key = r2k.get(ac.server, ac.server)
        if server_key not in node_names:
            continue
        server_inst = k2i.get(server_key, server_key)
        # Each side links the ports named from its own declared action name,
        # as for services.
        server_info = nodes.get(server_key)
        srv = _declared_stem(
            ac.action, server_info.action_servers if server_info else [],
            scopes.get(server_key), attr="action_name", node_key=server_key,
            kind="action server")
        client_keys = list(dict.fromkeys(r2k.get(c, c) for c in ac.clients))
        if len(client_keys) > 1:
            # A goal, result or cancel response goes to the client that asked,
            # but the counted response ports fan out to every client, so each
            # client would wait for the others' responses and trace LOST.
            raise ValueError(
                f"action {ac.action!r} has several client nodes "
                f"({', '.join(client_keys)}). Its responses go only to the client that "
                "asked, and rcllf cannot yet route a response count to one client, so it "
                "refuses the system. Give each client node its own action."
            )
        for client_node in ac.clients:
            client_key = r2k.get(client_node, client_node)
            if client_key not in node_names:
                continue
            client_inst = k2i.get(client_key, client_key)
            client_info = nodes.get(client_key)
            cli = _declared_stem(
                ac.action, client_info.action_clients if client_info else [],
                scopes.get(client_key), attr="action_name", node_key=client_key,
                kind="action client")
            cfg = ld.get(ac.action, client_key, server_key)
            goal_delay_ns = cfg.ns if cfg else link_delay_ns
            for channel in (*_CLIENT_SENDS, *_SERVER_SENDS):
                cli_port = _ACTION_PORT_NAME[channel](cli)
                srv_port = _ACTION_PORT_NAME[channel](srv)
                src, dst = (
                    (f"{client_inst}.{cli_port}", f"{server_inst}.{srv_port}")
                    if channel in _CLIENT_SENDS
                    else (f"{server_inst}.{srv_port}", f"{client_inst}.{cli_port}")
                )
                ends = (client_key, server_key) if channel in _CLIENT_SENDS else (server_key, client_key)
                connections.append(LFConnection(
                    source=src,
                    destination=dst,
                    after_delay_ns=(
                        goal_delay_ns if channel in ("goal_req", "goal_resp")
                        else async_delay_ns
                    ),
                    link=(f"action {channel}", *ends, ac.action),
                    comment=(cfg.comment() if cfg and channel in ("goal_req", "goal_resp")
                             else None),
                ))

    return connections


def _to_pascal(snake: str) -> str:
    """Convert ``snake_case`` to ``PascalCase``."""
    return "".join(p.capitalize() for p in snake.split("_") if p)

