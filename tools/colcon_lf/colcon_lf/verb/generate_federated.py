# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Federated generation of ``colcon lf-generate --federate``.

Concern: the N+1 packages of a federated system: boundary ports, the
cross-federate link facts and resolved model, the federated trace manifest,
one launch package per federate and the coordinator package. Split out of
``colcon_lf.verb.generate``, which re-exports every name.
"""

from __future__ import annotations

import sys
from pathlib import Path

from colcon_lf.comm_analysis.endpoints import endpoint_key_map
from colcon_lf.generation.factory_emitter import (
    emit_empty_node_factories_cpp,
    emit_headerless_factory_suffix,
    emit_node_factories_cpp,
)
from colcon_lf.verb.generate_staging import (
    _HEADERLESS_FACTORY_INCLUDES,
    _stage_node_source_or_fail,
    _staged_define_lines,
    _staged_node_dest,
    _factory_entries,
    COMPONENT_INSTANCES_KEY,
    CROSS_FEDERATE_TOPICS_KEY,
    cross_federate_topics,
    build_component_instances,
    _STAGED_MAIN_PRAGMA,
)
from colcon_lf.verb.generate_config import (
    _timer_offsets_launch,
    _copy_timer_offsets_helper,
    _declare_external_topics,
)
from colcon_lf.verb.generate_lfc import _write_correspondence_json


# ---------------------------------------------------------------------------
# Federated generation helpers
# ---------------------------------------------------------------------------

def _boundary_port_name(
    port: str, inst: str, instances: set[str], opposite: dict, owned: dict | None = None,
) -> str:
    """Boundary port name for inner *inst*.*port* on a federate reactor.

    The port name itself unless it equals a contained instance or a port of
    the other direction, then ``<inst>_<port>``, then a numbered suffix.
    *owned* maps the boundary outputs to their inner endpoints: an output
    serves one inner port, so a name another inner port forwards into is
    taken. lfc takes one connection into a port, and one output
    fed by two publisher nodes would carry only one of their write counts.
    """
    def taken(name: str) -> bool:
        if name in instances or name in opposite:
            return True
        inners = (owned or {}).get(name)
        return bool(inners) and any((i, p) != (inst, port) for i, p, _ in inners)

    name = port
    if taken(name):
        name = f"{inst}_{port}"
    base, n = name, 1
    while taken(name):
        name = f"{base}_{n}"
        n += 1
    return name


def _generate_federated(
    *,
    system_json: Path,
    graph,
    fmap,
    after_delay: str,
    generate_launch: bool,
    exec_config_json_path: Path | None = None,
    auto_transition: dict | None = None,
    foreign_executor_acks: list[tuple[str, str]] | None = None,
    tf2_configs: list[tuple[str, int, str]] | None = None,
    external_topics: set[str] | None = None,
    external_anchors: dict | None = None,
    corr_bounds=None,
    timer_period_overrides: dict[str, dict[str, float]] | None = None,
    ingress_capacity: dict | None = None,
    link_delays=None,
    reaction_order: dict | None = None,
    runtime_offsets: dict[str, set[str]] | None = None,
    output_deadlines: dict[str, dict[str, int]] | None = None,
    fast: bool = False,
    timeout: str | None = None,
) -> int:
    """Generate N+1 federated colcon packages from a FederationMap. Returns 0 on success."""
    from colcon_lf.generation.lf_generator import (
        ACTION_PORT_TYPE, DEFAULT_AFTER_DELAY_NS, XCORR_PORT_TYPE, XTAG_PORT_TYPE, XfedContext,
        _build_connections, _count_publishes, corr_port_name, generate_lf_system,
        xtag_publisher_count,
        plan_federated_corr, route_fan_in, topic_fan_in, xcorr_outer_port_name, xcorr_port_name,
        run_mode_launch_args, run_mode_target_options, xfed_flush,
    )
    from colcon_lf.generation.lf_time import parse_lf_time_ns
    from colcon_lf.generation.lf_emitter import emit_lf_system, emit_federated_top_level
    from colcon_lf.generation.lf_naming import (
        generated_lfc_package_name, generated_package_stem, launch_stem_to_reactor_name,
        sanitize_lf_identifier,
    )
    from colcon_lf.generation.binding_header_emitter import (
        collect_publisher_qos, collect_rid_table, emit_reaction_ids_header, emit_rid_init_cpp,
    )
    from colcon_lf.generation.binding_key import build_binding_keys
    from colcon_lf.generation.node_identity import build_node_identities
    from colcon_lf.graph.models import SystemGraph

    # Binding keys are synthesized ONCE from the whole system graph and reused
    # for every federate: exec_config.json is resolved against the whole graph
    # and shipped whole to each federate (00_design.md 2.4 S6), so per-federate
    # synthesis would disagree with it for any class whose instances are split.
    system_binding_keys = build_binding_keys(graph.nodes)
    system_identities = build_node_identities(graph)

    lf_analysis_root = system_json.parent.parent.parent
    lf_generated_root = lf_analysis_root.parent / "lf-generated"
    lf_generated_root.mkdir(parents=True, exist_ok=True)

    # Derive system stem (same as single-process)
    full_system = generate_lf_system(
        graph, after_delay=after_delay, target_lfc=True, federated=True,
        external_topics=external_topics, corr_bounds=corr_bounds,
        timer_period_overrides=timer_period_overrides, link_delays=link_delays,
        runtime_offsets=runtime_offsets,
    )
    system_stem = full_system.name  # PascalCase system name
    # Package-qualified: source_package comes from the standard
    # lf-analysis/<package>/<stem>/system.json layout (build_system_graph and
    # _output_path both write to it; _emit_lfc_artifacts derives it the same way).
    source_package = system_json.parent.parent.name
    fed_pkg_name = (
        f"{generated_lfc_package_name(source_package, generated_package_stem(system_stem))}"
        "_federated"
    )
    fed_pkg_dir = lf_generated_root / fed_pkg_name
    fed_pkg_dir.mkdir(parents=True, exist_ok=True)

    # Compute runtime_to_key and key_to_instance (mirrors generate_lf_system internals)
    runtime_to_key = endpoint_key_map(graph)
    key_to_instance: dict[str, str] = {key: sanitize_lf_identifier(key) for key in graph.nodes}

    # Publication correspondence is admitted once over the
    # whole system with the federation map. Each federate gets its rows, and
    # an admitted cross-federate edge becomes an xcorr_g<G> link.
    xfed = XfedContext(
        node_federate=dict(fmap.node_to_federate),
        link_after_ns=fmap.after_ns_for,
        decentralized=fmap.coordination == "decentralized",
        nodes=graph.nodes,
        key_to_instance=key_to_instance,
    )
    peer_fqn = {
        key: f"{ident.namespace.rstrip('/')}/{ident.node_name}"
        for key, ident in system_identities.items()
    }
    default_after_ns = (
        parse_lf_time_ns(after_delay, source="--after-delay") if after_delay else None)
    system_corr_edges, fed_corr_plan = plan_federated_corr(
        graph,
        federate_names=fmap.federate_names,
        xfed=xfed,
        after_delay_ns=default_after_ns,
        binding_keys=system_binding_keys,
        peer_fqn=peer_fqn,
        bounds=corr_bounds,
        timer_period_overrides=timer_period_overrides,
        link_delays=link_delays,
        reaction_order=reaction_order,
    )
    # global id -> (edge, {federate: local id})
    xcorr_by_global = {
        e.edge_id: (e, {
            row.federate: row.edge_id
            for rows in fed_corr_plan.values() for row in rows if row.global_id == e.edge_id
        })
        for e in system_corr_edges if e.edge_id is not None and e.role == "cross"
    }

    # Build ALL connections (same as single-process). The intra-federate links
    # carry the delays each federate's generate_lf_system gives them, so the
    # fan-in check below sees execution.yaml's per-link delays.
    all_connections = _build_connections(
        graph.communication,
        set(graph.nodes.keys()),
        after_delay_ns=default_after_ns,
        link_delays=link_delays,
        runtime_to_key=runtime_to_key,
        key_to_instance=key_to_instance,
        nodes=graph.nodes,
        topic_edges=system_corr_edges,
        scopes=system_identities,
    )
    # Each publisher node of a merged stub input gets its own
    # input port, numbered over the whole system so every federate agrees.
    stub_fan_in = topic_fan_in(all_connections)
    route_fan_in(all_connections, stub_fan_in)

    # Classify connections as intra-federate vs cross-federate
    # instance_name → federate_name lookup
    instance_to_federate: dict[str, str] = {}
    for node_key, inst_name in key_to_instance.items():
        fed_name = fmap.federate_for(node_key)
        if fed_name:
            instance_to_federate[inst_name] = fed_name

    intra_connections: dict[str, list] = {f: [] for f in fmap.federate_names}
    cross_connections: list = []

    for conn in all_connections:
        src_inst = conn.source.split(".")[0]
        dst_inst = conn.destination.split(".")[0]
        src_fed = instance_to_federate.get(src_inst)
        dst_fed = instance_to_federate.get(dst_inst)
        if src_fed and dst_fed and src_fed == dst_fed:
            intra_connections[src_fed].append(conn)
        else:
            # Cross-federate: determine after delay from fmap override or default.
            # route_fan_in already moved a k-th publisher's link to port
            # <port>_fanin_k; the override names the subscriber's own port,
            # which route_fan_in recorded (probe P17h).
            dst_key = conn.user_destination or conn.destination
            # Without an override the link keeps its in-process delay.
            after_ns = fmap.after_ns_for(conn.source, dst_key, conn.after_delay_ns)
            conn.is_cross_federate = True
            conn.federate_after_ns = after_ns
            # STP offset only applies under decentralized coordination; None
            # under centralized means "no STP reaction is emitted" (lf_emitter).
            if fmap.coordination == "decentralized":
                conn.federate_stp_ns = fmap.stp_ns_for(conn.source, dst_key)
            cross_connections.append(conn)

    # An override that matched no cross-federate link is an error.
    from colcon_lf.federation.partition import unmatched_override_errors
    override_errors = unmatched_override_errors(fmap)
    if override_errors:
        for msg in override_errors:
            print(f"  ERROR: {msg}", file=sys.stderr)
        return 1

    # Probe P17h: a stub fan-in is deterministic only if its writers land on one tag.
    from colcon_lf.generation.lf_generator import fan_in_tag_errors
    split_errors = fan_in_tag_errors(all_connections, lambda i: instance_to_federate.get(i, ""))
    # A cross-federate tag link needs one publisher node per topic.
    count_publishes = _count_publishes()
    if count_publishes and not split_errors:
        from colcon_lf.generation.lf_generator import xtag_publisher_errors
        split_errors = xtag_publisher_errors(
            all_connections, lambda i: instance_to_federate.get(i, ""))
    if split_errors:
        for msg in split_errors:
            print(f"  ERROR: {msg}", file=sys.stderr)
        return 1

    # Item5 piece D (probes P27 to P27c): the budget check sees every link the
    # generator emits, the admitted xcorr edges' link ends included, at the
    # generator's own W. A fan-in link is keyed by the subscriber's own port
    # (probe P17h, the CONS3 fix), as the override lookups above.
    from colcon_lf.federation.partition import budget_errors
    xcorr_ports = {corr_port_name(g) for g in xcorr_by_global}
    budget_problems = budget_errors(
        fmap,
        generated_links=[
            (c.source, c.user_destination or c.destination) for c in cross_connections
            if c.source.split(".", 1)[-1] not in xcorr_ports
        ] + [e.link_ports for e, _ in xcorr_by_global.values() if e.link_ports],
    )
    if budget_problems:
        for msg in budget_problems:
            print(f"  ERROR: budget check refused: {msg}", file=sys.stderr)
        return 1

    # Print summary
    n_intra = sum(len(v) for v in intra_connections.values())
    n_cross = len(cross_connections)
    print(f"  Cross-federate connections: {n_cross}, intra-federate: {n_intra}")

    from colcon_lf.comm_analysis.models import SystemCommunication, TopicConnection, ServiceConnection, ActionConnection
    from colcon_lf.generation.lf_model import LFConnection as LFC

    class _FedGraph:
        def __init__(self, nodes, communication, name, launch_graph=None):
            self.nodes = nodes
            self.communication = communication
            self.name = name
            # The whole system's launch model: build_node_identities looks up
            # only this federate's nodes in it, so a launch remap inside one
            # federate names the declared ports.
            self.launch_graph = launch_graph
        process_groups = {}

    # The federated reactor name must match the top-level .lf filename stem.
    # We use "{system_stem}_federated" so file = Bringup_federated.lf, reactor = Bringup_federated.
    federated_reactor_name = f"{system_stem}_federated"

    # Build a mapping: (src_inst, src_port) -> list of (dst_inst, dst_port, after_ns)
    # for all cross-federate connections.  Used to determine which ports each federate
    # must expose on its outer reactor.
    #
    # cross_connections[i].source  = "inner_inst.port"
    # cross_connections[i].destination = "inner_inst.port"
    # instance_to_federate maps inner_inst -> fed_name

    # For each federate, collect the exposed ports it needs.
    # A boundary port can serve multiple inner instances:
    #   - input port → multiple inner subscribers (fan-out inside the federate)
    #   - output port → one inner publisher port; two publisher nodes on one
    #     topic leave on two outputs
    # so values are LISTS of (inner_inst, inner_port).  The boundary port itself
    # is declared once on the outer reactor; the emitter writes one forwarding
    # connection per inner endpoint.
    # Each entry additionally carries the connection's stp_offset_ns (None
    # under centralized coordination, or for output ports which never receive
    # network data so can never be tardy).
    fed_out_ports: dict[str, dict[str, list[tuple[str, str, int | None]]]] = {
        f: {} for f in fmap.federate_names
    }
    fed_in_ports: dict[str, dict[str, list[tuple[str, str, int | None]]]] = {
        f: {} for f in fmap.federate_names
    }

    # Top-level connections are deduped by (src_fed, src_port, dst_fed, dst_port).
    # Two inner-subscriber edges that share the same publishing-side port collapse
    # into a single boundary connection — LF rejects duplicate destinations.
    seen_top_conns: set[tuple[str, str, str, str]] = set()
    top_cross_conns: list = []
    legacy_guarded: dict[str, set[str]] = {f: set() for f in fmap.federate_names}
    # Boundary ports of legacy stub topic links. With publish
    # counting they carry the writer's tag log events (port -> topic, and the
    # edges an input port receives); without it the receiver warns at startup
    # that the edge keeps the count rule.
    xtag_ports: dict[str, dict[str, tuple[str, list[str]]]] = {
        f: {} for f in fmap.federate_names
    }
    count_rule_edges: dict[str, list[tuple[str, str, str]]] = {f: [] for f in fmap.federate_names}
    # Per receiving federate, topic -> publisher instance -> its
    # gated publishers of the topic, and the
    # federates writing the topic there (one: xtag_publisher_errors refuses more).
    xtag_writers: dict[str, dict[str, dict[str, int]]] = {f: {} for f in fmap.federate_names}
    xtag_writer_feds: dict[str, dict[str, set[str]]] = {f: {} for f in fmap.federate_names}
    instance_to_key = {inst: key for key, inst in key_to_instance.items()}

    # Fourth review: a topic's writers' gated publisher
    # count is used only where the analysis proves it exact; otherwise every
    # link of the topic keeps the count rule, warned at startup with the reason.
    xtag_count: dict[tuple[str, str], int] = {}
    xtag_inexact: dict[str, str] = {}
    for conn in cross_connections if count_publishes else []:
        src_inst = conn.source.split(".", 1)[0]
        if conn.topic is None or (src_inst, conn.topic) in xtag_count:
            continue
        key = instance_to_key.get(src_inst, "")
        n, why = xtag_publisher_count(
            graph.nodes.get(key), system_identities.get(key), conn.topic)
        xtag_count[(src_inst, conn.topic)] = n
        if why is not None:
            xtag_inexact.setdefault(conn.topic, f"publisher count not exact: {why}")

    # A boundary port named like a contained instance makes lfc
    # declare _lf_<name> twice. Reference system topics carry the name of
    # their publishing node, so the plain topic-named ports hit this.
    fed_instances: dict[str, set[str]] = {f: set() for f in fmap.federate_names}
    for inst_name, fed_name in instance_to_federate.items():
        fed_instances.setdefault(fed_name, set()).add(inst_name)

    xcorr_global = {corr_port_name(g): g for g in xcorr_by_global}
    for conn in cross_connections:
        src_inst, src_port = conn.source.split(".", 1)
        dst_inst, dst_port = conn.destination.split(".", 1)
        src_fed = instance_to_federate.get(src_inst, "")
        dst_fed = instance_to_federate.get(dst_inst, "")
        if not src_fed or not dst_fed:
            continue

        if src_port in xcorr_global:
            # The records of admitted edge G cross on their own
            # link (D1). They leave at t + 1 ns, so the link is
            # after d - 1 ns and they arrive at t + d. With d = 0
            # (centralized) the link is a plain zero-delay connection, so they
            # arrive at the publishing tag (t, m) itself.
            edge, local_ids = xcorr_by_global[xcorr_global[src_port]]
            outer = xcorr_outer_port_name(edge.edge_id)
            fed_out_ports[src_fed].setdefault(outer, []).append(
                (src_inst, xcorr_port_name(local_ids[src_fed]), None))
            # Under decentralized coordination
            # the ingress waits the link's stp_offset for its records, else it
            # waits 0 and every record is tardy. The xcorr ports name no yaml
            # entry, so the offset is looked up by the user's edge, like its after.
            xstp = (fmap.stp_ns_for(*edge.link_ports)
                    if fmap.coordination == "decentralized" and edge.link_ports else None)
            xin = fed_in_ports[dst_fed].setdefault(outer, [])
            xentry = (dst_inst, xcorr_port_name(local_ids[dst_fed]), xstp)
            if xentry not in xin:
                xin.append(xentry)
            top_cross_conns.append(LFC(
                source=f"{src_fed}.{outer}",
                destination=f"{dst_fed}.{outer}",
                is_cross_federate=True,
                # Records are sent at the publishing tag over the link's own
                # d. A flush edge sends at t + 1 ns instead, so its
                # link is d - 1 ns and the records still land at t + d.
                federate_after_ns=_xcorr_link_after_ns(edge.delay_ns, fmap.coordination),
            ))
            continue

        # Exposed output port name on the source federate reactor.
        # Use the port name directly; prefix with instance name if it would
        # collide with an existing input or a contained instance on the same
        # federate reactor.
        out_port_name = _boundary_port_name(
            src_port, src_inst, fed_instances[src_fed], fed_in_ports[src_fed],
            fed_out_ports[src_fed])
        # One publisher fanning out to several remote subscribers is one
        # inner endpoint: forward it once, so the legacy guard below names
        # it once (a repeated trigger is a C redeclaration).
        out_inners = fed_out_ports[src_fed].setdefault(out_port_name, [])
        if (src_inst, src_port, None) not in out_inners:
            out_inners.append((src_inst, src_port, None))

        # Exposed input port name on the destination federate reactor.
        in_port_name = _boundary_port_name(
            dst_port, dst_inst, fed_instances[dst_fed], fed_out_ports[dst_fed])
        in_inners = fed_in_ports[dst_fed].setdefault(in_port_name, [])
        if (dst_inst, dst_port, conn.federate_stp_ns) not in in_inners:
            in_inners.append((dst_inst, dst_port, conn.federate_stp_ns))
        if conn.topic is not None:
            edge = f"{conn.source} -> {conn.user_destination or conn.destination}"
            reason = xtag_inexact.get(conn.topic) if count_publishes else (
                "generated with RCLLF_COUNT_PUBLISHES=0")
            if reason is None:
                xtag_ports[src_fed].setdefault(out_port_name, (conn.topic, []))
                edges = xtag_ports[dst_fed].setdefault(in_port_name, (conn.topic, []))[1]
                if edge not in edges:
                    edges.append(edge)
                src_inst = conn.source.split(".", 1)[0]
                xtag_writers[dst_fed].setdefault(conn.topic, {})[src_inst] = \
                    xtag_count[(src_inst, conn.topic)]
                xtag_writer_feds[dst_fed].setdefault(conn.topic, set()).add(src_fed)
            elif (edge, conn.topic, reason) not in count_rule_edges[dst_fed]:
                count_rule_edges[dst_fed].append((edge, conn.topic, reason))

        # Top-level connection: dedupe so a single publisher-side port maps to
        # exactly one inbound port per receiving federate.  Multiple inner
        # subscribers share the same boundary port and fan out internally.
        key = (src_fed, out_port_name, dst_fed, in_port_name)
        if key in seen_top_conns:
            continue
        seen_top_conns.add(key)

        top_conn = LFC(
            source=f"{src_fed}.{out_port_name}",
            destination=f"{dst_fed}.{in_port_name}",
            is_cross_federate=True,
            federate_after_ns=conn.federate_after_ns,
        )
        top_cross_conns.append(top_conn)
        if (conn.federate_after_ns or 0) > 0:
            # Every microstep of one time lands on one tag.
            legacy_guarded[src_fed].add(out_port_name)

    # The delay each link across federates runs, for the
    # federated resolved model, and the carriers each federate registers so
    # the read-back can name the network delay it reads.
    cross_links, network_links = _federated_link_facts(
        cross_connections, xcorr_global, xcorr_by_global, instance_to_federate,
        key_to_instance, fmap)
    _stage_federated_resolved_model(system_json, cross_links)

    # Generate per-federate packages
    # federate_launch_stems[fed_name] = PascalCase LF system class name
    # federate_parameters[fed_name] = its run-time timer offsets
    federate_parameters: dict[str, list[tuple[str, str, str]]] = {}
    federate_launch_stems: dict[str, str] = {}
    # per-federate dep info needed by coordinator CMakeLists
    federate_dep_info: dict[str, dict] = {}

    fed_trace_parts: list = []
    for fed_name in fmap.federate_names:
        fed_node_keys = fmap.nodes_for(fed_name)
        if not fed_node_keys:
            continue
        fed_node_set = set(fed_node_keys)
        fed_nodes = {k: v for k, v in graph.nodes.items() if k in fed_node_set}

        # Filter communication to intra-federate only
        fed_topics = []
        for tc in graph.communication.topics:
            pubs_in = [p for p in tc.publishers if runtime_to_key.get(p, p) in fed_node_set]
            subs_in = [s for s in tc.subscribers if runtime_to_key.get(s, s) in fed_node_set]
            if pubs_in and subs_in:
                fed_topics.append(TopicConnection(
                    topic=tc.topic,
                    message_type=getattr(tc, "message_type", ""),
                    publishers=pubs_in,
                    subscribers=subs_in,
                    after_delay_ns=tc.after_delay_ns,
                ))

        fed_services = []
        for sc in graph.communication.services:
            if runtime_to_key.get(sc.server, sc.server) in fed_node_set:
                clients_in = [c for c in sc.clients if runtime_to_key.get(c, c) in fed_node_set]
                if clients_in:
                    fed_services.append(ServiceConnection(
                        service=sc.service,
                        service_type=getattr(sc, "service_type", ""),
                        server=sc.server,
                        clients=clients_in,
                    ))

        fed_actions = []
        for ac in graph.communication.actions:
            if not ac.server:
                continue
            if runtime_to_key.get(ac.server, ac.server) in fed_node_set:
                clients_in = [c for c in ac.clients if runtime_to_key.get(c, c) in fed_node_set]
                # An action with no client anywhere stays: its server takes
                # external requests through a physical action.
                if clients_in or not ac.clients:
                    fed_actions.append(ActionConnection(
                        action=ac.action,
                        action_type=getattr(ac, "action_type", ""),
                        server=ac.server,
                        clients=clients_in,
                    ))

        fed_comm = SystemCommunication(
            topics=fed_topics, services=fed_services, actions=fed_actions,
            endpoint_ids=graph.communication.endpoint_ids,
        )
        fed_graph = _FedGraph(nodes=fed_nodes, communication=fed_comm, name=fed_name,
                              launch_graph=getattr(graph, "launch_graph", None))

        # Generate LFSystem for this federate
        fed_lf = generate_lf_system(
            fed_graph, after_delay=after_delay, target_lfc=True, federated=True,
            binding_keys=system_binding_keys, external_topics=external_topics,
            timer_period_overrides=timer_period_overrides,
            corr_plan=fed_corr_plan.get(fed_name, []),
            corr_bounds=corr_bounds,
            ingress_capacity=ingress_capacity,
            stub_fan_in=stub_fan_in,
            link_delays=link_delays,
            reaction_order=reaction_order,
            runtime_offsets=runtime_offsets,
            output_deadlines=output_deadlines,
        )
        fed_lf.federate_name = fed_name
        stray = set(fed_lf.runtime_offsets) - set(full_system.runtime_offsets)
        if stray:
            raise ValueError(f"federate {fed_name}: run-time timer offsets {sorted(stray)} "
                             "are named differently in the whole system")
        fed_lf.federation = fmap
        fed_lf.network_links = network_links.get(fed_name, [])
        federate_launch_stems[fed_name] = fed_lf.name  # PascalCase class name

        # Attach cross-federate ports so lf_emitter adds them to the outer reactor
        # and emits forwarding connections.  One tuple per (boundary_port, inner)
        # pair: the emitter dedupes the port DECLARATION but writes one forwarding
        # connection per tuple, allowing fan-out (one input → many subscribers).
        # Format: (port_name, direction, lf_type, inner_instance, inner_port, stp_offset_ns)
        cross_ports: list[tuple[str, str, str, str, str, int | None]] = []
        # An action channel crosses with its count.
        counted_ports = {
            p.name for r in fed_lf.reactors for p in r.ports if p.type == ACTION_PORT_TYPE
        }

        def _port_type(name: str, inner_port: str) -> str:
            if name.startswith("xcorr_g"):
                return XCORR_PORT_TYPE
            if name in xtag_ports[fed_name]:
                return XTAG_PORT_TYPE
            return ACTION_PORT_TYPE if inner_port in counted_ports else "stub_t"

        for out_port_name, inners in fed_out_ports[fed_name].items():
            for inner_inst, inner_port, _stp_ns in inners:
                cross_ports.append(
                    (out_port_name, "output", _port_type(out_port_name, inner_port), inner_inst,
                     inner_port, None)
                )
        for in_port_name, inners in fed_in_ports[fed_name].items():
            for inner_inst, inner_port, stp_ns in inners:
                cross_ports.append(
                    (in_port_name, "input", _port_type(in_port_name, inner_port), inner_inst,
                     inner_port, stp_ns)
                )
        fed_lf.cross_federate_ports = cross_ports
        fed_lf.legacy_guard_ports = sorted(legacy_guarded[fed_name])
        fed_lf.legacy_guard_max = 1 if fmap.coordination == "decentralized" else 2
        fed_lf.xtag_ports = xtag_ports[fed_name]
        for topic, feds in xtag_writer_feds[fed_name].items():
            # One writer federate per crossing topic: the binding keeps one
            # writer session per topic.
            assert len(feds) == 1, (topic, sorted(feds))
        fed_lf.xtag_expect = {t: sum(w.values()) for t, w in xtag_writers[fed_name].items()}
        fed_lf.count_rule_edges = count_rule_edges[fed_name]

        # Emit .lf into coordinator's lf/{fed_name}/ (lfc resolves imports relative to top-level)
        top_lf_dir = fed_pkg_dir / "lf"
        top_lf_dir.mkdir(parents=True, exist_ok=True)
        fed_lf_subdir = top_lf_dir / fed_name
        fed_lf_subdir.mkdir(parents=True, exist_ok=True)
        lf_file = fed_lf_subdir / f"{fed_lf.name}.lf"
        lf_file.write_text(emit_lf_system(fed_lf), encoding="utf-8")

        # RID table and headers — go into coordinator's lf/{fed_name}/include/
        class_to_reactor = {r.name: r for r in fed_lf.reactors}
        rid_table = collect_rid_table(
            class_to_reactor, fed_graph, binding_keys=system_binding_keys,
            timer_period_overrides=timer_period_overrides,
        )
        header_text = emit_reaction_ids_header(rid_table)
        include_dir = fed_lf_subdir / "include"
        include_dir.mkdir(parents=True, exist_ok=True)
        (include_dir / "ros2_lf_reaction_ids.h").write_text(header_text, encoding="utf-8")

        # RID init cpp and binding sources go into per-federate package src/
        fed_sub_pkg_name = f"{fed_pkg_name}_{fed_name}"
        fed_sub_pkg_dir = lf_generated_root / fed_sub_pkg_name
        fed_sub_pkg_dir.mkdir(parents=True, exist_ok=True)
        src_dir = fed_sub_pkg_dir / "src"
        src_dir.mkdir(parents=True, exist_ok=True)
        # Acknowledgements carry binding keys, like the RID table.
        fed_keys = {system_binding_keys.get(n, ni.class_name) for n, ni in fed_graph.nodes.items()}
        init_cpp = emit_rid_init_cpp(
            rid_table, fed_sub_pkg_name, corr_edges=fed_lf.corr_edges,
            legacy_ingress=fed_lf.corr_legacy_ingress,
            publisher_qos=collect_publisher_qos(fed_graph, binding_keys=system_binding_keys),
            foreign_executor_acks=[
                a for a in foreign_executor_acks or [] if a[0] in fed_keys
            ],
            tf2_configs=[c for c in tf2_configs or [] if c[0] in fed_keys],
            lf_system=fed_lf,
        )
        (src_dir / "ros2_lf_reaction_ids_init.cpp").write_text(init_cpp, encoding="utf-8")
        _write_correspondence_json(fed_sub_pkg_dir, fed_lf.corr_edges)
        # Collected for the one static trace manifest of the federation.
        fed_trace_parts.append((fed_name, fed_sub_pkg_dir, fed_lf.corr_edges, rid_table))

        # node_factories.cpp for non-component nodes — one registration per
        # node *instance*, keyed by the system-wide binding key.
        component_nodes = [ni for ni in fed_graph.nodes.values() if ni.takes_component_path]
        non_component_items = [
            (key, ni) for key, ni in fed_graph.nodes.items() if not ni.takes_component_path
        ]
        non_component_nodes = [ni for _, ni in non_component_items]
        if non_component_nodes:
            nodes_dir = src_dir / "nodes"
            nodes_dir.mkdir(parents=True, exist_ok=True)
            staged_sources = []
            staged_text: dict = {}
            staged_from: dict = {}
            for idx, (_node_key, ni) in enumerate(non_component_items):
                src_file = str(ni.source_file) if ni.source_file else ""
                pkg_nodes_dir = nodes_dir / (ni.package or "unknown")
                pkg_nodes_dir.mkdir(exist_ok=True)
                dest = _staged_node_dest(pkg_nodes_dir, src_file, ni, staged_from)
                define_line = (
                    _staged_define_lines(ni)
                    + f"#define main lf_unused_main_{idx}\n"
                    + _STAGED_MAIN_PRAGMA
                )
                # Header-less nodes: append a factory next to the class
                # definition (same scheme as the non-federated emitter).
                factory_suffix = ""
                if not ni.header_file:
                    define_line += _HEADERLESS_FACTORY_INCLUDES
                    factory_suffix = emit_headerless_factory_suffix(
                        idx, ni.class_name,
                        qualified_name=getattr(ni, "qualified_name", "") or "",
                        auto_transition=(auto_transition or {}).get(_node_key, True),
                    )
                # Two instances of one class share one source file: stage it
                # once and append each instance's factory, else the second write
                # drops the first instance's ros2_lf_make_node_{idx}.
                if dest in staged_text:
                    staged_text[dest] += factory_suffix
                    dest.write_text(staged_text[dest], encoding="utf-8")
                    continue
                staged_text[dest] = (
                    define_line + _stage_node_source_or_fail(src_file, ni) + factory_suffix)
                dest.write_text(staged_text[dest], encoding="utf-8")
                staged_sources.append((ni.class_name, ni.package or "", f"src/nodes/{ni.package or 'unknown'}/{dest.name}", idx))
        else:
            staged_sources = []

        import textwrap as _tw
        if non_component_nodes:
            (src_dir / "node_factories.cpp").write_text(
                emit_node_factories_cpp(
                    _factory_entries(
                        non_component_items, system_binding_keys, system_identities,
                        auto_transition,
                    )
                )
            )
        else:
            (src_dir / "node_factories.cpp").write_text(
                emit_empty_node_factories_cpp("no non-component nodes.")
            )

        # ros2_lf_startup.cpp
        startup_text = _tw.dedent(f"""\
            // Auto-generated by colcon lf-generate. DO NOT EDIT.
            // Copyright 2024 rcllf Contributors
            // SPDX-License-Identifier: Apache-2.0
            #include <cstdlib>
            #include "ros2_lf_binding/ros2_lf_binding.h"

            void ros2_lf_reaction_ids_init();
            void ros2_lf_register_all_nodes();

            static void ros2_lf_shutdown_atexit() {{
                ros2_lf_runtime_shutdown();
            }}

            // The link wraps reactor-c's start time handshake
            // (-Wl,--wrap in ros2_lf_bindings.cmake). The RTI answers once
            // every federate has connected, so the peer check runs then,
            // before tag 0, and its timeout no longer spans the launch.
            extern "C" void __real_lf_synchronize_with_other_federates(void);
            extern "C" void __wrap_lf_synchronize_with_other_federates(void) {{
                __real_lf_synchronize_with_other_federates();
                ros2_lf_runtime_peer_check();
            }}

            // Known limitation: reactor-c's termination() runs before
            // the atexit shutdown below and resigns to the RTI. The RTI can hold
            // that resign behind a peer's until the peer exits, while the peer
            // waits for this federate's end counts. Publish them first: the
            // binding shutdown runs here, before the resign; the atexit call
            // then only ends the process.
            // Only a normal end: after a SIGINT the MSG_TYPE_FAILED to the RTI
            // goes out first and the atexit shutdown runs as before.
            struct environment_t;
            extern "C" bool _lf_normal_termination;
            extern "C" void __real_lf_terminate_execution(environment_t* env);
            extern "C" void __wrap_lf_terminate_execution(environment_t* env) {{
                if (_lf_normal_termination) {{
                    ros2_lf_runtime_shutdown_before_resign();
                    ros2_lf_runtime_test_resign_delay();
                }}
                __real_lf_terminate_execution(env);
            }}

            __attribute__((constructor))
            static void ros2_lf_pre_main_init() {{
                ros2_lf_reaction_ids_init();
                static const char* argv0[] = {{"lf_bringup", nullptr}};
                int argc = 1;
                char** argv = const_cast<char**>(argv0);
                ros2_lf_runtime_init(argc, argv);
                ros2_lf_register_all_nodes();
                ros2_lf_runtime_load_nodes();
                ros2_lf_runtime_defer_peer_check();
                // Anchor LF logical time zero to the instant DDS discovery
                // settles, so the first tags are not released in a startup burst.
                ros2_lf_runtime_wait_ready();
                std::atexit(ros2_lf_shutdown_atexit);
            }}
        """)
        (src_dir / "ros2_lf_startup.cpp").write_text(
            _declare_external_topics(startup_text, external_topics, external_anchors),
            encoding="utf-8",
        )

        # Per-federate system.json (filtered to this federate's nodes)
        fed_system_json: Path | None = None
        if system_json is not None:
            import json as _json
            raw = _json.loads(system_json.read_text(encoding="utf-8"))
            all_nodes = raw.get("nodes", {})
            if "nodes" in raw:
                raw["nodes"] = {k: v for k, v in raw["nodes"].items() if k in fed_node_set}
            if "communication" in raw:
                comm = raw["communication"]
                # The topics filtered out below cross this
                # federate's boundary. Their system-wide endpoint counts let the
                # runtime wait for DDS to match them before the first tag.
                raw[CROSS_FEDERATE_TOPICS_KEY] = cross_federate_topics(
                    comm.get("topics", []), fed_node_set, runtime_to_key, all_nodes,
                )
                if "topics" in comm:
                    comm["topics"] = [
                        t for t in comm["topics"]
                        if (all(runtime_to_key.get(p, p) in fed_node_set for p in t.get("publishers", []))
                            and all(runtime_to_key.get(s, s) in fed_node_set for s in t.get("subscribers", [])))
                    ]
                if "services" in comm:
                    comm["services"] = [
                        s for s in comm["services"]
                        if runtime_to_key.get(s.get("server", ""), s.get("server", "")) in fed_node_set
                    ]
                if "actions" in comm:
                    comm["actions"] = [
                        a for a in comm["actions"]
                        if runtime_to_key.get(a.get("server", ""), a.get("server", "")) in fed_node_set
                    ]
            # Per-instance component list, filtered to this federate's nodes.
            # Keys come from the system-wide map so every federate agrees with
            # the whole exec_config.json table it receives.
            raw[COMPONENT_INSTANCES_KEY] = [
                entry
                for key, entry in zip(
                    [k for k, ni in graph.nodes.items() if ni.takes_component_path],
                    build_component_instances(
                        graph, system_binding_keys, system_identities,
                    ),
                )
                if key in fed_node_set
            ]
            fed_system_json = fed_sub_pkg_dir / "system.json"
            fed_system_json.write_text(_json.dumps(raw, indent=2), encoding="utf-8")

        # Per-federate exec_config.json — the WHOLE resolved table, unfiltered
        # (00_design.md section 2.4 S6: simpler; rows for other federates are
        # simply never looked up). Staged into the federate's own package dir
        # so it installs and is discoverable via get_package_share_directory,
        # mirroring fed_system_json above.
        fed_exec_config_json: Path | None = None
        if exec_config_json_path is not None and exec_config_json_path.is_file():
            fed_exec_config_json = fed_sub_pkg_dir / "exec_config.json"
            fed_exec_config_json.write_text(
                exec_config_json_path.read_text(encoding="utf-8"), encoding="utf-8"
            )

        # Collect dep info for coordinator CMakeLists
        component_packages = sorted({ni.package for ni in component_nodes if ni.package})
        non_component_packages = sorted({ni.package for ni in non_component_nodes if ni.package})
        all_nodes_list = list(fed_graph.nodes.values())
        extra_packages: set[str] = set()
        if any(getattr(ni, "action_servers", []) or getattr(ni, "action_clients", []) for ni in all_nodes_list):
            extra_packages.add("rclcpp_action")
        direct_packages = set(component_packages) | set(non_component_packages) | extra_packages
        transitive: set[str] = set()
        if system_json is not None and non_component_packages:
            from colcon_lf.generation.package_deps import _read_package_deps
            workspace_src = system_json.parent
            for _ in range(6):
                workspace_src = workspace_src.parent
                if (workspace_src / "src").is_dir():
                    break
            for pkg in non_component_packages:
                for dep in _read_package_deps(workspace_src / "src", pkg):
                    if dep not in direct_packages:
                        transitive.add(dep)
        _hardcoded = {"rclcpp", "rclcpp_components", "ros2_lf_binding"}
        all_dep_packages = sorted(direct_packages | transitive)
        federate_dep_info[fed_name] = {
            "all_dep_packages": all_dep_packages,
            "staged_sources": staged_sources,
            "non_component_nodes": non_component_nodes,
            "system_json": fed_system_json,
        }

        # Per-federate package: launch + system.json + package.xml only.
        # The binary is built by the coordinator CMakeLists and installed into
        # the coordinator's lib/<coord_pkg_name>/. The per-federate launch file
        # references it from the coordinator package.
        _emit_federate_launch_package(
            pkg_dir=fed_sub_pkg_dir,
            pkg_name=fed_sub_pkg_name,
            coord_pkg_name=fed_pkg_name,
            fed_name=fed_name,
            lf_stem=fed_lf.name,
            system_json=fed_system_json,
            all_dep_packages=all_dep_packages,
            exec_config_json_path=fed_exec_config_json,
            fed_lf=fed_lf,
            runtime_offsets_table=full_system.runtime_offsets,
            launch_lf_args=run_mode_launch_args(fast=fast),
        )
        print(f"  -> {fed_sub_pkg_dir}/ (federate: {fed_name})")
        federate_parameters[fed_name] = list(fed_lf.parameters)

    # Emit top-level federated .lf
    # The federated reactor name must match the filename stem.
    top_target_options = {
        "build-type": "RelWithDebInfo",
        "keepalive": True,
        # Path is relative to the staged top-level .lf at lf-src/<reactor>.lf;
        # the dispatch file lives at lf-src/include/ros2_lf_bindings.cmake.
        "cmake-include": '"include/ros2_lf_bindings.cmake"',
    }
    # Only add the target property for decentralized: centralized is LF's own
    # default, so omitting it there keeps existing (centralized) generated
    # output byte-identical to before this feature.
    if fmap.coordination == "decentralized":
        top_target_options["coordination"] = "decentralized"
    # The logical timeout goes on the top-level file, the one lfc
    # reads the target block from; the per-federate files are imports. Fast
    # mode is a launch argument of every federate (run_mode_launch_args).
    top_target_options.update(run_mode_target_options(fast=fast, timeout=timeout))
    top_lf_text = emit_federated_top_level(
        system_name=federated_reactor_name,
        federate_names=fmap.federate_names,
        cross_connections=top_cross_conns,
        target="CCpp",
        target_options=top_target_options,
        federate_lf_stems=federate_launch_stems,
        coordination=fmap.coordination,
        federate_parameters=federate_parameters,
    )
    top_lf_dir = fed_pkg_dir / "lf"
    top_lf_dir.mkdir(parents=True, exist_ok=True)
    top_lf_file = top_lf_dir / f"{federated_reactor_name}.lf"
    top_lf_file.write_text(top_lf_text, encoding="utf-8")
    print(f"  -> {top_lf_file} (top-level federated reactor)")

    # Coordinator package: runs lfc on the federated .lf, builds all per-federate binaries
    _emit_coordinator_package(
        pkg_dir=fed_pkg_dir,
        pkg_name=fed_pkg_name,
        system_stem=system_stem,
        federated_reactor_name=federated_reactor_name,
        federate_names=fmap.federate_names,
        federate_launch_stems=federate_launch_stems,
        federate_dep_info=federate_dep_info,
        lf_file=top_lf_file,
        coordination=fmap.coordination,
    )
    print(f"  -> {fed_pkg_dir}/ (federation coordinator package)")

    _emit_federated_trace_manifest(system_json=system_json, parts=fed_trace_parts)
    return 0


FEDERATED_RESOLVED_MODEL = "resolved_model_federated.json"


def _xcorr_link_after_ns(delay_ns: int, coordination: str) -> int | None:
    """The `after` of an admitted edge's record link across federates.

    Records are sent at the publishing tag over the link's own d. A
    flush edge sends at t + 1 ns, so its link is d - 1 ns and the records
    still land at t + d. A
    centralized d = 0 link is a plain zero-delay connection (``None``, no
    ``after``), so the records arrive at their publication tag (t, m) as in
    one process; the binding's ingress files them there (``set_zero_link``)
    and its egress counts a message of the stop tag as delivered
    (``set_corr_edge_zero_link``, ``xfed_zero_link``).
    A decentralized d = 0 link keeps ``after 0`` and (t, m + 1).
    """
    from colcon_lf.generation.lf_generator import xfed_flush, xfed_zero_link
    decentralized = coordination == "decentralized"
    if xfed_flush(delay_ns, decentralized):
        return delay_ns - 1
    if xfed_zero_link(delay_ns, decentralized):
        return None
    return delay_ns


def _federated_link_facts(cross_connections, xcorr_global, xcorr_by_global,
                          instance_to_federate, key_to_instance, fmap):
    """``(cross_links, network_links)`` of a federation.

    ``cross_links`` has one row per directed channel across federates, in the
    form :func:`colcon_lf.resolved_model.resolve.federate_link_records` takes.
    The delay d comes from ``FederationMap.after_ns_for``: an admitted edge
    holds it as ``delay_ns`` and runs ``after d - 1 ns``, a legacy
    link runs ``federate_after_ns``. ``network_links[federate]`` are the rows
    the federate registers (``readback_links.link_rows``): carrier
    ``network`` where the link arrives, ``network-out`` where it leaves, with
    the local correspondence edge id of an admitted link. An override is
    cited only when it names the exact ports the delay was looked up by."""
    from colcon_lf.federation.partition import DEFAULT_CROSS_FEDERATE_AFTER_NS
    from colcon_lf.generation.lf_generator import xcorr_port_name, xfed_flush
    from colcon_lf.resolved_model.model import (
        PROVENANCE_EXPLICITLY_CONFIGURED, PROVENANCE_EXTRACTED,
    )

    inst_to_key = {inst: key for key, inst in key_to_instance.items()}

    def source(ports, delay_ns: int) -> tuple[str, str]:
        # The override after_ns_for applied: the one naming exactly these ports.
        for ov in fmap.after_overrides:
            if (ov.from_port, ov.to_port) == ports:
                where = f"{fmap.source}: " if fmap.source else ""
                return (PROVENANCE_EXPLICITLY_CONFIGURED,
                        f"{where}after_overrides {ov.from_port} -> {ov.to_port}")
        if delay_ns != DEFAULT_CROSS_FEDERATE_AFTER_NS:
            # No override: the link kept its configured in-process delay.
            return (PROVENANCE_EXPLICITLY_CONFIGURED,
                    "the link's in-process delay (--after-delay, execution.yaml "
                    "defaults.after_delay or system.json after_delay_ns)")
        return PROVENANCE_EXTRACTED, "federation.partition.DEFAULT_CROSS_FEDERATE_AFTER_NS"

    cross_links: list[dict] = []
    network_links: dict[str, list[dict]] = {}
    seen_edges: set[int] = set()
    for conn in cross_connections:
        src_inst, src_port = conn.source.split(".", 1)
        dst_inst, dst_port = conn.destination.split(".", 1)
        src_fed = instance_to_federate.get(src_inst, "")
        dst_fed = instance_to_federate.get(dst_inst, "")
        if not src_fed or not dst_fed:
            continue
        if src_port in xcorr_global:
            edge, local_ids = xcorr_by_global[xcorr_global[src_port]]
            if edge.edge_id in seen_edges:
                continue
            seen_edges.add(edge.edge_id)
            link = ("topic", edge.pub_node, edge.sub_node, edge.topic)
            after_ns = network_ns = edge.delay_ns
            prov, evidence = source(edge.link_ports, edge.delay_ns)
            network_evidence = evidence  # sent at the publishing tag
            if xfed_flush(edge.delay_ns, fmap.coordination == "decentralized"):
                network_ns = edge.delay_ns - 1
                network_evidence = (f"{evidence}, minus 1 ns: a flush edge's records "
                                    "leave at t + 1 ns")
            in_port, in_edge = xcorr_port_name(local_ids[dst_fed]), local_ids[dst_fed]
            out_edge = local_ids[src_fed]
        elif conn.link is not None:
            link = conn.link
            after_ns = network_ns = conn.federate_after_ns
            if after_ns is None:
                after_ns = network_ns = DEFAULT_CROSS_FEDERATE_AFTER_NS
            # A fan-in link cites the override of the subscriber's own port (P17h).
            user_dst = getattr(conn, "user_destination", None) or conn.destination
            prov, evidence = source((conn.source, user_dst), after_ns)
            network_evidence = evidence
            in_port, in_edge, out_edge = dst_port, -1, -1
        else:
            continue
        kind, src, dst, name = link
        src, dst = inst_to_key.get(src_inst, src), inst_to_key.get(dst_inst, dst)
        cross_links.append({
            "kind": kind, "src": src, "dst": dst, "name": name, "after_ns": after_ns,
            "network_ns": network_ns, "provenance": prov, "evidence": evidence,
            "network_evidence": network_evidence, "admitted": in_edge >= 0,
        })
        row = {"kind": kind, "src": src, "dst": dst, "name": name,
               "src_instance": src_inst, "dst_instance": dst_inst}
        network_links.setdefault(dst_fed, []).append(
            {**row, "carrier": "network", "dst_port": in_port, "edge": in_edge})
        network_links.setdefault(src_fed, []).append(
            {**row, "carrier": "network-out", "dst_port": "", "edge": out_edge})
    return cross_links, network_links


def _stage_federated_resolved_model(system_json: Path, cross_links: list[dict]) -> None:
    """``resolved_model_federated.json``, the resolved model with the
    link delays the federated program runs. The unfederated program of the same
    analysis keeps ``resolved_model.json``."""
    from colcon_lf.resolved_model.model import ResolvedModel, finalize, from_json, to_json
    from colcon_lf.resolved_model.resolve import federate_link_records

    base = system_json.parent / "resolved_model.json"
    target = system_json.parent / FEDERATED_RESOLVED_MODEL
    if not base.is_file():
        target.unlink(missing_ok=True)
        return
    model = from_json(base.read_text(encoding="utf-8"))
    fed = finalize(ResolvedModel(
        system=model.system, claim_status=model.claim_status,
        records=federate_link_records(model.records, cross_links),
        mutation_channels=model.mutation_channels, inputs=model.inputs,
        schema=model.schema, schema_version=model.schema_version,
    ))
    target.write_text(to_json(fed), encoding="utf-8")
    print(f"  -> {target} ({len(cross_links)} link(s) across federates)")


def _emit_federated_trace_manifest(*, system_json: Path, parts) -> str:
    """One static trace manifest for the whole federation (every
    federate binary an expected producer, each edge row naming its federate),
    and one ``rcllf_trace_build_info`` source per federate sub-package, all
    carrying the same manifest hash. Returns the manifest hash."""
    import hashlib

    from colcon_lf.generation.trace_manifest import (
        BUILD_INFO_CPP,
        FEDERATED_MANIFEST_NAME,
        build_static_manifest,
        emit_build_info_cpp,
        find_provider_marker,
        generated_source_hash,
        write_static_manifest,
    )

    model_hash = None
    resolved_model_path = system_json.parent / FEDERATED_RESOLVED_MODEL
    if resolved_model_path.is_file():
        from colcon_lf.resolved_model.model import from_json

        model_hash = from_json(resolved_model_path.read_text(encoding="utf-8")).model_hash
    source_hashes = {name: generated_source_hash(pkg_dir) for name, pkg_dir, _e, _r in parts}
    combined = hashlib.sha256(
        "".join(f"{n}:{h}\n" for n, h in sorted(source_hashes.items())).encode("utf-8")
    ).hexdigest()
    doc = build_static_manifest(
        executables=[f"federate__{name}" for name, _p, _e, _r in parts],
        corr_edges=[], rid_table=[], model_hash=model_hash,
        generated_source_hash=combined, provider_marker=find_provider_marker(),
    )
    doc["federated"] = True
    for name, _pkg_dir, edges, rid_table in parts:
        part = build_static_manifest(
            executables=[], corr_edges=edges, rid_table=rid_table, model_hash=None,
            generated_source_hash="", provider_marker=None,
        )
        doc["edges"] += [dict(e, federate=name) for e in part["edges"]]
        doc["rids"] += [dict(r, federate=name) for r in part["rids"]]
    manifest_path = system_json.parent / FEDERATED_MANIFEST_NAME
    manifest_hash = write_static_manifest(doc, manifest_path)
    for name, pkg_dir, _e, _r in parts:
        (pkg_dir / "src" / BUILD_INFO_CPP).write_text(
            emit_build_info_cpp(manifest_hash, source_hashes[name], model_hash), encoding="utf-8",
        )
    print(f"  -> {manifest_path} (federated, sha256 {manifest_hash[:12]})")
    return manifest_hash


def _emit_federate_launch_package(
    *,
    pkg_dir: Path,
    pkg_name: str,
    coord_pkg_name: str,
    fed_name: str,
    lf_stem: str,
    system_json: Path | None,
    all_dep_packages: list,
    exec_config_json_path: Path | None = None,
    fed_lf=None,
    runtime_offsets_table: list | None = None,
    launch_lf_args: list[str] | None = None,
) -> None:
    """Emit a minimal per-federate package: package.xml + launch file only.

    The binary is built and installed by the coordinator CMakeLists.txt.
    The per-federate launch file references the binary from the coordinator
    package. ``exec_config_json_path``, when given, is the per-federate copy
    of the WHOLE resolved exec_config.json (00_design.md section 2.4 S6) —
    installed and wired into ``additional_env`` alongside SYSTEM_JSON, same
    idiom, new key ``ROS2_LF_EXEC_CONFIG``.
    """
    import textwrap as _tw

    _hardcoded = {"rclcpp", "rclcpp_components", "ros2_lf_binding"}
    dep_xml = "\n".join(f"  <depend>{p}</depend>" for p in all_dep_packages if p not in _hardcoded)
    pkg_xml = (
        '<?xml version="1.0"?>\n'
        '<?xml-model href="http://download.ros.org/schema/package_format3.xsd"\n'
        '    schematypens="http://www.w3.org/2001/XMLSchema"?>\n'
        f'<package format="3">\n'
        f'  <name>{pkg_name}</name>\n'
        f'  <version>0.2.1</version>\n'
        f'  <description>Federation federate {fed_name} — launch and system.json only.</description>\n'
        f'  <maintainer email="harun.teper@cps.rwth-aachen.de">colcon-lf</maintainer>\n'
        f'  <license>Apache-2.0</license>\n'
        f'\n'
        f'  <buildtool_depend>ament_cmake</buildtool_depend>\n'
        f'  <depend>rclcpp</depend>\n'
        f'  <depend>rclcpp_components</depend>\n'
        f'  <depend>ros2_lf_binding</depend>\n'
        f'{dep_xml}\n'
        f'\n'
        f'  <export>\n'
        f'    <build_type>ament_cmake</build_type>\n'
        f'  </export>\n'
        f'</package>\n'
    )
    (pkg_dir / "package.xml").write_text(pkg_xml, encoding="utf-8")

    # Minimal CMakeLists — just install launch/ and system.json (binary comes from coordinator)
    cmake_lines = [
        f"cmake_minimum_required(VERSION 3.19)",
        f"project({pkg_name})",
        f"",
        f"find_package(ament_cmake REQUIRED)",
        f"",
        f"install(DIRECTORY launch/",
        f"    DESTINATION share/${{PROJECT_NAME}}/launch",
        f")",
    ]
    if system_json is not None:
        cmake_lines += [
            f"if(EXISTS \"${{CMAKE_CURRENT_SOURCE_DIR}}/system.json\")",
            f"    install(FILES system.json",
            f"        DESTINATION share/${{PROJECT_NAME}}",
            f"    )",
            f"endif()",
        ]
    if exec_config_json_path is not None:
        cmake_lines += [
            f"if(EXISTS \"${{CMAKE_CURRENT_SOURCE_DIR}}/exec_config.json\")",
            f"    install(FILES exec_config.json",
            f"        DESTINATION share/${{PROJECT_NAME}}",
            f"    )",
            f"endif()",
        ]
    cmake_lines += ["", "ament_package()"]
    (pkg_dir / "CMakeLists.txt").write_text("\n".join(cmake_lines) + "\n", encoding="utf-8")

    launch_dir = pkg_dir / "launch"
    launch_dir.mkdir(parents=True, exist_ok=True)

    # The binary federate__<fed_name> is installed by the coordinator package.
    # lfc names federates as "federate__<instance_name>" where instance_name = fed_name.
    binary_name = f"federate__{fed_name}"

    needs_share_dir_import = system_json is not None or exec_config_json_path is not None

    if system_json is not None:
        system_json_expr = (
            f"os.path.join(get_package_share_directory('{pkg_name}'), 'system.json')"
        )
    else:
        system_json_expr = 'os.environ.get("SYSTEM_JSON", "")'

    if exec_config_json_path is not None:
        exec_config_expr = (
            f"os.path.join(get_package_share_directory('{pkg_name}'), 'exec_config.json')"
        )
    else:
        exec_config_expr = 'os.environ.get("ROS2_LF_EXEC_CONFIG", "")'

    extra_import = (
        "from ament_index_python.packages import get_package_share_directory\n"
        if needs_share_dir_import else ""
    )

    if fed_lf is None:
        from colcon_lf.generation.lf_model import LFSystem

        fed_lf = LFSystem(name=lf_stem)
    offsets_stmt, offsets_expr = _timer_offsets_launch(
        fed_lf, runtime_offsets_table or [], own=True)
    launch_text = _tw.dedent(f"""\
        # Auto-generated by colcon lf-generate --federate. DO NOT EDIT.
        # Standalone launch for federate {fed_name}. Coordination mode (centralized
        # or decentralized) is fixed at generation time by --coordination; see the
        # federated .lf target property for which one this build used.
        # Reads RTI_HOST/RTI_PORT from env so this federate can be started
        # independently against an externally-managed RTI (e.g. the `rti`
        # compose service or another running RTI).
        import os
        import runpy
        import shlex
        from launch import LaunchDescription
        from launch.actions import RegisterEventHandler
        from launch.event_handlers import OnProcessExit
        from launch_ros.actions import Node
        {extra_import}

        def _exit_fails_the_launch(event, context):
            # A federate that exits nonzero (a failed
            # reconcile, a startup refusal, the stop bound) fails this launch,
            # so `ros2 launch` exits 1 and a run check cannot miss it. Without
            # it the launch exits 0 whatever its processes returned.
            if event.returncode != 0:
                raise RuntimeError(
                    f"rcllf: federate {fed_name} exited {{event.returncode}}, the run failed")


        def generate_launch_description():
            system_json = {system_json_expr}
            exec_config = {exec_config_expr}
            {offsets_stmt}
            rti_host = os.environ.get("RTI_HOST", "localhost")
            rti_port = os.environ.get("RTI_PORT", "15045")
            federation_id = os.environ.get("FEDERATION_ID", "")

            args = ["-r", f"{{rti_host}}:{{rti_port}}"]
            if federation_id:
                args += ["-i", federation_id]
            args += {offsets_expr}
            # Reactor-c arguments. The generated default
            # ({list(launch_lf_args or [])!r} for --fast), then RCLLF_LF_ARGS
            # at launch time, e.g. "-f true -o 20 sec" (fast mode, logical
            # timeout); reactor-c takes the last -f, so the env var wins.
            args += {list(launch_lf_args or [])!r}
            args += shlex.split(os.environ.get("RCLLF_LF_ARGS", ""))

            federate = Node(
                package="{coord_pkg_name}",
                executable="{binary_name}",
                output="screen",
                arguments=args,
                # SIGTERM when ros2 launch dies, which it does
                # on a SIGTERM without stopping its processes. The pid is
                # this launch process's, evaluated here, not in the child.
                additional_env={{"SYSTEM_JSON": system_json, "ROS2_LF_EXEC_CONFIG": exec_config,
                                "RCLLF_EXIT_WITH_PARENT": str(os.getpid())}},
            )
            return LaunchDescription([
                federate,
                RegisterEventHandler(OnProcessExit(
                    target_action=federate, on_exit=_exit_fails_the_launch)),
            ])
    """)
    (launch_dir / f"lf_{lf_stem.lower()}.launch.py").write_text(launch_text, encoding="utf-8")
    _copy_timer_offsets_helper(launch_dir)


def _emit_coordinator_package(
    *,
    pkg_dir: Path,
    pkg_name: str,
    system_stem: str,
    federated_reactor_name: str,
    federate_names: list,
    federate_launch_stems: dict,
    federate_dep_info: dict,
    lf_file: Path,
    coordination: str,
) -> None:
    """Emit coordinator package: runs lfc on the federated .lf and builds all per-federate binaries.

    ``coordination`` is required and must be one of VALID_COORDINATION_MODES:
    with a default, a caller that forgot the mode got
    the centralized header for a decentralized build, the symptom.
    """
    import textwrap

    from colcon_lf.federation.yaml_schema import (
        COORDINATION_CENTRALIZED, COORDINATION_DECENTRALIZED, VALID_COORDINATION_MODES)

    if coordination not in VALID_COORDINATION_MODES:
        raise ValueError(
            f"coordinator package: unknown coordination {coordination!r} "
            f"(expected one of {', '.join(VALID_COORDINATION_MODES)})")
    # The launch header names the mode this build was generated for.
    if coordination == COORDINATION_DECENTRALIZED:
        rti_role = (
            "# is started for LF decentralized coordination: the federates talk peer\n"
            "        # to peer and advance their tags on STP offsets, the RTI coordinates\n"
            "        # startup and stop (generated with --coordination decentralized)."
        )
    else:
        assert coordination == COORDINATION_CENTRALIZED
        rti_role = (
            "# is the time authority for LF centralized coordination: it grants every\n"
            "        # cross-federate tag advance (generated with --coordination centralized)."
        )

    # Collect union of all deps across all federates
    all_packages: set[str] = set()
    for info in federate_dep_info.values():
        all_packages.update(info["all_dep_packages"])
    _hardcoded = {"rclcpp", "rclcpp_components", "ros2_lf_binding"}

    dep_find = "\n".join(
        f"find_package({p} REQUIRED)"
        for p in sorted(all_packages) if p not in _hardcoded
    )
    dep_include_dirs = "\n            ".join(
        f"${{{p}_INCLUDE_DIRS}}"
        for p in sorted(all_packages) if p not in _hardcoded
    )
    dep_libraries = "\n            ".join(
        f"${{{p}_LIBRARIES}}"
        for p in sorted(all_packages) if p not in _hardcoded
    )

    dep_xml = "\n".join(
        f"  <depend>{p}</depend>"
        for p in sorted(all_packages)
        if p not in _hardcoded
    )
    pkg_xml = (
        '<?xml version="1.0"?>\n'
        '<?xml-model href="http://download.ros.org/schema/package_format3.xsd"\n'
        '    schematypens="http://www.w3.org/2001/XMLSchema"?>\n'
        f'<package format="3">\n'
        f'  <name>{pkg_name}</name>\n'
        f'  <version>0.2.1</version>\n'
        f'  <description>Federation coordinator for {system_stem} — runs lfc and builds all federate binaries.</description>\n'
        f'  <maintainer email="harun.teper@cps.rwth-aachen.de">colcon-lf</maintainer>\n'
        f'  <license>Apache-2.0</license>\n'
        f'\n'
        f'  <buildtool_depend>ament_cmake</buildtool_depend>\n'
        f'  <depend>rclcpp</depend>\n'
        f'  <depend>rclcpp_components</depend>\n'
        f'  <depend>ros2_lf_binding</depend>\n'
        f'{dep_xml}\n'
        f'\n'
        f'  <export>\n'
        f'    <build_type>ament_cmake</build_type>\n'
        f'  </export>\n'
        f'</package>\n'
    )
    (pkg_dir / "package.xml").write_text(pkg_xml, encoding="utf-8")

    # ----- cmake-include dispatch file -----
    # The federated .lf's target CCpp { cmake-include: ... } propagates to each
    # per-federate .lf that lfc generates internally. We write ONE dispatch file
    # that branches on ${LF_MAIN_TARGET} (e.g. "federate__publisher_node") to
    # apply the right binding sources / includes / libraries to each federate.
    # Note: lfc owns the file `<binary>_extension.cmake` — that name is reserved.
    # We use a different name (`ros2_lf_bindings.cmake`) to avoid the collision.
    lf_include_dir = pkg_dir / "lf" / "include"
    lf_include_dir.mkdir(parents=True, exist_ok=True)

    dispatch_lines = [
        "# Auto-generated by colcon lf-generate --federate. DO NOT EDIT.",
        "# lfc applies this file (via cmake-include in the top-level federated .lf)",
        "# to every per-federate target. We dispatch on ${LF_MAIN_TARGET} to apply",
        "# the binding sources / includes / link libraries for each federate.",
        "",
    ]

    # Hardcoded packages we always need (not per-federate); avoid duplicates.
    _hardcoded_fed = {"rclcpp", "rclcpp_components", "ros2_lf_binding"}

    # Collect all unique find_package calls — these are safe to emit unconditionally.
    all_fed_deps: set[str] = set()
    for info in federate_dep_info.values():
        all_fed_deps.update(info.get("all_dep_packages", []))
    dispatch_lines.append("# Common dependency find_package calls")
    dispatch_lines.append("find_package(rclcpp REQUIRED)")
    dispatch_lines.append("find_package(rclcpp_components REQUIRED)")
    dispatch_lines.append("find_package(ros2_lf_binding REQUIRED)")
    for p in sorted(all_fed_deps):
        if p not in _hardcoded_fed:
            dispatch_lines.append(f"find_package({p} REQUIRED)")
    dispatch_lines.append("")
    dispatch_lines.append("# Enable C++ for the lfc target so .cpp binding sources compile.")
    dispatch_lines.append("enable_language(CXX)")
    dispatch_lines.append("set_target_properties(${LF_MAIN_TARGET} PROPERTIES")
    dispatch_lines.append("    LINKER_LANGUAGE CXX")
    dispatch_lines.append("    CXX_STANDARD 17")
    dispatch_lines.append(")")
    dispatch_lines.append("")

    # Per-federate branches
    for idx, fed_name in enumerate(federate_names):
        info = federate_dep_info.get(fed_name, {})
        staged_sources = info.get("staged_sources", [])
        sub_pkg_name = f"{pkg_name}_{fed_name}"
        sub_pkg_src_abs = str((lf_file.parent.parent.parent / sub_pkg_name).resolve())
        binary = f"federate__{fed_name}"
        # Absolute path to per-federate include dir (RID header lives here).
        fed_include_dir = str((pkg_dir / "lf" / fed_name / "include").resolve())
        # Drop hardcoded packages — those are find_package'd unconditionally above.
        fed_deps = sorted(p for p in info.get("all_dep_packages", []) if p not in _hardcoded_fed)

        nc_src_lines = "\n        ".join(
            f"{sub_pkg_src_abs}/{rel_path}"
            for _, _, rel_path, _ in staged_sources
        )
        nc_src_block = f"\n        {nc_src_lines}" if nc_src_lines else ""
        dep_incl_lines = "\n        ".join(f"${{{p}_INCLUDE_DIRS}}" for p in fed_deps)
        dep_libs_lines = "\n        ".join(f"${{{p}_LIBRARIES}}" for p in fed_deps)

        keyword = "if" if idx == 0 else "elseif"
        dispatch_lines.append(f'{keyword}(LF_MAIN_TARGET STREQUAL "{binary}")')
        dispatch_lines.append(f"    target_sources(${{LF_MAIN_TARGET}} PRIVATE")
        dispatch_lines.append(f"        {sub_pkg_src_abs}/src/ros2_lf_startup.cpp")
        dispatch_lines.append(f"        {sub_pkg_src_abs}/src/ros2_lf_reaction_ids_init.cpp")
        dispatch_lines.append(f"        {sub_pkg_src_abs}/src/node_factories.cpp")
        # The federate's build facts for its rcllf run_begin.
        dispatch_lines.append(f"        {sub_pkg_src_abs}/src/rcllf_trace_build_info.cpp{nc_src_block}")
        # The rcl-level publication gate lives in the executable.
        dispatch_lines.append("        ${ros2_lf_binding_DIR}/../src/publication_gate.cpp")
        # The rclcpp clock gate lives in the executable too.
        dispatch_lines.append("        ${ros2_lf_binding_DIR}/../src/clock_gate.cpp")
        # So does the rcl_action send and take gate.
        dispatch_lines.append("        ${ros2_lf_binding_DIR}/../src/action_gate.cpp")
        dispatch_lines.append(f"    )")
        dispatch_lines.append(f"    target_include_directories(${{LF_MAIN_TARGET}} PRIVATE")
        dispatch_lines.append(f"        {fed_include_dir}")
        dispatch_lines.append(f"    )")
        dispatch_lines.append(f"    target_include_directories(${{LF_MAIN_TARGET}} SYSTEM PRIVATE")
        dispatch_lines.append(f"        ${{rclcpp_INCLUDE_DIRS}}")
        dispatch_lines.append(f"        ${{rclcpp_components_INCLUDE_DIRS}}")
        dispatch_lines.append(f"        ${{ros2_lf_binding_INCLUDE_DIRS}}")
        if dep_incl_lines:
            dispatch_lines.append(f"        {dep_incl_lines}")
        dispatch_lines.append(f"    )")
        # ros2_lf_startup.cpp runs the peer check in the wrapper.
        dispatch_lines.append("    target_link_options(${LF_MAIN_TARGET} PRIVATE")
        dispatch_lines.append('        "LINKER:--wrap=lf_synchronize_with_other_federates"')
        dispatch_lines.append('        "LINKER:--wrap=lf_terminate_execution"')
        dispatch_lines.append("    )")
        dispatch_lines.append(f"    target_link_libraries(${{LF_MAIN_TARGET}} PRIVATE")
        dispatch_lines.append(f"        ${{rclcpp_LIBRARIES}}")
        dispatch_lines.append(f"        ${{rclcpp_components_LIBRARIES}}")
        dispatch_lines.append(f"        ${{ros2_lf_binding_LIBRARIES}}")
        if dep_libs_lines:
            dispatch_lines.append(f"        {dep_libs_lines}")
        dispatch_lines.append(f"    )")

    if federate_names:
        dispatch_lines.append("endif()")

    dispatch_file = lf_include_dir / "ros2_lf_bindings.cmake"
    dispatch_file.write_text("\n".join(dispatch_lines) + "\n", encoding="utf-8")

    # Coordinator CMakeLists.txt — small: invoke lfc (full compile), install the binaries.
    install_lines = "\n".join(
        f'install(PROGRAMS "${{LF_GEN_DIR}}/fed-gen/{federated_reactor_name}/bin/federate__{name}"\n'
        f'    DESTINATION lib/${{PROJECT_NAME}}\n)'
        for name in federate_names
    )

    from colcon_lf.generation.lfc_runtime import cmake_runtime_check, patch_checker
    # The emitted CMake re-checks the lfc runtime at configure time.
    lfc_runtime_check = textwrap.indent(
        cmake_runtime_check(patch_checker(pkg_dir)), " " * 8).lstrip()
    cmake_text = textwrap.dedent(f"""\
        cmake_minimum_required(VERSION 3.19)
        project({pkg_name})

        find_package(ament_cmake REQUIRED)
        # find_package each dep here too so they propagate via ament_export_dependencies
        # (the per-federate extension.cmake files also call find_package, but we need
        # the runtime ROS2 env to be set up by ament when the binaries run).
        find_package(rclcpp REQUIRED)
        find_package(rclcpp_components REQUIRED)
        find_package(ros2_lf_binding REQUIRED)
        {dep_find}

        # ---------------------------------------------------------------------------
        # Run lfc on the top-level federated .lf with full compile.
        # lfc decomposes the federated reactor into per-federate sources, applies our
        # *_extension.cmake files (one per federate) which add binding sources, then
        # builds each federate as an isolated standalone CMake project.
        # ---------------------------------------------------------------------------
        set(LFC_BIN "$ENV{{LFC}}")
        if("${{LFC_BIN}}" STREQUAL "")  # a string test: LFC=OFF names a program
            set(LFC_BIN "/opt/lfc/bin/lfc")
        endif()
        {lfc_runtime_check}

        # Stage lf/ into the build dir so lfc resolves imports relative to the top-level file.
        # lfc writes fed-gen/ relative to its WORKING_DIRECTORY.
        set(LF_GEN_DIR "${{CMAKE_CURRENT_BINARY_DIR}}/lf-src")
        execute_process(COMMAND ${{CMAKE_COMMAND}} -E make_directory ${{LF_GEN_DIR}})
        execute_process(
            COMMAND ${{CMAKE_COMMAND}} -E copy_directory
                "${{CMAKE_CURRENT_SOURCE_DIR}}/lf"
                "${{LF_GEN_DIR}}"
        )

        set(LF_SRC_STAGED "${{LF_GEN_DIR}}/{federated_reactor_name}.lf")
        # LFC_BIN is the file the runtime check judged, quoted: an unquoted
        # expansion splits a path at a semicolon and runs another program.
        # Full compile (no --no-compile): lfc builds each federate as a standalone
        # CMake project. Our cmake-include dispatch file (lf/include/ros2_lf_bindings.cmake)
        # is applied to each federate via the federated reactor's target options.
        #
        # lfc's sub-cmake invocations need CMAKE_PREFIX_PATH set so find_package(rclcpp etc.)
        # resolves. CMAKE_PREFIX_PATH is a cmake variable (a ;-separated list at this scope)
        # — convert it to ;-separated for env propagation. Also include AMENT_PREFIX_PATH
        # (colon-separated) as a fallback for ROS2 packages.
        string(REPLACE ";" ":" _LF_CMAKE_PREFIX_PATH "${{CMAKE_PREFIX_PATH}}")
        set(_LF_AMENT_PATH "$ENV{{AMENT_PREFIX_PATH}}")
        if(_LF_AMENT_PATH)
            set(_LF_FULL_PREFIX "${{_LF_CMAKE_PREFIX_PATH}}:${{_LF_AMENT_PATH}}")
        else()
            set(_LF_FULL_PREFIX "${{_LF_CMAKE_PREFIX_PATH}}")
        endif()
        message(STATUS "[lf] CMAKE_PREFIX_PATH for lfc: ${{_LF_FULL_PREFIX}}")
        execute_process(
            COMMAND ${{CMAKE_COMMAND}} -E env
                "CMAKE_PREFIX_PATH=${{_LF_FULL_PREFIX}}"
                "AMENT_PREFIX_PATH=${{_LF_FULL_PREFIX}}"
                "${{LFC_BIN}}" ${{LF_SRC_STAGED}}
            WORKING_DIRECTORY ${{LF_GEN_DIR}}
            RESULT_VARIABLE LFC_RESULT
            OUTPUT_VARIABLE LFC_OUTPUT
            ERROR_VARIABLE LFC_OUTPUT
        )
        if(NOT LFC_RESULT EQUAL 0)
            message(FATAL_ERROR "lfc failed:\\n${{LFC_OUTPUT}}")
        endif()

        # Install the per-federate binaries lfc produced.
        {install_lines}

        install(DIRECTORY launch/
            DESTINATION share/${{PROJECT_NAME}}/launch
        )
        install(DIRECTORY lf/
            DESTINATION share/${{PROJECT_NAME}}/lf
        )

        ament_package()
    """)
    (pkg_dir / "CMakeLists.txt").write_text(cmake_text, encoding="utf-8")

    # Orchestrator launch file
    launch_dir = pkg_dir / "launch"
    launch_dir.mkdir(parents=True, exist_ok=True)

    fed_node_launches = "\n".join(
        f"        IncludeLaunchDescription(\n"
        f"            PythonLaunchDescriptionSource([\n"
        f"                FindPackageShare('{pkg_name}_{f}'),\n"
        f"                '/launch/lf_{federate_launch_stems[f].lower()}.launch.py'\n"
        f"            ])\n"
        f"        ),"
        for f in federate_names
    )

    launch_text = textwrap.dedent(f"""\
        # Auto-generated by colcon lf-generate --federate. DO NOT EDIT.
        # Orchestrator: starts RTI daemon, then launches each federate. The RTI
        {rti_role}
        # The RTI runs under rti_guard.py: a Ctrl-C stops the
        # federates through their LF stop request and the RTI then ends with
        # code 0 instead of exiting 2 on the SIGINT.
        import os
        import sys
        from launch import LaunchDescription
        from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
        from launch.event_handlers import OnProcessExit
        from launch.launch_description_sources import PythonLaunchDescriptionSource
        from launch_ros.substitutions import FindPackageShare


        def _rti_exit_fails_the_launch(event, context):
            # The guard exits nonzero when the RTI lost a
            # federate (4) or failed; the launch fails with it. Each included
            # federate launch fails on its own federate's exit the same way.
            if event.returncode != 0:
                raise RuntimeError(f"rcllf: the RTI exited {{event.returncode}}, the run failed")


        def generate_launch_description():
            rti_host = os.environ.get("RTI_HOST", "")
            rti_port = os.environ.get("RTI_PORT", "15045")

            actions = []
            if not rti_host:
                guard = os.path.join(os.path.dirname(os.path.realpath(__file__)), "rti_guard.py")
                rti = ExecuteProcess(
                    cmd=[sys.executable, guard, "RTI", "-n", "{len(federate_names)}", "-p", rti_port],
                    name="RTI",
                    output="screen",
                    # Room for the federates' LF shutdown before SIGTERM.
                    sigterm_timeout="10",
                    # The guard dies with this launch process.
                    additional_env={{"RCLLF_EXIT_WITH_PARENT": str(os.getpid())}},
                )
                actions.append(rti)
                actions.append(RegisterEventHandler(OnProcessExit(
                    target_action=rti, on_exit=_rti_exit_fails_the_launch)))

            actions += [
{fed_node_launches}
            ]
            return LaunchDescription(actions)
    """)
    (launch_dir / f"lf_{system_stem.lower()}_federated.launch.py").write_text(
        launch_text, encoding="utf-8"
    )
    import shutil
    from colcon_lf.federation import rti_guard
    shutil.copyfile(rti_guard.__file__, launch_dir / "rti_guard.py")
