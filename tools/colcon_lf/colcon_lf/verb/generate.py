# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Colcon verb: ``colcon lf-generate`` — generate LF code from system.json.

Usage::

    # Generate from a specific system.json
    colcon lf-generate --system-json lf-analysis/pubsub_example/bringup/system.json

    # Generate from every analysis of one package (all launch stems)
    colcon lf-generate --package pubsub_example

    # Generate from all system.json files in the workspace analysis output
    colcon lf-generate

    # Custom output directory
    colcon lf-generate --system-json path/to/system.json --output-dir /tmp/lf
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

from colcon_core.plugin_system import satisfies_version
from colcon_core.verb import VerbExtensionPoint

from colcon_lf.comm_analysis.endpoints import AmbiguousEndpointError, endpoint_key_map
from colcon_lf.verb.workspace import resolve_workspace as _resolve_workspace
from colcon_lf.verb.generate_staging import (  # noqa: F401
    _HEADERLESS_FACTORY_INCLUDES,
    SourceStagingError,
    _stage_node_source_or_fail,
    _staged_define_lines,
    _staged_node_dest,
    _factory_entries,
    COMPONENT_INSTANCES_KEY,
    CROSS_FEDERATE_TOPICS_KEY,
    _endpoints_before_tag0,
    cross_federate_topics,
    _report_lifecycle_component_reroute,
    build_component_instances,
    _stage_component_instances,
    _STAGED_MAIN_PRAGMA,
)
from colcon_lf.verb.generate_config import (  # noqa: F401
    _load_exec_config,
    DEFAULT_AFTER_DELAY,
    _resolve_after_delay,
    _resolve_auto_transition,
    _resolve_ingress_capacity,
    output_deadlines_of,
    _resolve_reaction_order,
    _resolve_runtime_offsets,
    _timer_offsets_launch,
    _copy_timer_offsets_helper,
    _warn_on_lifecycle_opt_out,
    _check_hazard_gate,
    _check_tf2_external_ingress,
    _check_external_topics,
    _check_external_take_mode,
    _declare_external_topics,
)
from colcon_lf.verb.generate_lfc import (  # noqa: F401
    _write_correspondence_json,
    _emit_lfc_artifacts,
    _emit_trace_manifest,
    _emit_lfc_package,
)
from colcon_lf.verb.generate_federated import (  # noqa: F401
    _boundary_port_name,
    _generate_federated,
    FEDERATED_RESOLVED_MODEL,
    _xcorr_link_after_ns,
    _federated_link_facts,
    _stage_federated_resolved_model,
    _emit_federated_trace_manifest,
    _emit_federate_launch_package,
    _emit_coordinator_package,
)


class GenerateVerb(VerbExtensionPoint):
    """Generate Lingua Franca code from extracted ROS2 system models."""

    def __init__(self):  # noqa: D107
        super().__init__()
        satisfies_version(
            VerbExtensionPoint.EXTENSION_POINT_VERSION, "^1.0"
        )

    def add_arguments(self, *, parser):  # noqa: D102
        from colcon_lf.verb.configure import add_package_argument

        add_package_argument(parser)
        parser.add_argument(
            "--output-dir",
            default=None,
            help=(
                "Output directory for generated .lf files. "
                "Default: lf/ subdirectory next to system.json."
            ),
        )
        parser.add_argument(
            "--workspace",
            default=None,
            help="Colcon workspace root (default: auto-detect).",
        )
        parser.add_argument(
            "--after-delay",
            default=None,
            help=(
                "Default 'after' delay (declared logical-time offset, LET-style) "
                "for inter-node topic connections, e.g. '5 msec'. Overrides "
                "execution.yaml's defaults.after_delay; a per-link after_delay_ns "
                "in system.json still wins. Default: '0' (see the execution-config "
                "docs for what d = 0 means per edge kind)."
            ),
        )
        parser.add_argument(
            "--launch",
            action="store_true",
            default=True,
            dest="launch",
            help="Generate LF launch files (default: on).",
        )
        parser.add_argument(
            "--no-launch",
            action="store_false",
            dest="launch",
            help="Skip launch file and wrapper generation.",
        )
        parser.add_argument(
            "--federate",
            default=None,
            metavar="{per-process,per-node,<path>.yaml}",
            help=(
                "Generate a federated artifact instead of single-process. "
                "Modes: 'per-process' (one federate per launch process_group), "
                "'per-node' (one federate per ROS2 node), "
                "or a path to a federation.yaml file for explicit partition. "
                "Coordination mode defaults to centralized (RTI-mediated, never "
                "tardy); see --coordination for LF's decentralized mode."
            ),
        )
        parser.add_argument(
            "--coordination",
            default=None,
            choices=["centralized", "decentralized"],
            help=(
                "Coordination mode for --federate output. 'centralized' (default): "
                "the RTI mediates every cross-federate tag advance, never tardy. "
                "'decentralized': peer-to-peer, STP-offset based, tardy messages "
                "are possible (LF regime 3, docs/design/time-and-coordination.md). "
                "Only meaningful with --federate. When omitted, a custom "
                "federation.yaml's own 'coordination:' key is used if present, "
                "else centralized."
            ),
        )
        parser.add_argument(
            "--emit-federation-template",
            action="store_true",
            default=False,
            help=(
                "Write a starter federation.yaml next to each system.json "
                "(one federate per node by default). Does not generate code. "
                "Refuses to overwrite an existing file unless --force is also given."
            ),
        )
        parser.add_argument(
            "--force",
            action="store_true",
            default=False,
            help="Allow --emit-federation-template to overwrite an existing federation.yaml.",
        )
        parser.add_argument(
            "--target-lfc",
            action="store_true",
            default=False,
            help=(
                "Deprecated no-op, accepted for one release: "
                "lf-generate always emits the lfc-compilable .lf and the "
                "lf_generated_<name> colcon package."
            ),
        )
        parser.add_argument(
            "--exec-config",
            default=None,
            metavar="<path>",
            help=(
                "Path to an execution.yaml (sparse execution-policy config). "
                "Default: the analysis dir's config/execution.yaml when "
                "present; absent = built-in defaults (today's behavior, zero "
                "migration burden). Malformed file is a hard error, never a "
                "silent fall-through."
            ),
        )
        parser.add_argument(
            "--fast",
            action="store_true",
            default=False,
            help=(
                "Fast mode: the generated launch files start the "
                "program with the reactor-c argument '-f true', so logical time "
                "advances as fast as the reactions allow instead of waiting for "
                "physical time. Outputs stay those of the real-time run; see "
                "docs/features/fast-mode.md. (Not the 'fast' target property: "
                "lfc refuses it in programs with physical actions, which every "
                "rcllf program has.)"
            ),
        )
        parser.add_argument(
            "--timeout",
            default=None,
            metavar="<LF time>",
            help=(
                "Emit 'timeout: <LF time>' (e.g. '20 sec'): the generated program "
                "ends at that logical time. Without it a keepalive program runs "
                "until it is stopped. RCLLF_LF_ARGS='-f true -o 20 sec' at launch "
                "sets both without regeneration."
            ),
        )
        parser.add_argument(
            "--params-file",
            action="append",
            default=[],
            metavar="<path>",
            help=(
                "A ROS2 parameter YAML file to apply at generate time, "
                "postdating analysis — repeatable; later files "
                "take precedence, standing for --ros-args --params-file "
                "appended at run time. Feeds the resolved-model report and "
                "its RCLLF-R001/R002/R003 fail-closed gate."
            ),
        )

    def main(self, *, context) -> int:  # noqa: D102
        args = context.args

        if getattr(args, "target_lfc", False):
            print(
                "Note: --target-lfc is deprecated and has no effect: the lfc "
                "path is the only generation path. It will be "
                "removed in the next release.",
                file=sys.stderr,
            )

        # Validate the run-mode options once, before any output.
        fast = bool(getattr(args, "fast", False))
        timeout = getattr(args, "timeout", None)
        try:
            from colcon_lf.generation.lf_generator import run_mode_target_options
            run_mode_target_options(fast=fast, timeout=timeout)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 1

        if getattr(args, "coordination", None) and not args.federate:
            print(
                "Error: --coordination requires --federate (coordination mode "
                "only applies to federated output).",
                file=sys.stderr,
            )
            return 1

        from colcon_lf.verb.configure import (
            package_scope_error,
            report_package_scope,
        )

        system_jsons = _find_system_jsons(
            args.system_json, args.workspace, args.package
        )
        if not system_jsons:
            if args.package is not None:
                print(
                    package_scope_error(
                        args.package, _resolve_workspace(args.workspace)
                    ),
                    file=sys.stderr,
                )
            else:
                print("Error: No system.json files found.", file=sys.stderr)
            return 1

        report_package_scope(args.package, system_jsons)

        # Template-only mode — no code generation
        if args.emit_federation_template:
            print(f"==> Emitting federation templates for {len(system_jsons)} system(s)\n")
            failures = 0
            for sj in system_jsons:
                print(f"--- {sj} ---")
                try:
                    from colcon_lf.output.serializer import deserialize_system_graph
                    graph = deserialize_system_graph(sj.read_text(encoding="utf-8"))
                    from colcon_lf.federation.template import emit_federation_template
                    rc = emit_federation_template(
                        graph=graph,
                        system_json=sj,
                        force=args.force,
                    )
                except Exception as exc:
                    print(f"  Error: {exc}", file=sys.stderr)
                    rc = 1
                if rc != 0:
                    failures += 1
            if failures:
                print(f"\n==> {failures}/{len(system_jsons)} template(s) failed", file=sys.stderr)
                return 1
            print(f"\n==> All {len(system_jsons)} template(s) written successfully")
            return 0

        workspace = _resolve_workspace(args.workspace)

        # Every generated program compiles against the reactor-c
        # inside lfc's jar. Refuse an unpatched runtime here, before a program
        # whose every run would end "read-back invalid" is generated.
        from colcon_lf.generation.lfc_runtime import check_lfc_runtime, lfc_runtime_error
        runtime = check_lfc_runtime(workspace)
        if runtime["status"] == "failed":
            print(lfc_runtime_error(runtime), file=sys.stderr)
            return 1
        if runtime["status"] == "skipped":
            print(f"Note: lfc runtime not checked: {runtime['reason']}", file=sys.stderr)

        print(f"==> Found {len(system_jsons)} system(s) to generate\n")

        failures = 0
        for sj in system_jsons:
            rc = _generate_recorded(
                system_json=sj,
                output_dir=args.output_dir,
                after_delay=args.after_delay,
                generate_launch=args.launch,
                target_lfc=True,
                federate=args.federate,
                exec_config_arg=args.exec_config,
                params_files=args.params_file,
                workspace=workspace,
                coordination=args.coordination,
                fast=fast,
                timeout=timeout,
            )
            if rc != 0:
                failures += 1

        if failures:
            print(
                f"\n==> {failures}/{len(system_jsons)} system(s) failed",
                file=sys.stderr,
            )
            return 1

        print(f"\n==> All {len(system_jsons)} system(s) generated successfully")
        return 0


GENERATE_STATUS_FILE = "generate_status.json"


class _Tee:
    """Write to the real stream and keep a copy of the text."""

    def __init__(self, stream, sink: list[str]):
        self._stream = stream
        self._sink = sink

    def write(self, text):
        self._sink.append(text)
        return self._stream.write(text)

    def flush(self):
        self._stream.flush()

    def __getattr__(self, name):
        return getattr(self._stream, name)


def _generate_recorded(**kwargs) -> int:
    """Run :func:`_generate_one` and record its outcome next to system.json.

    Writes ``generate_status.json`` (``generated``, ``refused`` with the
    ``RCLLF-H...`` hazard code from the output, or ``failed``) so that
    ``colcon lf`` and ``ros2 lf list`` can report each system.
    """
    import re

    system_json = kwargs["system_json"]
    seen: list[str] = []
    out, err = sys.stdout, sys.stderr
    sys.stdout, sys.stderr = _Tee(out, seen), _Tee(err, seen)
    try:
        rc = _generate_one(**kwargs)
    finally:
        sys.stdout, sys.stderr = out, err
    status = {"status": "generated"}
    if rc != 0:
        text = "".join(seen)
        code = re.search(r"RCLLF-H\d+", text)
        errors = [ln.strip() for ln in text.splitlines()
                  if "rror" in ln or (code and code.group(0) in ln)]
        if code:  # the line that names the hazard is the reason
            errors = [ln for ln in errors if code.group(0) in ln] or errors
        status = {
            "status": "refused" if code else "failed",
            "code": code.group(0) if code else None,
            "reason": (errors[-1] if errors else "")[:300],
        }
    try:
        (Path(system_json).parent / GENERATE_STATUS_FILE).write_text(
            json.dumps(status) + "\n", encoding="utf-8")
    except OSError:
        pass
    return rc


def _generate_one(
    *,
    system_json: Path,
    output_dir: str | None,
    after_delay: str | None,
    generate_launch: bool = True,
    target_lfc: bool = True,  # deprecated no-op, lfc is the only path
    federate: str | None = None,
    exec_config_arg: str | None = None,
    params_files: list[str] | None = None,
    workspace: Path | None = None,
    coordination: str | None = None,
    fast: bool = False,
    timeout: str | None = None,
) -> int:
    """Generate LF code from one system.json. Returns 0 on success."""
    print(f"--- {system_json} ---")

    try:
        with open(system_json) as f:
            raw = f.read()

        from colcon_lf.output.serializer import deserialize_system_graph

        raw_data = json.loads(raw)
        graph = deserialize_system_graph(raw)
    except Exception as exc:
        print(f"  Error loading: {exc}", file=sys.stderr)
        return 1

    n_nodes = len(graph.nodes)
    n_topics = len(graph.communication.topics)
    print(f"  {n_nodes} nodes, {n_topics} topics")

    # An older system.json (before endpoints carried the node key) whose endpoint names several node instances is refused
    # before anything is staged.
    try:
        endpoint_key_map(graph)
    except AmbiguousEndpointError as exc:
        print(f"  Error: {exc}", file=sys.stderr)
        return 1

    _report_lifecycle_component_reroute(graph)

    # --- Hazard-detection gate (schema v3 + diagnostics required) ---
    # A v2-or-older
    # system.json, or one missing the `diagnostics` field entirely, predates
    # hazard detection and must not be silently treated as "no hazards
    # found" (fail-open). Missing field != empty list, so this checks the
    # *raw* parsed JSON, not the deserialized graph (whose `diagnostics`
    # field always exists, defaulted to `[]`, once loaded as a dataclass).
    schema_version = raw_data.get("schema_version")
    has_diagnostics_field = "diagnostics" in raw_data
    if schema_version is None or schema_version < 3 or not has_diagnostics_field:
        print(
            "  Error: analysis predates hazard detection; re-run "
            "'colcon lf-analyze' "
            f"(schema_version={schema_version!r}, "
            f"diagnostics field present={has_diagnostics_field}).",
            file=sys.stderr,
        )
        return 1

    try:
        rc = _check_hazard_gate(graph=graph, system_json=system_json, exec_config_arg=exec_config_arg)
    except Exception as exc:
        print(f"  Error checking hazard diagnostics: {exc}", file=sys.stderr)
        return 1
    if rc != 0:
        return rc

    # --- External topics: every subscribed topic without an
    # in-system publisher must be declared in execution.yaml's
    # external_topics, else its callback would never be dispatched.
    try:
        rc, external_topics, external_anchors = _check_external_topics(
            graph=graph, system_json=system_json, exec_config_arg=exec_config_arg,
        )
    except Exception as exc:
        print(f"  Error checking external topics: {exc}", file=sys.stderr)
        return 1
    if rc != 0:
        return rc
    # A stamp-anchored topic inserts events at an absolute tag,
    # which fast mode would run past before the message exists.
    stamped = sorted(t for t, a in external_anchors.items() if a.get("anchor") == "stamp")
    if fast and stamped:
        print(
            f"  Error: --fast with 'anchor: stamp' external topic(s) {stamped}: fast mode "
            f"advances logical time without waiting for physical time, so a tag computed "
            f"from header.stamp would already be in the past when the message arrives "
            f"and every message would be refused. Run this system without --fast, or "
            f"anchor the topic(s) at arrival.", file=sys.stderr,
        )
        return 1

    # --- Resolve execution-policy config, stage exec_config.json ---
    try:
        exec_config_json_path = _resolve_and_stage_exec_config(
            system_json=system_json,
            graph=graph,
            exec_config_arg=exec_config_arg,
        )
    except Exception as exc:
        print(f"  Error resolving execution config: {exc}", file=sys.stderr)
        return 1

    # --- Resolved model: resolve, stage resolved_model.json,
    # fail-closed gate RCLLF-R001/R002. Right after exec-config resolution
    # (needs the parsed ExecConfig for the P3 timer-period override and
    # acknowledged_hazards), before any LF is emitted.
    try:
        (resolved_model, timer_period_overrides, timer_offset_overrides,
         ack_hazards) = _resolve_and_stage_resolved_model(
            system_json=system_json,
            graph=graph,
            exec_config_arg=exec_config_arg,
            params_files=params_files,
            workspace=workspace,
            after_delay=after_delay,
        )
    except Exception as exc:
        print(f"  Error resolving the resolved model: {exc}", file=sys.stderr)
        return 1

    rc = _check_resolved_model_gate(resolved_model, ack_hazards)
    if rc != 0:
        return rc
    # Timer start offsets go onto the graph's TimerInfo, so every
    # later emission path (single program and federates) reads the same value.
    from colcon_lf.generation.lf_generator import apply_timer_offset_overrides
    graph = apply_timer_offset_overrides(graph, timer_offset_overrides)
    from colcon_lf.generation.lf_generator import apply_sync_queue_params
    graph = apply_sync_queue_params(graph, resolved_model)
    from colcon_lf.generation.binding_header_emitter import collect_foreign_executor_acks
    executor_acks = collect_foreign_executor_acks(resolved_model, ack_hazards, graph)
    from colcon_lf.generation.binding_header_emitter import collect_tf2_configs
    tf2_configs = collect_tf2_configs(resolved_model, graph)

    # --- Resolve the effective after-delay (flag > execution.yaml > default) ---
    try:
        after_delay = _resolve_after_delay(
            after_delay_flag=after_delay,
            system_json=system_json,
            graph=graph,
            exec_config_arg=exec_config_arg,
        )
    except Exception as exc:
        print(f"  Error resolving after-delay: {exc}", file=sys.stderr)
        return 1

    # --- Resolve the per-node lifecycle auto-transition flag ---
    auto_transition = _resolve_auto_transition(
        system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
    )
    # --- Resolve the per-node ingress STORED capacity ---
    ingress_capacity = _resolve_ingress_capacity(
        system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
    )
    # --- Resolve the per-node reaction order at one tag ---
    reaction_order = _resolve_reaction_order(
        system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
    )
    # --- Timers whose offset is set at program start ---
    runtime_offsets = _resolve_runtime_offsets(
        system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
    )

    # Federated mode: resolve partition then generate N+1 packages
    if federate:
        try:
            from colcon_lf.federation.partition import resolve_partition
            fmap = resolve_partition(federate, graph, system_json)
        except Exception as exc:
            print(f"  Error resolving federation partition: {exc}", file=sys.stderr)
            return 1
        # Coordination precedence: --coordination flag > federation YAML's own
        # 'coordination:' key (only the custom-YAML mode can set that) > centralized.
        effective_coordination = coordination or fmap.coordination
        fmap.coordination = effective_coordination
        n_fed = len(fmap.federate_names)
        print(
            f"  Federation: {n_fed} federates [{', '.join(fmap.federate_names)}] "
            f"(coordination: {effective_coordination})"
        )
        cross = sum(
            1 for n1, f1 in fmap.node_to_federate.items()
            for n2, f2 in fmap.node_to_federate.items()
            if f1 != f2
        )
        try:
            from colcon_lf.exec_config.resolve import resolve_corr_bounds

            # The federation is admitted and sized as one system,
            # from the same bounds and timer periods as the unfederated path.
            from colcon_lf.exec_config.connections import link_delays

            fed_exec_config = _load_exec_config(
                system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
            )
            fed_corr_bounds = resolve_corr_bounds(fed_exec_config, graph)
            fed_link_delays = link_delays(fed_exec_config)
            rc = _generate_federated(
                system_json=system_json,
                graph=graph,
                fmap=fmap,
                corr_bounds=fed_corr_bounds,
                timer_period_overrides=timer_period_overrides,
                after_delay=after_delay,
                generate_launch=generate_launch,
                exec_config_json_path=exec_config_json_path,
                auto_transition=auto_transition,
                foreign_executor_acks=executor_acks,
                tf2_configs=tf2_configs,
                external_topics=external_topics,
                external_anchors=external_anchors,
                ingress_capacity=ingress_capacity,
                link_delays=fed_link_delays,
                reaction_order=reaction_order,
                runtime_offsets=runtime_offsets,
                output_deadlines=output_deadlines_of(fed_exec_config),
                fast=fast,
                timeout=timeout,
            )
            if rc == 0:
                from colcon_lf.generation.lf_generator import generate_lf_system
                from colcon_lf.generation.lf_naming import (
                    generated_lfc_package_name, generated_package_stem,
                )

                # The name needs the whole system, built with the same timer
                # periods: without them a timer whose period comes from
                # execution.yaml has none and is refused. It is
                # a federated pass (every edge refused as "federated"): as one
                # process every edge would be local, and a cross-federate
                # 'join: deferred' would fail the local-edge check after
                # the federation was already written.
                name = generated_package_stem(generate_lf_system(
                    graph, after_delay=after_delay, corr_bounds=fed_corr_bounds,
                    timer_period_overrides=timer_period_overrides, federated=True,
                ).name)
                source_package = system_json.parent.parent.name
                fed_pkg_name = (
                    f"{generated_lfc_package_name(source_package, name)}_federated"
                )
                record_generated_packages(
                    system_json, fed_pkg_name, federated=True,
                )
            return rc
        except Exception as exc:
            import traceback
            traceback.print_exc()
            print(f"  Error generating federated artifacts: {exc}", file=sys.stderr)
            return 1

    # Generate .lf files
    try:
        from colcon_lf.exec_config.resolve import resolve_corr_bounds
        from colcon_lf.generation.lf_generator import generate_lf_system
        from colcon_lf.generation.lf_emitter import emit_lf_system

        # Declared burst bounds, take timeouts, input periods and
        # the worker lag bound size (or refuse) every correspondence edge.
        from colcon_lf.exec_config.connections import link_delays

        exec_config = _load_exec_config(
            system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
        )
        corr_bounds = resolve_corr_bounds(exec_config, graph)
        lf_system = generate_lf_system(
            graph,
            after_delay=after_delay,
            target_lfc=True,
            timer_period_overrides=timer_period_overrides,
            external_topics=external_topics,
            corr_bounds=corr_bounds,
            ingress_capacity=ingress_capacity,
            # Per-connection delays from execution.yaml's connections:.
            link_delays=link_delays(exec_config),
            reaction_order=reaction_order,
            runtime_offsets=runtime_offsets,
            # Per-publisher actuation lateness bounds.
            output_deadlines=output_deadlines_of(exec_config),
        )
        # Logical timeout of the one program (fast mode is a
        # launch argument, see run_mode_launch_args).
        from colcon_lf.generation.lf_generator import (
            run_mode_launch_args,
            run_mode_target_options,
        )
        lf_system.target_options.update(run_mode_target_options(fast=fast, timeout=timeout))
        lf_text = emit_lf_system(lf_system)
    except Exception as exc:
        print(f"  Error generating LF: {exc}", file=sys.stderr)
        return 1

    # RCLLF-H001 again, now per edge status.
    from colcon_lf.features.modules.best_effort_input import CODE_H001, h001_by_edge_status

    for severity, message in h001_by_edge_status(graph.diagnostics, lf_system.corr_edges,
                                                 graph=graph):
        print(f"    ! [{severity.value.upper()}] {CODE_H001} {message}", file=sys.stderr)

    if output_dir is not None:
        out_dir = Path(output_dir)
    else:
        out_dir = system_json.parent / "lf"

    out_dir.mkdir(parents=True, exist_ok=True)
    out_file = out_dir / f"{lf_system.name}.lf"
    out_file.write_text(lf_text, encoding="utf-8")
    print(f"  -> {out_file}")

    # Emit the reaction-ID header and the lf_generated_<package>_<name> package
    # (package-qualified so two source packages sharing a launch
    # stem, e.g. pubsub_example and service_example both analyzing
    # bringup.launch.py, never collide on the same generated package name).
    try:
        pkg_name = _emit_lfc_artifacts(
            system_json=system_json,
            out_dir=out_dir,
            lf_system=lf_system,
            graph=graph,
            auto_transition=auto_transition,
            foreign_executor_acks=executor_acks,
            tf2_configs=tf2_configs,
            external_topics=external_topics,
            external_anchors=external_anchors,
            timer_period_overrides=timer_period_overrides,
            launch_lf_args=run_mode_launch_args(fast=fast),
        )
    except Exception as exc:
        print(f"  Error generating lfc artifacts: {exc}", file=sys.stderr)
        return 1

    record_generated_packages(system_json, pkg_name)
    return 0


GENERATED_MARKER = "lfc_packages.txt"


def record_generated_packages(system_json: Path, base: str, *, federated: bool = False) -> None:
    """Record which lf_generated_* packages the last lf-generate wrote for a system.

    ``colcon lf-build`` reads this file next to ``system.json``. One line:
    ``<base> single`` or ``<base> federated`` (the federated coordinator; its
    per-federate packages are ``<base>_<federate>``). Overwritten on every
    generate, so a switch between single-process and federated builds only
    what was generated last.
    """
    marker = system_json.parent / GENERATED_MARKER
    marker.write_text(f"{base} {'federated' if federated else 'single'}\n", encoding="utf-8")


def _resolve_and_stage_exec_config(
    *,
    system_json: Path,
    graph,
    exec_config_arg: str | None,
) -> Path | None:
    """Resolve the execution-policy config and stage exec_config.json.

    Default (no --exec-config): the analysis dir's ``config/execution.yaml``
    when present; absent = built-in defaults (today's behavior, zero
    migration burden). Malformed file is a hard error (raises), never a
    silent fall-through (frozen contract, 00_design.md section 2.4 item 4).

    Stages ``exec_config.json`` next to *system_json* and returns its path,
    or None if execution config is not applicable (should not happen; a
    built-in-defaults ExecConfig is always resolvable).
    """
    from colcon_lf.exec_config.resolve import print_warnings, resolve

    config = _load_exec_config(
        system_json=system_json, graph=graph, exec_config_arg=exec_config_arg
    )

    resolved = resolve(config, graph)
    print_warnings(resolved.warnings)

    exec_config_json_path = system_json.parent / "exec_config.json"
    exec_config_json_path.write_text(
        json.dumps(resolved.to_json_dict(), indent=2), encoding="utf-8"
    )
    print(f"  -> {exec_config_json_path}")
    return exec_config_json_path


def _resolve_and_stage_resolved_model(
    *,
    system_json: Path,
    graph,
    exec_config_arg: str | None,
    params_files: list[str] | None,
    workspace: Path | None,
    after_delay: str | None = None,
):
    """Build the resolved model (T3), write ``resolved_model.json``,
    and derive the per-node timer-period overrides for the generator.

    Returns ``(ResolvedModel, timer_period_overrides, timer_offset_overrides,
    acknowledged_hazards)`` where ``timer_period_overrides`` is
    ``{node_key: {callback: period_ms}}`` from ``execution.yaml``'s P3 override,
    parsed into milliseconds for ``generation.lf_generator.generate_lf_system``,
    ``timer_offset_overrides`` is the same shape for the start offsets of
    and
    ``acknowledged_hazards`` is the same ``ExecConfig``'s acknowledged set,
    for ``_check_resolved_model_gate`` (per-code, not inferred from
    ``claim_status``, which is global across all gated codes).
    """
    from colcon_lf.generation.lf_time import parse_lf_time_ns
    from colcon_lf.resolved_model.model import to_json
    from colcon_lf.resolved_model.resolve import resolve as resolve_model

    exec_config = _load_exec_config(
        system_json=system_json, graph=graph, exec_config_arg=exec_config_arg
    )

    resolved_workspace = workspace if workspace is not None else system_json.parent
    model = resolve_model(
        system_json,
        params_files=[Path(p) for p in (params_files or [])],
        exec_config=exec_config,
        workspace=resolved_workspace,
        after_delay=after_delay,
    )

    resolved_model_path = system_json.parent / "resolved_model.json"
    resolved_model_path.write_text(to_json(model), encoding="utf-8")
    print(f"  -> {resolved_model_path} (claim_status={model.claim_status})")

    timer_overrides: dict[str, dict[str, dict[str, float]]] = {"period": {}, "offset": {}}
    for node_key, node_cfg in exec_config.nodes.items():
        for callback, fields in (node_cfg.get("timers") or {}).items():
            for name, literal in fields.items():
                if name not in timer_overrides:
                    continue  # offset_runtime: _resolve_runtime_offsets
                timer_overrides[name].setdefault(node_key, {})[callback] = (
                    parse_lf_time_ns(literal) / 1_000_000
                )

    # A timer whose offset is the analyzer's default (its period) keeps its
    # first tick one period after the start tag when execution.yaml sets the
    # period: the offset follows the override unless an offset is configured.
    for node_key, periods in timer_overrides["period"].items():
        offsets = timer_overrides["offset"].setdefault(node_key, {})
        node_info = graph.nodes.get(node_key)
        for timer in (node_info.timers if node_info is not None else []):
            if (timer.callback in periods and timer.callback not in offsets
                    and timer.offset_follows_period()):
                offsets[timer.callback] = periods[timer.callback]
    timer_overrides["offset"] = {k: v for k, v in timer_overrides["offset"].items() if v}

    return (model, timer_overrides["period"], timer_overrides["offset"],
            set(exec_config.acknowledged_hazards))


# The conversion each tf2 R002 subcode points to.
_TF2_SUBCODE_HINTS = {
    "tf2_direct_lookup": (
        "request the transform through rcllf_tf2::AcquisitionLookup, which "
        "answers for the stamp with a bounded wait "),
    "tf2_blocking_lookup": (
        "a waiting lookup cannot see /tf messages from later reactions; use "
        "rcllf_tf2::AcquisitionLookup with its wait bound instead "),
    "tf2_listener_unadmitted": (
        "the admitted form is one member std::make_shared<tf2_ros::"
        "TransformListener>(*buffer, this) created in the constructor "),
    "tf2_clock_mismatch": (
        "construct the Buffer with the node's get_clock() and declare the "
        "provenance of external /tf in execution.yaml "),
    "tf2_stamp_mismatch": (
        "request at a stamp on the node clock: the node's now() or the "
        "header.stamp of a message published inside the system or declared "
        "in execution.yaml external_topics with 'anchor: stamp' "),
    "tf2_stamp_unknown": (
        "pass the request a stamp the scan can follow (now(), msg->header.stamp "
        "in the subscription callback, or a variable set from one of them) "),
}


def _check_resolved_model_gate(resolved_model, acknowledged_hazards: set[str]) -> int:
    """RCLLF-R001/R002 fail-closed gate (T6/T7).

    Reads records, not persisted diagnostics (Ruling): a patched or
    generate-time-overridden system.json can resolve a record the analyzer
    itself saw as unresolved. RCLLF-H003 (message_filters) stays on the
    existing hazard-diagnostic gate (`_check_hazard_gate`, already run
    before this) and is not re-checked here. Acknowledgement is per-code
    (`acknowledged_hazards` from `execution.yaml`, the same set `resolve()`
    used to compute `claim_status`) — not inferred from `claim_status`
    itself, which is a single system-wide value and would conflate two
    different gated codes if only one of them were acknowledged.
    """
    from colcon_lf.resolved_model.model import PROVENANCE_UNRESOLVED

    for r in resolved_model.records:
        if r.provenance != PROVENANCE_UNRESOLVED:
            continue
        if r.reason == "RCLLF-R001":
            # An acknowledgement no longer proceeds. The binding
            # matches a timer handle by its exact period in nanoseconds, so a
            # timer with no known period fits no handle and the build would
            # refuse at bind anyway, and the old 1000 ms placeholder put a
            # period nobody measured into the correspondence bounds. The only
            # way past is a real period, from the analysis or execution.yaml.
            fqn, cb = r.subject["node"], r.subject["callback"]
            acked = (
                " (listing RCLLF-R001 in acknowledged_hazards no longer proceeds)" if "RCLLF-R001" in acknowledged_hazards else ""
            )
            print(
                f"  Error: generation refused, RCLLF-R001 timer period "
                f"unresolved for {fqn}/{cb} (period_ms is null in "
                "system.json; supply it explicitly or set "
                f"nodes.{fqn}.timers.{cb}.period in execution.yaml){acked}",
                file=sys.stderr,
            )
            return 1
        if r.reason == "RCLLF-R002" and r.subject.get("kind") == "topic":
            # topic:/tf#provenance unresolved. The N1 check in
            # _check_external_topics refuses it first with the listener's
            # name; this branch covers the acknowledged case and callers that
            # skip that check.
            topic = r.subject.get("topic")
            if "RCLLF-R002" in acknowledged_hazards:
                print(
                    f"  Warning: acknowledged hazard RCLLF-R002 present "
                    f"({topic}) — proceeding because it is listed in "
                    "execution.yaml's acknowledged_hazards.",
                    file=sys.stderr,
                )
                continue
            print(
                f"  Error: generation refused, RCLLF-R002 tf2_clock_mismatch: "
                f"'{topic}' reaches a TransformListener from outside the system "
                "with no declared stamp provenance; declare it in execution.yaml "
                "external_topics with 'anchor: stamp' (or list RCLLF-R002 in "
                "acknowledged_hazards to proceed as unsupported)",
                file=sys.stderr,
            )
            return 1
        if r.reason == "RCLLF-R002":
            fqn = r.subject["node"]
            mechanism = r.property.split(".", 1)[1] if "." in r.property else r.property
            if "RCLLF-R002" in acknowledged_hazards:
                print(
                    f"  Warning: acknowledged hazard RCLLF-R002 present "
                    f"({fqn}) — proceeding because it is listed in "
                    "execution.yaml's acknowledged_hazards.",
                    file=sys.stderr,
                )
                continue
            refusals = (r.value.get("refusals")
                        if isinstance(r.value, dict) else None)
            if refusals:
                # The tf2 scan names why the node is outside
                # the admitted tf2 form, one line per refusal.
                for ref in refusals:
                    print(
                        f"  Error: generation refused, RCLLF-R002 "
                        f"{ref['subcode']}: {fqn} {ref['detail']}; "
                        f"{_TF2_SUBCODE_HINTS.get(ref['subcode'], '')}"
                        "(or list RCLLF-R002 in acknowledged_hazards to "
                        "proceed as unsupported)",
                        file=sys.stderr,
                    )
                return 1
            print(
                f"  Error: generation refused, RCLLF-R002 {fqn} depends on "
                f"unsupported {mechanism} (no rcllf contract for it; list "
                "RCLLF-R002 in acknowledged_hazards to proceed as "
                "unsupported)",
                file=sys.stderr,
            )
            return 1
    return 0


def _find_system_jsons(
    system_json_arg: str | None,
    workspace_arg: str | None,
    package_arg: str | None = None,
) -> list[Path]:
    """Locate system.json files to process.

    Thin alias for ``verb/configure.py``'s resolver so ``--package``
    has exactly one implementation.  Kept as a module-level name here because
    tests and ``verb/lf.py`` import it from both modules.

    Workspace resolution lives in ``verb/workspace.py`` for every verb.
    """
    from colcon_lf.verb.configure import (
        _find_system_jsons as _shared_find_system_jsons,
    )

    return _shared_find_system_jsons(system_json_arg, workspace_arg, package_arg)

