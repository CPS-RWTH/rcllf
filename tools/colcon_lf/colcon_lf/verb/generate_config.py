# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Execution-config resolution and pre-generation gates of ``colcon lf-generate``.

Concern: loading the execution configuration, resolving its per-run values
(after delay, auto transition, ingress capacity, output deadlines, reaction
order, runtime and timer offsets), and the checks that refuse or warn before
generation (hazard gate, external topics, TF2 ingress, lifecycle opt-out).
Split out of ``colcon_lf.verb.generate``, which re-exports every
name.
"""

from __future__ import annotations

import sys
from pathlib import Path

from colcon_lf.comm_analysis.endpoints import endpoint_key_map


# ---------------------------------------------------------------------------
# Hazard-detection gate helpers
# ---------------------------------------------------------------------------

def _load_exec_config(
    *,
    system_json: Path,
    graph,
    exec_config_arg: str | None,
):
    """Load the ``ExecConfig`` for a system.json, shared by the hazard gate
    and ``_resolve_and_stage_exec_config``.

    The user layer is the explicit ``--exec-config`` file, which must exist
    (hard error, never a silent fall-through — frozen contract, 00_design.md
    section 2.4 item 4), else the analysis dir's ``config/execution.yaml``.
    It is layered value by value over the package-owned
    ``lf/<launch stem>.execution.yaml`` (``ExecConfig.load_layered``),
    so an explicit file never drops the package's declarations. Neither file
    present means built-in defaults via ``ExecConfig.empty()``.

    Both call sites load it here, once.
    """
    from colcon_lf.exec_config.model import ExecConfig, package_exec_config_path

    if exec_config_arg is not None:
        exec_config_path = Path(exec_config_arg)
        if not exec_config_path.is_file():
            raise ValueError(f"--exec-config file not found: {exec_config_path}")
        return ExecConfig.load_layered(
            exec_config_path, package_exec_config_path(graph), graph,
            user_label="--exec-config",
        )

    default_path = system_json.parent / "config" / "execution.yaml"
    return ExecConfig.load_layered(
        default_path if default_path.is_file() else None,
        package_exec_config_path(graph),
        graph,
    )


# Documented fallback when neither the flag nor execution.yaml sets a value.
# "0" is ``after 0``: the subscriber runs one microstep after the
# publisher, at (t, m + 1), the smallest delay that still orders it after the
# publisher, so the CLI adds no logical latency of its own. Any
# d > 0 is an application choice (a LET budget) and belongs in
# execution.yaml or system.json. Same value as the library's
# DEFAULT_AFTER_DELAY_NS, stated here because the CLI documents it.
DEFAULT_AFTER_DELAY = "0"


def _resolve_after_delay(
    *,
    after_delay_flag: str | None,
    system_json: Path,
    graph,
    exec_config_arg: str | None,
) -> str:
    """Resolve the effective default after-delay string for one system.

    Precedence, highest first (a per-link ``after_delay_ns`` in system.json
    beats all of these, and is applied later in ``_build_connections``):

    1. explicit ``--after-delay`` flag
    2. ``execution.yaml`` → ``defaults.after_delay``
    3. ``DEFAULT_AFTER_DELAY`` ("0")
    """
    if after_delay_flag is not None:
        return after_delay_flag

    try:
        config = _load_exec_config(
            system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
        )
    except Exception:
        # Config problems are reported by the hazard gate / staging step with
        # far better context; never let this lookup be the thing that fails.
        return DEFAULT_AFTER_DELAY

    from colcon_lf.exec_config.policies import KEY_AFTER_DELAY

    configured = config.defaults.get(KEY_AFTER_DELAY)
    if configured:
        return str(configured)
    return DEFAULT_AFTER_DELAY


def _resolve_auto_transition(
    *,
    system_json: Path,
    graph,
    exec_config_arg: str | None,
) -> dict:
    """Resolve the per-node lifecycle auto-transition flag.

    Returns ``{node_key: bool}`` for every node in *graph*. Precedence is the
    registry default (True), then ``execution.yaml``'s ``defaults``, then its
    per-node ``nodes:`` entry — the same per-key precedence the runtime policy
    keys use, minus the subscription scope the key does not have.

    Generation-time only, like ``after_delay``: the flag decides whether the
    generated factory builds a transition thunk at all, so it never reaches
    ``exec_config.json`` and cannot change that file's frozen shape.
    """
    from colcon_lf.exec_config.policies import KEY_AUTO_TRANSITION, REGISTRY

    fallback = bool(REGISTRY[KEY_AUTO_TRANSITION].default)
    try:
        config = _load_exec_config(
            system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
        )
    except Exception:
        # Same reasoning as _resolve_after_delay: the hazard gate and the
        # staging step report config problems with far better context, and
        # both run before this. Never let this lookup be the thing that fails.
        return {}

    system_default = config.defaults.get(KEY_AUTO_TRANSITION, fallback)
    resolved: dict = {}
    for node_key in graph.nodes:
        node_value = config.nodes.get(node_key, {}).get(KEY_AUTO_TRANSITION)
        resolved[node_key] = bool(system_default if node_value is None else node_value)
    _warn_on_lifecycle_opt_out(graph, resolved)
    return resolved


def _resolve_ingress_capacity(
    *,
    system_json: Path,
    graph,
    exec_config_arg: str | None,
) -> dict:
    """Resolve the per-node ingress STORED capacity.

    Returns ``{node_key: int}`` for every node in *graph*, with the same
    precedence as ``_resolve_auto_transition``: registry default (8), then
    ``defaults``, then the node's ``nodes:`` entry. Generation-time only: the
    value is baked into the drain host's startup reaction.
    """
    from colcon_lf.exec_config.policies import KEY_INGRESS_CAPACITY, REGISTRY

    fallback = int(REGISTRY[KEY_INGRESS_CAPACITY].default)
    try:
        config = _load_exec_config(
            system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
        )
    except Exception:
        # The hazard gate and the staging step report config problems first.
        return {}
    system_default = config.defaults.get(KEY_INGRESS_CAPACITY, fallback)
    resolved: dict = {}
    for node_key in graph.nodes:
        node_value = config.nodes.get(node_key, {}).get(KEY_INGRESS_CAPACITY)
        resolved[node_key] = int(system_default if node_value is None else node_value)
    return resolved


def output_deadlines_of(config) -> dict[str, dict[str, int]]:
    """``{node_key: {topic: output_deadline_ns}}`` of ``publishers:``."""
    from colcon_lf.exec_config.yaml_schema import KEY_PUB_OUTPUT_DEADLINE_NS

    return {
        node: {topic: int(body[KEY_PUB_OUTPUT_DEADLINE_NS]) for topic, body in topics.items()}
        for node, topics in (getattr(config, "publishers", None) or {}).items()
    }


def _resolve_reaction_order(
    *,
    system_json: Path,
    graph,
    exec_config_arg: str | None,
) -> dict:
    """Resolve the per-node reaction order at one tag.

    Returns ``{node_key: order}`` for every node in *graph*, with the same
    precedence as ``_resolve_ingress_capacity``: registry default
    (``timers_first``), then ``defaults``, then the node's ``nodes:``
    entry. Generation-time only: it sets the reaction declaration order.
    """
    from colcon_lf.exec_config.policies import KEY_REACTION_ORDER, REGISTRY

    fallback = REGISTRY[KEY_REACTION_ORDER].default
    try:
        config = _load_exec_config(
            system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
        )
    except Exception:
        # The hazard gate and the staging step report config problems first.
        return {}
    system_default = config.defaults.get(KEY_REACTION_ORDER, fallback)
    return {
        node_key: config.nodes.get(node_key, {}).get(KEY_REACTION_ORDER, system_default)
        for node_key in graph.nodes
    }


def _resolve_runtime_offsets(
    *,
    system_json: Path,
    graph,
    exec_config_arg: str | None,
) -> dict[str, set[str]]:
    """``{node_key: {timer callback}}`` with ``offset_runtime: true``.

    Generation-time: each such timer reads its offset from a program option.
    """
    from colcon_lf.exec_config.yaml_schema import KEY_TIMER_OFFSET_RUNTIME, KEY_TIMERS

    try:
        config = _load_exec_config(
            system_json=system_json, graph=graph, exec_config_arg=exec_config_arg,
        )
    except Exception:
        # The hazard gate and the staging step report config problems first.
        return {}
    out: dict[str, set[str]] = {}
    for node_key, body in config.nodes.items():
        for callback, fields in (body.get(KEY_TIMERS) or {}).items():
            if fields.get(KEY_TIMER_OFFSET_RUNTIME):
                out.setdefault(node_key, set()).add(callback)
    return out


def _timer_offsets_launch(lf_system, table: list | None = None, own: bool = False) -> tuple:
    """Launch-file pieces for run-time timer offsets.

    Returns ``(statement, argument expression)``. The statement loads
    ``rcllf_timer_offsets.py`` from beside the launch file and turns
    ``RCLLF_TIMER_OFFSETS`` into program options. Every launch file carries it,
    also with no run-time timer, so a name set for a build without that timer
    is refused, never ignored. *table* is the whole federation's
    ``(node, callback, parameter)`` list; *own* restricts the options to
    *lf_system*'s parameters (a federate).
    """
    rows = lf_system.runtime_offsets if table is None else table
    names = {f"{node.lstrip('/')}/{cb}": param for node, cb, param in rows}
    own_expr = repr({p for _, _, p in lf_system.runtime_offsets}) if own else "None"
    statement = (
        "# RCLLF_TIMER_OFFSETS -> --<timer>_offset options, checked\n"
        "            # against the run-time timers of this build. Unset: no options.\n"
        "            offset_args = runpy.run_path(os.path.join(\n"
        "                os.path.dirname(os.path.realpath(__file__)), \"rcllf_timer_offsets.py\"),\n"
        f"            )[\"timer_offset_args\"]({names!r}, {own_expr}) if os.environ.get(\n"
        "                \"RCLLF_TIMER_OFFSETS\", \"\").strip() else []"
    )
    return statement, "offset_args"


def _copy_timer_offsets_helper(launch_dir: Path) -> None:
    """Install ``rcllf_timer_offsets.py`` beside a generated launch file."""
    import shutil

    from colcon_lf.generation import rcllf_timer_offsets

    shutil.copyfile(rcllf_timer_offsets.__file__, launch_dir / "rcllf_timer_offsets.py")


def _warn_on_lifecycle_opt_out(graph, resolved: dict) -> None:
    """Warn for each lifecycle node that opted out of automatic bring-up.

    ``auto_transition: false`` hands activation to "a supervisor, state machine
    or operator". An operator can transition the
    node (the binding's ingress role serves ``change_state`` on an LF worker),
    and the binding follows every transition: an
    entity binds at its first dispatch after the node becomes active, and
    nothing of the node runs while it is not active.

    So a node nobody activates stays idle for the whole run, and its sole
    symptom is a ``0 timer(s), 0 subscription(s)`` line. A warning rather than
    an error, because a supervisor or an operator is a real and legitimate use.
    """
    opted_out = [
        ni for key, ni in graph.nodes.items()
        if ni.is_lifecycle and not resolved.get(key, True)
    ]
    if not opted_out:
        return
    print(
        f"  WARNING: {len(opted_out)} managed lifecycle node(s) set "
        "'auto_transition: false', so nothing in the generated program drives "
        "them to 'active':",
        file=sys.stderr,
    )
    for ni in opted_out:
        print(f"    {ni.package or '<unknown package>'}::{ni.class_name}", file=sys.stderr)
    print(
        "  Their callbacks stay idle until an in-process supervisor or "
        "'ros2 lifecycle set' activates them, and are bound then. "
        "Remove 'auto_transition: false' unless something owns "
        "activation.",
        file=sys.stderr,
    )


def _check_hazard_gate(
    *,
    graph,
    system_json: Path,
    exec_config_arg: str | None,
) -> int:
    """Refuse generation on unacknowledged error-severity diagnostics.

    Error-severity codes (resolved from the features REGISTRY at *read*
    time, never from a persisted severity) refuse generation
    unless listed in execution.yaml's ``acknowledged_hazards:``. Warnings and
    info diagnostics print but never block. Acknowledgements are logged
    loudly, per the design.

    Loads the ExecConfig via the shared ``_load_exec_config`` helper so the
    gate runs before, and does not depend on the side effects of,
    ``_resolve_and_stage_exec_config``'s staging of ``exec_config.json`` —
    malformed exec-config files are still a hard error here, consistent with
    the frozen contract's "never a silent fall-through".
    """
    from colcon_lf.features.diagnostics import Severity
    from colcon_lf.features.registry import severity_for

    try:
        config = _load_exec_config(
            system_json=system_json, graph=graph, exec_config_arg=exec_config_arg
        )
    except Exception as exc:  # noqa: BLE001 - every load failure is a config error
        print(f"  Error: invalid execution config: {exc}", file=sys.stderr)
        return 1

    acknowledged = set(config.acknowledged_hazards)

    error_diags = [
        diag for diag in graph.diagnostics if severity_for(diag.code) == Severity.ERROR
    ]
    if not error_diags:
        return 0

    by_code: dict[str, list] = {}
    for diag in error_diags:
        by_code.setdefault(diag.code, []).append(diag)

    unacknowledged_codes = sorted(set(by_code) - acknowledged)
    acknowledged_codes_present = sorted(set(by_code) & acknowledged)

    for code in acknowledged_codes_present:
        print(
            f"  Warning: acknowledged hazard {code} present "
            f"({len(by_code[code])} occurrence(s)) — proceeding because it is "
            f"listed in execution.yaml's acknowledged_hazards.",
            file=sys.stderr,
        )

    if unacknowledged_codes:
        print(
            "  Error: generation refused — error-severity hazard diagnostics "
            "present:",
            file=sys.stderr,
        )
        for code in unacknowledged_codes:
            print(f"    ! {code} ({len(by_code[code])} occurrence(s))", file=sys.stderr)
            for diag in by_code[code][:3]:
                print(f"      {diag.message}", file=sys.stderr)
        print(
            "  To proceed anyway, add the code(s) to execution.yaml's "
            "'acknowledged_hazards:' list.",
            file=sys.stderr,
        )
        return 1

    return 0


def _check_tf2_external_ingress(
    graph, runtime_to_key: dict, acknowledged: set[str], anchors: dict | None = None,
) -> int:
    """N1: an admitted TransformListener whose /tf or /tf_static
    no node of this system publishes, and which execution.yaml does not
    declare as a stamp-anchored external topic, refuses with RCLLF-R002
    tf2_clock_mismatch.

    Undeclared, such transforms would enter from outside at arrival time (or
    not at all), so the Buffer's content at a tag, and with it every lookup
    outcome, would depend on physical timing. Declared ``anchor: stamp``,
    the header stamps are their provenance: the binding admits each
    TFMessage at the one header.stamp all its transforms carry and ends a
    message with differing stamps unadmitted as ``tf_mixed_stamps`` (plan
    S2). Acknowledging RCLLF-R002 proceeds as unsupported (the
    external-topic gate still applies). Returns 1 when it printed a refusal.
    """
    if "RCLLF-R002" in acknowledged:
        return 0
    from colcon_lf.exec_config.yaml_schema import EXT_ANCHOR_STAMP, KEY_EXT_ANCHOR

    stamped = {t for t, a in (anchors or {}).items()
               if isinstance(a, dict) and a.get(KEY_EXT_ANCHOR) == EXT_ANCHOR_STAMP}
    published = {tc.topic for tc in graph.communication.topics if tc.publishers}
    rc = 0
    for key, node in graph.nodes.items():
        for sub in getattr(node, "subscribers", None) or []:
            if (not getattr(sub, "tf2_listener", None) or sub.topic in published
                    or sub.topic in stamped):
                continue
            print(
                f"  Error: generation refused, RCLLF-R002 tf2_clock_mismatch: {key} "
                f"TransformListener {sub.tf2_listener} subscribes '{sub.topic}', which no node "
                f"in this system publishes; transforms from outside have no declared stamp "
                f"provenance, so the Buffer's content at a tag would depend on arrival time; "
                f"broadcast them from a node of this system, or declare '{sub.topic}' in "
                f"execution.yaml external_topics with 'anchor: stamp' so each TFMessage enters "
                f"at its header stamp (or list RCLLF-R002 in acknowledged_hazards "
                f"to proceed as unsupported)",
                file=sys.stderr,
            )
            rc = 1
    return rc


def _check_external_topics(
    *,
    graph,
    system_json: Path,
    exec_config_arg: str | None,
) -> tuple[int, set[str]]:
    """Refuse a subscription whose topic has no in-system publisher.

    Such a topic is fed only from outside the generated system. Unless
    execution.yaml lists it under ``external_topics:``, its LF input port
    would stay unconnected and every message would be dropped silently.
    Returns ``(rc, declared external topics, external anchors)``; the anchors
    are ``config.external_anchors`` (stamp-anchored topics).
    """
    config = _load_exec_config(
        system_json=system_json, graph=graph, exec_config_arg=exec_config_arg
    )
    declared = set(config.external_topics)
    anchors = dict(config.external_anchors)
    runtime_to_key = endpoint_key_map(graph)
    if _check_tf2_external_ingress(graph, runtime_to_key, set(config.acknowledged_hazards),
                                   anchors):
        return 1, declared, anchors
    missing = [
        tc for tc in graph.communication.topics
        if tc.subscribers and not tc.publishers and tc.topic not in declared
    ]
    if not missing:
        rc = _check_external_take_mode(config=config, graph=graph, declared=declared)
        return rc, declared, anchors

    from colcon_lf.exec_config.model import package_exec_config_path

    yaml_path = (
        Path(exec_config_arg) if exec_config_arg is not None
        else package_exec_config_path(graph)
        or system_json.parent / "config" / "execution.yaml"
    )
    # One error per (node instance, topic): a node can be listed more than
    # once for a topic, e.g. once per subscription it creates on it.
    reported: set[tuple[str, str]] = set()
    for tc in missing:
        for sub in tc.subscribers:
            key = runtime_to_key.get(sub, sub)
            if (key, tc.topic) in reported:
                continue
            reported.add((key, tc.topic))
            node = graph.nodes.get(key)
            cls = f" (class {node.class_name})" if node is not None else ""
            print(
                f"  Error: node '{key}'{cls} subscribes to '{tc.topic}', which no "
                f"node in this system publishes. Under rcllf its callback would "
                f"never be dispatched.",
                file=sys.stderr,
            )
    print(
        "  Refusing to generate instead of dropping their messages silently. "
        "If the messages come from outside the system (a driver, "
        "'ros2 topic pub', a rosbag), declare the topic(s) external in "
        f"{yaml_path}:",
        file=sys.stderr,
    )
    print("    external_topics:", file=sys.stderr)
    for tc in missing:
        print(f"      - {tc.topic}", file=sys.stderr)
    return 1, declared, anchors


def _check_external_take_mode(*, config, graph, declared: set[str]) -> int:
    """Refuse ``take_mode: block`` on an external subscription.

    An internal subscription takes its message when its reaction runs, so
    ``block`` can poll for a late one. An external message enters as an LF
    physical action: the ingress thread has already taken it when the action
    is scheduled, and the reaction runs on that arrival. There is nothing left
    to wait for, so ``block`` cannot apply, and ``skip`` (the default) is what
    every external subscription does.
    """
    from colcon_lf.exec_config.resolve import resolve

    names = {t.lstrip("/") for t in declared}
    rows = [
        row for row in resolve(config, graph).subscriptions
        if row.topic.lstrip("/") in names and row.values.get("take_mode") == "block"
    ]
    for row in rows:
        node, topic = row.node_keys[0], "/" + row.topic.lstrip("/")
        print(
            f"Error: take_mode 'block' on node '{node}' (binding key "
            f"{row.node_class}) for external topic '{topic}', set by "
            f"{row.origins.get('take_mode', 'built-in')}. An external_topics "
            f"message enters as an LF physical action that the binding has "
            f"already taken when the reaction runs, so there is nothing to wait "
            f"for and 'block' cannot apply. Set it to skip for this subscription:",
            file=sys.stderr,
        )
        print(
            f"    subscriptions:\n      {node}:\n        {topic}:\n"
            f"          take_mode: skip",
            file=sys.stderr,
        )
    return 1 if rows else 0


def _declare_external_topics(
    startup_text: str, external_topics, external_anchors: dict | None = None,
) -> str:
    """Tell the binding which topics are external before it starts.

    ``ros2_lf_runtime_wait_ready`` waits for every subscription to match a
    publisher. A declared external topic has no publisher in the system, so
    without this its subscription made every start wait the full timeout.
    ``ros2_lf_runtime_init`` reports the ``ROS2_LF_TAKE_MODE`` override, which
    leaves external subscriptions out, so the declarations come before it.

    A topic with ``anchor: stamp`` also gets its constants
    declared, so the binding tags its messages from ``header.stamp``.
    """
    if not external_topics:
        return startup_text
    anchors = external_anchors or {}
    lines = []
    for t in sorted(external_topics):
        lines.append(f'    ros2_lf_runtime_declare_external_topic("{t}");\n')
        a = anchors.get(t)
        if a is not None and a.get("anchor") == "stamp":
            lines.append(
                f'    ros2_lf_runtime_declare_external_stamp_anchor("{t}", '
                f'{int(a["delay_ns"])}LL, {int(a["ingress_reserve_ns"])}LL, '
                f'{int(a["grid_ns"])}LL);\n'
            )
    decls = "".join(lines)
    marker = "    ros2_lf_runtime_init(argc, argv);\n"
    assert startup_text.count(marker) == 1, "startup template changed"
    return startup_text.replace(marker, decls + marker)
