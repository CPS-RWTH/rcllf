# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Source staging and component tables of ``colcon lf-generate``.

Concern: what the single-system and the federated paths both stage into a
generated package: node sources (with the headerless-factory includes), the
node-factory entries, the component-instance table and the cross-federate
topic table. Split out of ``colcon_lf.verb.generate``, which
re-exports every name.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

from colcon_lf.node_analysis.models import is_lifecycle_base


# Extra includes prepended to a headerless node's staged source so the
# `if constexpr` factory appended at its end compiles. node_registry.h is
# needed because the appended factory now registers the node itself
# (node_factories.cpp cannot name a headerless class to register it).
_HEADERLESS_FACTORY_INCLUDES = (
    "#include <memory>\n"
    "#include <mutex>\n"
    "#include <type_traits>\n"
    '#include "ros2_lf_binding/node_registry.h"\n'
)


class SourceStagingError(RuntimeError):
    """A non-component node's source file could not be staged.

    Raised instead of writing a placeholder .cpp.  The staged copy is what
    supplies the node class's constructor to the generated wrapper, so a
    placeholder yields a package that *compiles* (the class is declared by the
    exported header) but fails to *link*, with an ``undefined reference to
    <Class>::<Class>(...)`` error in a different package minutes later.  Failing
    here keeps the diagnosis at the point where the missing input is known.
    """


def _stage_node_source_or_fail(src_file: str, ni) -> str:
    """Return the node's source text, or raise SourceStagingError.

    The usual cause is running generation where the extracted absolute paths do
    not resolve — e.g. a ``system.json`` produced inside the dev container
    (``/workspace/...``) but generated from the host.
    """
    if src_file and Path(src_file).is_file():
        return Path(src_file).read_text(encoding="utf-8")
    raise SourceStagingError(
        f"Cannot stage source for node class {ni.class_name!r} "
        f"(package {ni.package or 'unknown'!r}): "
        f"source file {src_file or '<none recorded>'!r} does not exist.\n"
        "The generated package would compile but fail to link with "
        f"'undefined reference to {ni.class_name}::{ni.class_name}(...)'.\n"
        "If system.json was produced inside the dev container, its paths are "
        "container paths — re-run extraction and generation in the same "
        "environment (e.g. 'docker compose run --rm dev', then 'colcon lf')."
    )


def _staged_define_lines(ni) -> str:
    """``#define`` lines for the executable target's ``-D`` definitions.

    The staged copy of a node source is compiled by the generated package, not
    by the user's target, so the user's ``target_compile_definitions`` (the
    ``#ifdef`` main selector) must be restated in the copy itself.
    """
    lines = []
    for item in getattr(ni, "compile_defines", None) or []:
        body = item[2:] if item.startswith("-D") else item
        name, _, value = body.partition("=")
        if name:
            lines.append(f"#define {name} {value or '1'}\n")
    return "".join(lines)


def _staged_node_dest(pkg_nodes_dir: Path, src_file: str, ni, staged_from: dict) -> Path:
    """Staged path of a non-component node's source in *pkg_nodes_dir*.

    Instances of one class (one source file) share one staged file, which then
    carries one factory per instance (probe P17g). Two different sources with
    one basename in one package (e.g. two ``main.cpp``) get distinct names, so
    neither overwrites the other. *staged_from* maps each staged path to the
    source it holds and is updated here.
    """
    origin = src_file or ni.class_name
    basename = Path(src_file).name if src_file else f"{ni.class_name.lower()}.cpp"
    dest = pkg_nodes_dir / basename
    n = 1
    while staged_from.get(dest, origin) != origin:
        dest = pkg_nodes_dir / f"{Path(basename).stem}_{n}{Path(basename).suffix}"
        n += 1
    staged_from[dest] = origin
    return dest


def _factory_entries(
    non_component_items,
    binding_keys: dict,
    identities: dict,
    auto_transition: dict | None = None,
) -> list[dict]:
    """Build the ``emit_node_factories_cpp`` entry list for a node set.

    ``non_component_items`` is ``[(node_key, NodeInfo), ...]`` in staging order
    (the index is the ``ros2_lf_make_node_{idx}`` suffix used for headerless
    nodes, so it must match the staging loop's enumeration).

    ``auto_transition`` maps node key to the resolved lifecycle auto-transition
    flag (``_resolve_auto_transition``); a missing key means the default True,
    so an absent map leaves every node on the behaviour from before this setting existed.
    """
    auto_transition = auto_transition or {}
    entries: list[dict] = []
    for idx, (node_key, ni) in enumerate(non_component_items):
        header = None
        if ni.package and ni.class_name and ni.header_file:
            header = f"{ni.package}/{Path(str(ni.header_file)).name}"
        identity = identities.get(node_key)
        entries.append({
            "binding_key": binding_keys[node_key],
            "class_name": ni.class_name,
            "qualified_name": getattr(ni, "qualified_name", "") or "",
            "package": ni.package or "",
            "header": header,
            "idx": idx,
            "node_name": identity.node_name if identity else ni.name,
            "namespace": identity.namespace if identity else "",
            "remappings": [list(r) for r in identity.remappings] if identity else [],
            "param_args": list(identity.param_args) if identity else [],
            "base_class": ni.base_class,
            "auto_transition": auto_transition.get(node_key, True),
            # Typed cleanup on deactivate, lifecycle nodes only.
            "service_client_types": [
                c.service_type for c in ni.service_clients
            ] if ni.is_lifecycle else [],
            "action_client_types": [
                c.action_type for c in ni.action_clients
            ] if ni.is_lifecycle else [],
        })
    return entries


# Top-level system.json key carrying the per-instance component list.
# Additive on the existing schema (v3 is already gated fail-closed), consumed by
# the runtime's parse_component_list (runtime.cpp reads doc.at("component_instances")).
# Design note section 4 (component path) — keep this string in sync with the C++ side.
COMPONENT_INSTANCES_KEY = "component_instances"


# Top-level key of a federate's system.json: every topic with
# endpoints both in this federate and outside it, with its system-wide
# publisher and subscriber node counts. Read by match_warmup.cpp.
CROSS_FEDERATE_TOPICS_KEY = "cross_federate_topics"


def _endpoints_before_tag0(node: dict | None, kind: str, topic: str, listed: int) -> int:
    """How many of a node's *listed* *kind* endpoints on *topic* exist before tag 0.

    *listed* is how often the node's key appears in the topic's endpoint list
    of system.json, which holds one entry per endpoint (topic_mapper.py
    build_communication appends once per publisher or subscriber), so a node
    with two readers on one topic is listed twice. A lifecycle node's endpoint
    made in a hook has no DDS entity before tag 0, so the peer check skips it
     and the warm-up must not wait for it. When the node's own endpoint
    infos for *topic* do not account for every listed entry (a remap the
    analysis resolved differently), every listed entry counts as made before
    tag 0: the warm-up then waits for an endpoint that may come late and
    refuses at its bound, which is loud, rather than lifting early.
    """
    if not node or not is_lifecycle_base(
        node.get("base_class", ""), node.get("lifecycle_callbacks"),
    ):
        return listed
    infos = [
        i for i in node.get(kind, [])
        if i.get("topic") and (
            i["topic"] == topic or topic.endswith("/" + i["topic"].lstrip("~/"))
        )
    ]
    if len(infos) != listed:
        return listed
    return sum(i.get("created_in", "constructor") == "constructor" for i in infos)


def cross_federate_topics(
    topics: list, fed_node_set, runtime_to_key: dict, nodes: dict | None = None,
) -> list[dict]:
    """Topics of the whole system.json that cross this federate's boundary.

    A topic crosses when this federate holds at least one of its endpoints and
    another federate holds at least one more. The counts are system-wide, so
    a local writer waits for every reader of the topic, local or remote. They
    count endpoints, not nodes: the endpoint lists hold one entry per endpoint,
    so a node with two readers on one topic counts twice, as DDS counts two
    matched readers. An endpoint a lifecycle node makes in a hook
    is left out (*nodes*, the whole system's node dicts by key).
    """
    nodes = nodes or {}
    out = []
    for t in topics:
        pubs = [runtime_to_key.get(p, p) for p in t.get("publishers", [])]
        subs = [runtime_to_key.get(s, s) for s in t.get("subscribers", [])]
        here = sum(k in fed_node_set for k in pubs + subs)
        if 0 < here < len(pubs) + len(subs):
            out.append({
                "topic": t["topic"],
                "publishers": sum(
                    _endpoints_before_tag0(nodes.get(k), "publishers", t["topic"], pubs.count(k))
                    for k in dict.fromkeys(pubs)),
                "subscribers": sum(
                    _endpoints_before_tag0(nodes.get(k), "subscribers", t["topic"], subs.count(k))
                    for k in dict.fromkeys(subs)),
            })
    return out


def _report_lifecycle_component_reroute(graph) -> None:
    """Announce every managed lifecycle node taken off the component path.

    A lifecycle node registered with
    ``rclcpp_components_register_nodes`` cannot be brought up on the component
    path, because ``LFComponentManager`` never registers it in the node
    registry and so nothing drives ``configure()``/``activate()``. It would be
    bound while still ``unconfigured``, owning none of the entities its
    ``on_configure``/``on_activate`` create, and the only symptom would be a
    ``0 timer(s), 0 subscription(s)`` line at the end of binding.

    ``NodeInfo.takes_component_path`` routes such a node to the non-component
    path instead, which constructs it directly and registers it. That is a
    real change in how the node is built, so it is said out loud rather than
    left for someone to infer from the generated tree.
    """
    # Derived from `takes_component_path`, not from an independent
    # `is_component and is_lifecycle` test, so this cannot announce a re-route
    # that the routing sites did not actually perform. Falsifying the property
    # must break this message too, otherwise the message becomes the thing that
    # hides the regression.
    rerouted = [
        ni for ni in graph.nodes.values() if ni.is_component and not ni.takes_component_path
    ]
    if not rerouted:
        return
    print(
        f"  {len(rerouted)} managed lifecycle node(s) registered as components "
        "will be built as non-component nodes, so their lifecycle can be "
        "driven before binding:"
    )
    for ni in rerouted:
        print(f"    {ni.package or '<unknown package>'}::{ni.class_name}")


def build_component_instances(graph, binding_keys: dict, identities: dict) -> list[dict]:
    """One entry per component node *instance*, in graph order.

    The five fields the design note freezes (``package``, ``plugin_class``,
    ``binding_key``, ``node_name``, ``namespace``). An instance with launch
    remaps also carries ``remap_rules``, the remaps as ``src:=dst`` strings.
    An instance with launch parameters carries ``param_args``,
    the ``-p`` and ``--params-file`` rules.
    ``plugin_class`` stays the real pluginlib class name (``load_component`` must
    receive it verbatim); ``binding_key`` is the generator's instance key that
    ``class_to_id_`` is keyed by, so N instances no longer collapse to one.
    """
    entries: list[dict] = []
    for node_key, ni in graph.nodes.items():
        if not ni.takes_component_path:
            continue
        identity = identities.get(node_key)
        entries.append({
            "package": ni.package or "",
            "plugin_class": ni.class_name,
            "binding_key": binding_keys[node_key],
            "node_name": identity.node_name if identity else ni.name,
            "namespace": identity.namespace if identity else "",
        })
        if identity and identity.remappings:
            # LoadNode remap_rules, the launch remaps as src:=dst.
            entries[-1]["remap_rules"] = [f"{src}:={dst}" for src, dst in identity.remappings]
        if identity and identity.param_args:
            # Launch parameters as --ros-args rules, appended to
            # the LoadNode node options by LFComponentManager.
            entries[-1]["param_args"] = list(identity.param_args)
    return entries


def _stage_component_instances(
    *, system_json: Path, graph, binding_keys: dict, identities: dict,
) -> None:
    """Write the per-instance component list into *system_json* in place.

    The runtime reads the component list straight out of ``system.json``
    (``runtime.cpp``'s ``parse_component_list``), so that is where the list has
    to land.  Additive: no existing key is touched, and the write is a no-op
    when the system has no component nodes and the file has no stale list.
    """
    entries = build_component_instances(graph, binding_keys, identities)
    try:
        raw = json.loads(system_json.read_text(encoding="utf-8"))
    except Exception as exc:  # pragma: no cover - unreadable system.json
        print(
            f"  Warning: cannot stage component instances into {system_json}: {exc}",
            file=sys.stderr,
        )
        return
    if not entries and COMPONENT_INSTANCES_KEY not in raw:
        return
    raw[COMPONENT_INSTANCES_KEY] = entries
    system_json.write_text(json.dumps(raw, indent=2), encoding="utf-8")


# A user's main() may fall off its end (legal for main, not for the renamed
# lf_unused_main_N): silence -Wreturn-type in the staged user sources only.
_STAGED_MAIN_PRAGMA = '#pragma GCC diagnostic ignored "-Wreturn-type"\n'
