# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""libclang-based C++ node analyser for ROS2 packages.

Parses a single ``.cpp`` source file with libclang, walking the AST to
extract:

- Node class name and base class (``rclcpp::Node`` / ``rclcpp_lifecycle::LifecycleNode``)
- Publishers, subscribers, service servers/clients, action servers/clients
- Timers (with period in ms)
- Callback groups (``MutuallyExclusive`` / ``Reentrant``)
- Declared parameters (name + type)
- Detection of ``add_on_set_parameters_callback``
- Lifecycle callback methods (on_configure, on_activate, …)
- Component registration (``RCLCPP_COMPONENTS_REGISTER_NODE``)
- Method signatures for named callbacks (parameter names + types)

Include paths are loaded from ``compile_commands.json`` in the colcon build
directory (``<workspace_root>/build/<package>/compile_commands.json``).  If
no entry is found, include paths are auto-discovered from the install tree.

The passes live in the ``clang_*`` modules next to this one.
This module keeps the ``parse_node`` driver and re-exports the names
other modules and tests import from ``clang_parser``.

Public API
----------
``parse_node(cpp_path, workspace_root=None) -> NodeInfo``
"""

from __future__ import annotations

import dataclasses
import os
import re
from pathlib import Path
from typing import Any, Callable

from colcon_lf.node_analysis.template_bases import (
    new_errors as _template_new_errors,
    plan_substitution as _plan_template_substitution,
    qualified_name as _template_qualified_name,
)
from colcon_lf.node_analysis.models import (
    CallbackGroupInfo,
    CallbackInfo,
    NodeInfo,
    PublisherInfo,
    LIFECYCLE_CHAINED_HOOKS,
    SubscriberInfo,
    is_lifecycle_base,
)
from colcon_lf.node_analysis.clang_toolchain import (  # noqa: F401
    _CXTU_LIMIT_SKIP_FUNCTION_BODIES_TO_PREAMBLE,
    _compile_variants,
    _gcc_builtin_flags,
    _infer_workspace_root,
    _load_include_flags,
    _package_root,
    _parse_node_cache,
    _parse_options,
    _preorder,
    _source_overlay,
    clear_parse_node_cache,
)
from colcon_lf.node_analysis.clang_cursors import (  # noqa: F401
    _bind_param_backed_topics,
    _cursor_tokens,
    classify_topic_expression,
)
from colcon_lf.node_analysis.clang_call_args import (  # noqa: F401
    _classify_service_client_call,
    _extract_qos_attrs,
    _mf_input_qos,
    _parse_chrono_ms,
)
from colcon_lf.node_analysis.clang_scans import (  # noqa: F401
    _extract_component_class,
    _scan_detected_includes,
    _scan_ros_sleep_calls,
    _scan_take_calls,
)
from colcon_lf.node_analysis.clang_family import (  # noqa: F401
    _LIFECYCLE_METHODS,
    _WRAPPER_MESSAGE_TYPES,
    _base_class_spelling,
    _class_family,
    _family_cache,
    _find_node_class,
    _in_family,
    _qualified_class_name,
    _ros_node_name_from_constructor,
    _template_endpoint_calls,
)
from colcon_lf.node_analysis.clang_units import (  # noqa: F401
    NodeSourceError,
    _class_body_lives_elsewhere,
    _describe_tus,
    _family_lives_in_headers,
    _find_header,
    _guess_package,
    _has_constructor_definition,
    _target_translation_units,
    _tus_defining_members,
)
from colcon_lf.node_analysis.clang_constructor import (  # noqa: F401
    _collect_class_method_bodies,
    _extract_method_signatures,
    _resolve_placeholders_from_params,
    _synthesize_lambda_callbacks,
    _walk_constructor,
)
from colcon_lf.node_analysis.clang_publish_bounds import (  # noqa: F401
    _SYSTEM_PREFIXES,
    _analyze_callers,
    _analyze_publish_bounds,
)
from colcon_lf.node_analysis.clang_callbacks import (  # noqa: F401
    _analyze_callback_bodies,
    _detect_resets,
    _extract_member_variables,
    _find_main_outside_callbacks,
    _find_out_of_scope_timers,
    _find_thread_action_senders,
    _find_unbound_endpoints,
    _hook_chains_to_base,
    _resolve_action_type_aliases,
    _setup_scope_methods,
)
from colcon_lf.node_analysis.clang_tf2 import (  # noqa: F401
    _scan_tf2,
    _tf2_file_kind,
    _tf2_roots,
    _toolchain_include_dirs,
)


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

_UNRESOLVED_INCLUDE_RE = re.compile(r"^'(?P<header>[^']+)' file not found$")


class UnresolvedIncludeError(Exception):
    """The node class is missing from the parse because of unresolved includes.

    Deliberately not a :class:`RuntimeError`. The graph builder skips a source
    that raises RuntimeError with a log warning, and a launched node hidden by
    a missing header must fail the analysis, not vanish from it.
    """

    def __init__(
        self,
        source_file: str | Path,
        unresolved_includes: list[dict[str, Any]],
        node: str | None = None,
    ) -> None:
        self.source_file = Path(source_file)
        self.unresolved_includes = unresolved_includes
        self.node = node
        who = f"node {node!r}" if node else "node"
        headers = ", ".join(
            f"'{inc['header']}' not found, included from "
            f"{inc['included_from']}:{inc['line']}"
            for inc in unresolved_includes
        )
        super().__init__(
            f"{who} (source {self.source_file}): no ROS2 node class found, "
            f"because of unresolved include(s): {headers}. Make the headers "
            f"reachable (build the package with "
            f"-DCMAKE_EXPORT_COMPILE_COMMANDS=ON, or install them under "
            f"install/<pkg>/include) and re-run colcon lf-analyze."
        )

    def for_node(self, node: str) -> UnresolvedIncludeError:
        """Return the same error naming the launched *node*."""
        return UnresolvedIncludeError(
            self.source_file, self.unresolved_includes, node=node
        )


def _unresolved_includes(tu: Any, cpp_path: Path) -> list[dict[str, Any]]:
    """Return the ``#include`` directives libclang could not resolve.

    Each entry names the header, the file holding the directive (the node's
    own header when that is where the include sits) and its line.
    """
    result: list[dict[str, Any]] = []
    for diag in tu.diagnostics:
        if diag.severity < 3:
            continue
        m = _UNRESOLVED_INCLUDE_RE.match(diag.spelling.strip())
        if m is None:
            continue
        loc = diag.location
        included_from = Path(loc.file.name).resolve() if loc.file else cpp_path
        entry = {
            "header": m.group("header"),
            "included_from": str(included_from),
            "line": loc.line,
        }
        if entry not in result:
            result.append(entry)
    return result


def _preamble_definition_resolver(
    index: Any, cindex: Any, cpp_path: Path, include_flags: list[str],
) -> Callable[[Any], Any | None]:
    """A resolver for the function bodies the preamble-skipping parse dropped.

    :func:`_parse_options` skips every function body in the
    included headers, so a helper defined ``inline`` in a project header (one
    that builds a subscription's options, say) has no visible definition in
    the node's translation unit and ``get_definition()`` returns ``None``.
    The returned callable answers ``get_definition()`` where it is not
    ``None``; otherwise, for a function or method declared in a file, it
    parses the same translation unit once more with every body kept (once
    per ``parse_node`` call, on first use only) and returns the definition
    with the same USR, looked for in the file that declares the function
    first and then in every other non-system file of the unit (a prototype
    in one project header, the ``inline`` body in another), or ``None``.
    System headers are never searched. Cursors
    it returns live in the second translation unit: they can be walked and
    counted, and comparisons with cursors of the first one are false, which
    keeps every use of them conservative (a member of the node class met
    there counts as a foreign function).
    """
    state: dict[str, Any] = {}

    def resolve(ref: Any) -> Any | None:
        from clang.cindex import CursorKind

        defn = ref.get_definition()
        if defn is not None:
            return defn
        if ref.kind not in (CursorKind.FUNCTION_DECL, CursorKind.CXX_METHOD):
            return None
        where = ref.location.file
        usr = ref.get_usr()
        if where is None or not usr:
            return None
        if "tu" not in state:
            try:
                state["tu"] = index.parse(str(cpp_path), args=include_flags, options=0)
            except Exception:
                state["tu"] = None
        tu = state["tu"]
        if tu is None:
            return None
        wanted = where.name
        scopes = (
            CursorKind.NAMESPACE, CursorKind.CLASS_DECL, CursorKind.STRUCT_DECL,
            CursorKind.CLASS_TEMPLATE, CursorKind.LINKAGE_SPEC, CursorKind.UNEXPOSED_DECL,
        )

        def find(cursor: Any, in_file: Callable[[str], bool]) -> Any | None:
            for child in cursor.get_children():
                f = child.location.file
                if f is None or not in_file(f.name):
                    continue
                if (child.kind in (CursorKind.FUNCTION_DECL, CursorKind.CXX_METHOD)
                        and child.is_definition() and child.get_usr() == usr):
                    return child
                if child.kind in scopes:
                    found = find(child, in_file)
                    if found is not None:
                        return found
            return None

        found = find(tu.cursor, lambda name: name == wanted)
        if found is None:
            found = find(tu.cursor, lambda name: not name.startswith(_SYSTEM_PREFIXES))
        return found

    return resolve


def _constructor_definition(class_cursor: Any, tu: Any) -> Any | None:
    """The first constructor of *class_cursor* that has a body, or None."""
    try:
        from clang.cindex import CursorKind
        for cursor in class_cursor.get_children():
            if cursor.kind == CursorKind.CONSTRUCTOR and cursor.is_definition():
                return cursor
        # Not a direct child (defined out of line): walk deeper
        for cursor in _preorder(tu):
            if cursor.kind == CursorKind.CONSTRUCTOR:
                if cursor.semantic_parent == class_cursor and cursor.is_definition():
                    return cursor
    except Exception:
        pass
    return None


def _mark_constructor_publishes(
    publishers: list[PublisherInfo],
    publisher_var_map: dict[str, str],
    roots: list[Any],
    methods: dict[str, Any],
) -> None:
    """Set ``published_in_constructor`` on each publisher the constructor publishes on.

    Walks the constructors in *roots* and the member helpers they call
    (``_setup_scope_methods``), skipping lambda bodies, which run later as
    callbacks. A publish there happens before LF time starts.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return
    by_member = {p.member_variable: p for p in publishers if p.member_variable}
    if not by_member:
        return
    roots = [r for r in roots if r is not None]
    bodies = roots + [methods[m] for m in sorted(_setup_scope_methods(roots, methods))]

    def visit(cursor: Any) -> None:
        for child in cursor.get_children():
            if child.kind == CursorKind.LAMBDA_EXPR:
                continue
            if child.kind == CursorKind.CALL_EXPR and child.spelling == "publish":
                callee = next(iter(child.get_children()), None)
                if callee is not None and callee.kind == CursorKind.MEMBER_REF_EXPR:
                    for tok in _cursor_tokens(callee):
                        if tok in by_member and tok in publisher_var_map:
                            by_member[tok].published_in_constructor = True
                            break
            visit(child)

    for body in bodies:
        visit(body)


def _merge_constructor_walks(walks: list[tuple]) -> tuple:
    """Merge the ``_walk_constructor`` results of a base chain and the node itself, in order."""
    if not walks:
        return ([], [], [], [], [], [], [], [], [], False, None, {}, {}, {})
    lists = [[] for _ in range(9)]
    has_cb = False
    param_cb = None
    maps: list[dict] = [{}, {}, {}]
    for w in walks:
        for i in range(9):
            lists[i].extend(w[i])
        has_cb = has_cb or w[9]
        if w[10] and not param_cb:
            param_cb = w[10]
        for i in range(3):
            maps[i].update(w[11 + i])
    return (*lists, has_cb, param_cb, *maps)


def _compile_variant_issues(
    cpp_path: Path,
    workspace_root: Path,
    target: str | None,
    extra_defines: list[str] | None,
) -> list[dict[str, str]]:
    """RCLLF-H016 facts: executables of one file whose definitions differ and cannot be told apart.

    Empty when the file is compiled one way, or when the executable's own
    compile flags are known (its compile_commands.json entry or the
    ``target_compile_definitions`` of its CMakeLists). Otherwise the file is
    parsed once per distinct set of definitions: ``fatal`` is "1" when those
    parses name different node classes, so a wrong pick would run the wrong
    node.
    """
    variants = _compile_variants(cpp_path, workspace_root)
    if len(set(variants.values())) <= 1:
        return []
    if target is not None and target in variants:
        return []
    if extra_defines is not None:
        return []
    try:
        import clang.cindex as cindex
    except ImportError:
        return []
    classes: set[str | None] = set()
    for tgt in variants:
        flags = _load_include_flags(cpp_path, workspace_root, target=tgt)
        tu = cindex.Index.create().parse(
            str(cpp_path), args=flags, options=_parse_options(cindex))
        found = _find_node_class(tu)
        classes.add(_qualified_class_name(found) if found is not None else None)
    reason = (
        f"{cpp_path.name} is compiled by {len(variants)} executables with different "
        f"definitions ({', '.join(sorted(str(t) for t in variants))}) and the executable "
        "could not be matched to one of them"
    )
    return [{
        "source": cpp_path.name,
        "reason": reason,
        "fatal": "1" if len(classes) > 1 else "0",
    }]


def parse_node(
    cpp_path: str | Path,
    workspace_root: str | Path | None = None,
    target: str | None = None,
    extra_defines: list[str] | None = None,
) -> NodeInfo:
    """Parse a ROS2 C++ node source file and return a :class:`NodeInfo`.

    Results are cached by resolved *cpp_path* — repeated calls for the same
    file return the cached result without re-parsing.

    Parameters
    ----------
    cpp_path:
        Absolute path to the ``.cpp`` source file.
    workspace_root:
        Colcon workspace root (contains ``src/`` and ``build/``).
        Inferred automatically if *None*.
    target:
        The CMake target (executable) the node is analysed for. A source file
        several targets compile is read with that target's compile flags.
    extra_defines:
        ``-DNAME`` words from the target's CMakeLists, used when no
        compile_commands.json entry exists for the target.
    """
    cpp_path = Path(cpp_path).resolve()
    _family_cache.clear()

    try:
        import clang.cindex as cindex
    except ImportError as exc:
        raise RuntimeError(
            "libclang Python bindings not available — "
            "install `libclang` package and ensure libclang.so is on LD_LIBRARY_PATH"
        ) from exc

    if workspace_root is None:
        workspace_root = _infer_workspace_root(cpp_path)
    workspace_root = Path(workspace_root)

    include_flags = _load_include_flags(
        cpp_path, workspace_root, target=target, extra_defines=extra_defines)
    cache_key = (cpp_path, tuple(f for f in include_flags if f.startswith("-D")))
    if cache_key in _parse_node_cache:
        return _parse_node_cache[cache_key]
    compile_variant_issues = _compile_variant_issues(
        cpp_path, workspace_root, target, extra_defines)

    index = cindex.Index.create()
    tu_full = index.parse(
        str(cpp_path),
        args=include_flags,
        options=_parse_options(cindex),
    )

    # Collect fatal/error diagnostics — missing headers cause incomplete AST
    # and lead to empty publisher/subscriber extraction.  We surface these as
    # actionable warnings so the user knows what system package to install.
    parse_warnings: list[str] = []
    for diag in tu_full.diagnostics:
        # Severity: 0=ignored,1=note,2=warning,3=error,4=fatal
        if diag.severity >= 3:
            msg = diag.spelling.strip()
            if msg and msg not in parse_warnings:
                parse_warnings.append(msg)
    unresolved_includes = _unresolved_includes(tu_full, cpp_path)

    class_cursor = _find_node_class(tu_full)
    if class_cursor is None and unresolved_includes:
        raise UnresolvedIncludeError(cpp_path, unresolved_includes)
    if class_cursor is None:
        raise RuntimeError(
            f"No ROS2 node class found in {cpp_path}. "
            "Make sure the file includes rclcpp/rclcpp.hpp and the class "
            "inherits from rclcpp::Node or rclcpp_lifecycle::LifecycleNode."
        )

    # A node whose source only holds main() defines its class in a
    # header, whose function bodies the preamble-skipping parse above dropped.
    # Re-parse in full so the constructor and callbacks can be read.
    if _class_body_lives_elsewhere(class_cursor, tu_full, cpp_path):
        # Members may be defined out of line in another translation unit of
        # the same CMake target (or of a library it links). Resolve them by
        # the class USR; a single defining TU is analysed in place of this one.
        tiers = _target_translation_units(cpp_path, workspace_root)
        defining: list[Path] = []
        checked: list[Path] = []
        for tier in tiers or []:
            fresh = [t for t in tier if t not in checked]
            defining = _tus_defining_members(
                index, cindex, class_cursor, fresh, workspace_root, cpp_path,
            )
            checked += fresh
            if defining:
                break
        other_tus = checked if tiers is not None else None
        if len(defining) == 1:
            result = parse_node(
                defining[0], workspace_root, target=target, extra_defines=extra_defines)
            _parse_node_cache[cache_key] = result
            return result
        if len(defining) > 1:
            raise NodeSourceError(
                f"{_qualified_class_name(class_cursor)} (declared via "
                f"{cpp_path}) has member definitions in {len(defining)} "
                f"translation units ({', '.join(str(d) for d in defining)}). "
                "Staging one node from several source files is not supported; "
                "define the constructor and callbacks in one .cpp file."
            )
        tu_full = index.parse(
            str(cpp_path),
            args=include_flags,
            options=cindex.TranslationUnit.PARSE_DETAILED_PROCESSING_RECORD,
        )
        reparsed = _find_node_class(tu_full)
        if reparsed is not None:
            class_cursor = reparsed
        if not _has_constructor_definition(class_cursor, tu_full):
            raise NodeSourceError(
                f"{_qualified_class_name(class_cursor)} is only declared via "
                f"{cpp_path} and no constructor definition was found in the "
                "class header or in any translation unit of its CMake target "
                f"({_describe_tus(other_tus)}). Generating it would bind no "
                "timers, subscriptions or publishers. Add the .cpp that "
                "defines the class to the executable (or link the library "
                "that holds it), and make sure the package is built with "
                "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON."
            )
    elif _family_lives_in_headers(class_cursor, cpp_path):
        # A workspace base class defined in a header: its constructor body,
        # where its endpoints are created, was dropped by the same
        # preamble-skipping parse. Re-parse in full.
        tu_full = index.parse(
            str(cpp_path),
            args=include_flags,
            options=cindex.TranslationUnit.PARSE_DETAILED_PROCESSING_RECORD,
        )
        reparsed = _find_node_class(tu_full)
        if reparsed is not None:
            class_cursor = reparsed
        _family_cache.clear()

    # A template base (``Echo : EchoBase<Int32>``): analyse the translation
    # unit again with a concrete copy of the base (template_bases.py).
    template_refusals: dict[str, str] = {}
    base_display: dict[str, str] = {}
    _plain_bases, _template_bases = _class_family(class_cursor)
    if _template_bases:
        plan = _plan_template_substitution(
            class_cursor, _plain_bases, _preorder(tu_full))
        template_refusals = dict(plan.refused)
        if plan.unsaved:
            # The copy is written next to the class that names the base. Function
            # bodies of the included headers stay skipped unless the class or a
            # plain base of it lives in a header (then they are needed, as above):
            # a full parse also walks the standard library's bodies.
            in_headers = any(
                c.location.file is None
                or Path(c.location.file.name).resolve() != cpp_path
                for c in [class_cursor, *_plain_bases]
            )
            tu_mono = index.parse(
                str(cpp_path),
                args=include_flags,
                unsaved_files=plan.unsaved,
                options=(
                    cindex.TranslationUnit.PARSE_DETAILED_PROCESSING_RECORD
                    if in_headers else _parse_options(cindex)
                ),
            )
            errors = _template_new_errors(tu_full, tu_mono)
            mono_class = None if errors else _find_node_class(
                tu_mono, skip=frozenset(plan.display))
            if mono_class is not None and (
                    _qualified_class_name(mono_class) == _qualified_class_name(class_cursor)):
                tu_full, class_cursor = tu_mono, mono_class
                base_display = plan.display
                _source_overlay.clear()
                _source_overlay.update(
                    {name: text.encode("utf-8") for name, text in plan.unsaved})
                _family_cache.clear()
            else:
                reason = (
                    f"its concrete copy does not compile ({errors[0]})" if errors
                    else "the node class was not found in its concrete copy"
                )
                for qname in plan.planned:
                    template_refusals.setdefault(qname, reason)
    try:
        result = _analyse_node(
            index, cindex, cpp_path, workspace_root, include_flags, extra_defines,
            compile_variant_issues, tu_full, class_cursor, parse_warnings,
            unresolved_includes, template_refusals, base_display)
    finally:
        _source_overlay.clear()
    _parse_node_cache[cache_key] = result
    return result


def _analyse_node(
    index: Any, cindex: Any, cpp_path: Path, workspace_root: Path,
    include_flags: list[str], extra_defines: Any, compile_variant_issues: Any,
    tu_full: Any, class_cursor: Any, parse_warnings: list[str],
    unresolved_includes: Any, template_refusals: dict[str, str],
    base_display: dict[str, str],
) -> NodeInfo:
    """Extract the NodeInfo of *class_cursor* from translation unit *tu_full*."""
    base_class = _base_class_spelling(class_cursor)
    class_name = class_cursor.spelling

    # ---- Component detection (macro pass — needs preprocessing record) --
    component_class = _extract_component_class(tu_full)
    is_component = component_class is not None

    # ---- Include-directive scan (Phase 5: RCLLF-H003) -------------------
    detected_includes = _scan_detected_includes(tu_full)

    # ---- Explicit take() call scan (T5: RCLLF-R002) ----------
    detected_take_calls = _scan_take_calls(tu_full)

    # ---- ROS-time sleep scan (RCLLF-H008) --------------------
    detected_ros_sleep_calls = _scan_ros_sleep_calls(tu_full)

    # ---- Lifecycle callback detection ----------------------------------
    lifecycle_callbacks: list[str] = []
    try:
        from clang.cindex import CursorKind
        for cursor in _preorder(tu_full):
            if cursor.kind != CursorKind.CXX_METHOD:
                continue
            if cursor.semantic_parent != class_cursor:
                continue
            if cursor.spelling in _LIFECYCLE_METHODS and cursor.is_definition():
                lifecycle_callbacks.append(cursor.spelling)
    except Exception:
        pass

    # ---- Method signatures ---------------------------------------------
    callbacks = _extract_method_signatures(class_cursor, tu_full, cpp_path)

    # ---- Walk constructor body -----------------------------------------
    # A node whose endpoints live in a base class: the workspace bases'
    # constructors run first (most-base first), then the node's own.
    family, template_bases = _class_family(class_cursor)
    constructor_cursor = _constructor_definition(class_cursor, tu_full)
    base_ctors = [
        (b, _constructor_definition(b, tu_full)) for b in family
    ]
    unseen = [
        b for b, c in base_ctors
        if c is None and any(
            ch.kind == cindex.CursorKind.CONSTRUCTOR for ch in b.get_children())
    ]
    if unseen:
        # The base declares a constructor defined in another translation
        # unit: the endpoints it creates cannot be read here.
        raise NodeSourceError(
            f"{_qualified_class_name(class_cursor)} derives from "
            f"{', '.join(_qualified_class_name(b) for b in unseen)}, whose "
            f"constructor is not defined in {cpp_path.name} or the headers it "
            "includes. The endpoints that constructor creates cannot be "
            "analyzed; define the base constructor in its header or in the "
            "node's source file."
        )
    base_ctors = [(b, c) for b, c in base_ctors if c is not None]

    # Gap 1: Collect all class method bodies for helper traversal
    class_method_bodies = _collect_class_method_bodies(class_cursor, tu_full, cpp_path)

    walks = []
    for _base, base_ctor in base_ctors:
        walks.append(_walk_constructor(
            base_ctor, callbacks, class_method_bodies=class_method_bodies))
    if constructor_cursor is not None:
        walks.append(_walk_constructor(
            constructor_cursor, callbacks, class_method_bodies=class_method_bodies))
    (
        publishers, subscribers, timers,
        service_servers, service_clients,
        action_servers, action_clients,
        callback_groups, parameters, has_param_callback, param_callback,
        publisher_var_map, svc_client_var_map, act_client_var_map,
    ) = _merge_constructor_walks(walks)
    # Tag constructor-created resources
    for r in publishers + subscribers + timers + service_servers + service_clients + action_servers + action_clients:
        r.created_in = "constructor"
    _mark_constructor_publishes(
        publishers, publisher_var_map,
        [constructor_cursor, *(c for _b, c in base_ctors)], class_method_bodies,
    )

    # Scan lifecycle methods for resource creation.
    # Lifecycle nodes create publishers/timers in on_configure/on_activate.
    # The gate uses a broad check so it fires even when the header chain can't
    # be fully resolved (e.g. nav2_util::LifecycleNode with missing headers).
    _is_lifecycle = is_lifecycle_base(base_class, lifecycle_callbacks)
    lifecycle_hooks_not_chained: list[str] = []
    if _is_lifecycle and lifecycle_callbacks:
        try:
            from clang.cindex import CursorKind
            for cursor in _preorder(tu_full):
                if cursor.kind != CursorKind.CXX_METHOD:
                    continue
                if cursor.semantic_parent != class_cursor:
                    continue
                if not cursor.is_definition():
                    continue
                if cursor.spelling not in lifecycle_callbacks:
                    continue
                lc_method = cursor.spelling
                # Does this override chain to the base? Only meaningful for the
                # hooks whose base implementation does work.
                if (
                    lc_method in LIFECYCLE_CHAINED_HOOKS
                    and lc_method not in lifecycle_hooks_not_chained
                    and not _hook_chains_to_base(cursor, lc_method)
                ):
                    lifecycle_hooks_not_chained.append(lc_method)
                # Walk this lifecycle method for resource creation
                (
                    lc_pubs, lc_subs, lc_timers,
                    lc_srv_servers, lc_srv_clients,
                    lc_act_servers, lc_act_clients,
                    lc_cbg, lc_params, lc_has_param_cb, lc_param_cb,
                    lc_pub_map, lc_svc_map, lc_act_map,
                ) = _walk_constructor(cursor, callbacks,
                                      class_method_bodies=class_method_bodies)
                # Tag lifecycle-created resources with the method name
                for r in lc_pubs + lc_subs + lc_timers + lc_srv_servers + lc_srv_clients + lc_act_servers + lc_act_clients:
                    r.created_in = lc_method
                publishers.extend(lc_pubs)
                subscribers.extend(lc_subs)
                timers.extend(lc_timers)
                service_servers.extend(lc_srv_servers)
                service_clients.extend(lc_srv_clients)
                action_servers.extend(lc_act_servers)
                action_clients.extend(lc_act_clients)
                callback_groups.extend(lc_cbg)
                parameters.extend(lc_params)
                has_param_callback = has_param_callback or lc_has_param_cb
                if lc_param_cb and not param_callback:
                    param_callback = lc_param_cb
                publisher_var_map.update(lc_pub_map)
                svc_client_var_map.update(lc_svc_map)
                act_client_var_map.update(lc_act_map)
                # Detect .reset() calls — tag matching resources with destroyed_in
                _detect_resets(cursor, lc_method,
                               publishers + subscribers + timers +
                               service_servers + service_clients +
                               action_servers + action_clients)
        except Exception:
            pass

    # A topic held in a member set once from a declared parameter.
    _bind_param_backed_topics(publishers + subscribers, class_cursor, tu_full)

    # The generator needs the qualified type of a lifecycle node's
    # action client, which libclang leaves as the alias when it cannot resolve
    # the interface header.
    _resolve_action_type_aliases(action_clients, class_cursor, tu_full)

    # Tag publishers as lifecycle publishers when the node is a lifecycle node
    if _is_lifecycle:
        for pub in publishers:
            pub.is_lifecycle = True

    # Timers created in a method that is neither the constructor nor a
    # recognized lifecycle hook — facts-only, never generated.
    setup_roots = [constructor_cursor, *(c for _b, c in base_ctors)]
    setup_roots += [
        cur for cur in _preorder(tu_full)
        if cur.kind == cindex.CursorKind.CXX_METHOD and cur.is_definition()
        and cur.spelling in lifecycle_callbacks
        and cur.semantic_parent == class_cursor
    ]
    unbound_timers = _find_out_of_scope_timers(
        tu_full, class_cursor, lifecycle_callbacks,
        scope_roots=setup_roots, methods=class_method_bodies)
    unbound_endpoints = _find_unbound_endpoints(
        tu_full, class_cursor, lifecycle_callbacks, setup_roots, class_method_bodies)
    template_base_endpoints = [
        {
            "base": t.spelling,
            "calls": ", ".join(calls),
            "reason": template_refusals.get(
                _template_qualified_name(t), "its template arguments were not substituted"),
        }
        for t in template_bases
        for calls in [_template_endpoint_calls(t)]
        if calls
    ]
    main_outside_callbacks = _find_main_outside_callbacks(tu_full, class_cursor)

    # tf2_ros use: the library owns the /tf publishers and the
    # listener's subscriptions, so no create_* call is visible. A source scan
    # recognises them; each broadcaster member becomes a publisher on /tf or
    # /tf_static whose sendTransform calls count as publishes, before the
    # callback bodies are analysed.
    tf2_info = None
    if "tf2_ros" in detected_includes:
        from colcon_lf.node_analysis import tf2_scan
        tf2_info = _scan_tf2(index, cindex, cpp_path, include_flags, class_name,
                             workspace_root)
        for br in (tf2_info.broadcasters if tf2_info else []):
            if not br.member or br.member in publisher_var_map:
                continue
            topic = tf2_scan.TF_STATIC_TOPIC if br.static else tf2_scan.TF_TOPIC
            publishers.append(PublisherInfo(
                topic=topic, message_type=tf2_scan.TF_MESSAGE_TYPE,
                member_variable=br.member, created_in="constructor", unconditional=True,
                **(tf2_scan.STATIC_BROADCASTER_QOS if br.static else tf2_scan.BROADCASTER_QOS),
            ))
            publisher_var_map[br.member] = topic

    # Extract member variables and analyze callback bodies
    member_vars = _extract_member_variables(class_cursor)
    _analyze_callback_bodies(
        class_cursor, tu_full, cpp_path,
        publisher_var_map, svc_client_var_map, act_client_var_map,
        member_vars, callbacks,
        action_servers=action_servers,
        action_clients=action_clients,
        service_clients=service_clients,
    )
    lambda_bodies = _synthesize_lambda_callbacks(
        subscribers, timers, callbacks, member_vars,
        publisher_var_map, svc_client_var_map, act_client_var_map,
        service_servers,
    )
    _analyze_callers(class_cursor, tu_full, callbacks, lambda_bodies)
    _analyze_publish_bounds(
        class_cursor, tu_full, publisher_var_map, publishers, callbacks, lambda_bodies,
        _preamble_definition_resolver(index, cindex, cpp_path, include_flags))
    thread_action_senders = _find_thread_action_senders(
        constructor_cursor, class_method_bodies, action_servers)

    # Classify service client call styles by scanning callback method bodies.
    if service_clients:
        try:
            from clang.cindex import CursorKind
            for method_cursor in _preorder(tu_full):
                if method_cursor.kind != CursorKind.CXX_METHOD:
                    continue
                if not _in_family(method_cursor.semantic_parent, class_cursor):
                    continue
                if not method_cursor.is_definition():
                    continue
                style = _classify_service_client_call(method_cursor)
                if style is None:
                    continue
                # Apply to all service clients whose member variable appears in this method
                method_toks = set(_cursor_tokens(method_cursor))
                for cli in service_clients:
                    if cli.call_style is None and cli.member_variable and cli.member_variable in method_toks:
                        cli.call_style = style
        except Exception:
            pass

    # message_filters inputs: the library creates the rclcpp
    # subscription, so no create_subscription call is visible. A source scan
    # recognises two-input ExactTime/ApproximateTime synchronizers and adds
    # one subscription per input with a synthetic callback that carries the
    # synchronizer callback's effects. Unsupported uses land in
    # message_filters.unsupported and are refused by RCLLF-H003.
    message_filters_info = None
    if "message_filters" in detected_includes:
        from colcon_lf.node_analysis import message_filters_scan
        mf_sources = [cpp_path.read_text(errors="replace")]
        mf_files = {os.path.realpath(cpp_path)}
        mf_header = _find_header(cpp_path)
        if mf_header is not None:
            mf_sources.append(mf_header.read_text(errors="replace"))
            mf_files.add(os.path.realpath(mf_header))
        mf = message_filters_scan.scan(mf_sources, class_name)
        message_filters_info = mf.info
        for inp in mf.inputs:
            sync_cb = callbacks.get(inp.sync_callback)
            if sync_cb is None:
                message_filters_info.unsupported.append(
                    f"synchronizer callback {inp.sync_callback} is not a "
                    f"method of {class_name}"
                )
                continue
            merged = dataclasses.replace(sync_cb, name=inp.callback)
            if inp.observer is not None:
                # The observer runs in the same rclcpp callback
                # before the synchronizer (registration order); its reads and
                # writes join the input's reaction, effects are refused.
                obs_cb = callbacks.get(inp.observer)
                why = (f"observer {inp.observer} is not a method of {class_name}"
                       if obs_cb is None else message_filters_scan.observer_refusal(obs_cb))
                if why is not None:
                    message_filters_info.unsupported.append(why)
                    continue
                merged = dataclasses.replace(
                    merged,
                    variables_read=list(dict.fromkeys(
                        obs_cb.variables_read + merged.variables_read)),
                    variables_written=list(dict.fromkeys(
                        obs_cb.variables_written + merged.variables_written)))
            callbacks[inp.callback] = merged
            subscribers.append(SubscriberInfo(
                topic=inp.topic,
                message_type=inp.message_type,
                callback=inp.callback,
                member_variable=inp.member,
                created_in="constructor",
                sync_callback=inp.sync_callback,
                **_mf_input_qos(tu_full, class_cursor, mf_files, inp),
            ))

    # tf2 listener inputs: a TransformListener subscribes /tf and
    # /tf_static in a callback group of its own, spun by tf2's thread. The
    # binding claims both handles (kGroupTf2Listener) and runs the listener's
    # own callback, which feeds the Buffer, inside the input's LF reaction.
    # One synthetic callback with no effects serves both inputs; it lands in
    # the node's default group so it is serialised with the node's callbacks.
    if tf2_info is not None and not tf2_info.refusals:
        from colcon_lf.node_analysis import tf2_scan
        for lst in tf2_info.listeners:
            # tf2_ros creates /tf first, then /tf_static (TransformListener::init).
            for topic, qos in ((tf2_scan.TF_TOPIC, tf2_scan.LISTENER_QOS),
                               (tf2_scan.TF_STATIC_TOPIC, tf2_scan.STATIC_LISTENER_QOS)):
                name = tf2_scan.ingest_callback(lst.member, topic)
                callbacks[name] = CallbackInfo(name=name)
                subscribers.append(SubscriberInfo(
                    topic=topic, message_type=tf2_scan.TF_MESSAGE_TYPE, callback=name,
                    member_variable=lst.member, created_in="constructor",
                    tf2_listener=lst.member, **qos,
                ))

    # Synthesize default MutuallyExclusive callback group for any entity
    # (trigger OR client waitable) that has no explicit group. This matches
    # rclcpp's runtime behavior: every entity created without a callback_group
    # argument joins the node's single default MutuallyExclusive group
    # (node_base_->get_default_callback_group()).
    #
    # Name is "default_group" (not "default") so lf_naming.sanitize_lf_identifier
    # passes it through unchanged — "default" is a C++ reserved word, which the
    # sanitizer rewrites to "default_id", yielding an awkward _DefaultId sub-reactor.
    default_group_members = (
        list(timers) + list(subscribers)
        + list(service_servers) + list(action_servers)
        + list(service_clients) + list(action_clients)
    )
    if any(m.callback_group is None for m in default_group_members):
        callback_groups.append(
            CallbackGroupInfo(name="default_group", type="MutuallyExclusive")
        )
        for m in default_group_members:
            if m.callback_group is None:
                m.callback_group = "default_group"

    # Prefer the ROS name the node actually registers with (the base
    # initializer literal); fall back to the class-derived guess only when the
    # constructor supplies no literal (name passed in as an argument / via
    # NodeOptions). See _ros_node_name_from_constructor.
    _ros_name = _ros_node_name_from_constructor(constructor_cursor)

    result = NodeInfo(
        name=_ros_name
        or class_name.lower().replace("node", "_node").strip("_")
        or class_name,
        class_name=class_name,
        qualified_name=_qualified_class_name(class_cursor),
        package=_guess_package(cpp_path),
        source_file=cpp_path,
        header_file=_find_header(cpp_path),
        base_class=base_class,
        is_component=is_component,
        callbacks=list(callbacks.values()),
        callback_groups=callback_groups,
        timers=timers,
        subscribers=subscribers,
        service_servers=service_servers,
        action_servers=action_servers,
        publishers=publishers,
        service_clients=service_clients,
        action_clients=action_clients,
        parameters=parameters,
        member_variables=member_vars,
        lifecycle_callbacks=lifecycle_callbacks,
        lifecycle_hooks_not_chained=lifecycle_hooks_not_chained,
        has_param_callback=has_param_callback,
        param_callback=param_callback,
        parse_warnings=parse_warnings,
        unresolved_includes=unresolved_includes,
        detected_includes=detected_includes,
        detected_take_calls=detected_take_calls,
        detected_ros_sleep_calls=detected_ros_sleep_calls,
        unbound_timers=unbound_timers,
        message_filters=message_filters_info,
        tf2=tf2_info,
        thread_action_senders=thread_action_senders,
        unbound_endpoints=unbound_endpoints,
        compile_defines=list(extra_defines or []),
        template_base_endpoints=template_base_endpoints,
        main_outside_callbacks=main_outside_callbacks,
        compile_variant_issues=compile_variant_issues,
        base_classes_merged=[base_display.get(b.spelling, b.spelling) for b in family],
    )
    return result
