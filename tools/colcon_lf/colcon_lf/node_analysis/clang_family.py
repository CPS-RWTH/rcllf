# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Node-class discovery for the node analyser: ROS base classes and Nav2
wrappers, the class-family walk, node-class selection, the ROS base and
node name of a class, and qualified class names.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import re
from typing import Any

from colcon_lf.node_analysis.models import (
    LIFECYCLE_BASE_SUBSTRINGS,
)
from colcon_lf.node_analysis.clang_toolchain import _preorder
from colcon_lf.node_analysis.clang_cursors import _cursor_tokens
from colcon_lf.node_analysis.clang_scans import _extract_component_class


# ---------------------------------------------------------------------------
# Class cursor finder
# ---------------------------------------------------------------------------

_ROS_BASE_CLASSES = {
    "rclcpp::Node",
    "rclcpp_lifecycle::LifecycleNode",
    # Simplified spellings that may appear after template stripping
    "Node",
    "LifecycleNode",
}

# Lifecycle base spellings live in models.py, so the parser and generation
# share one definition (generation must ask the same question
# the parser asks, and a drift between the two would be silent).
_LIFECYCLE_BASE_SUBSTRINGS = LIFECYCLE_BASE_SUBSTRINGS
# Substrings that indicate any ROS node base for unresolved forward declarations
_ROS_BASE_SUBSTRINGS = ("::Node", "LifecycleNode")

_LIFECYCLE_METHODS = {
    "on_configure", "on_activate", "on_deactivate",
    "on_cleanup", "on_shutdown", "on_error",
}

# Nav2 wrapper class names that wrap create_publisher / create_subscription.
# Constructor signature: (node_ptr, topic_string, qos[, callbacks...])
_NAV2_PUBLISHER_WRAPPERS = {"TwistPublisher"}


_NAV2_SUBSCRIBER_WRAPPERS = {"TwistSubscriber", "OdomSubscriber"}
# Nav2 action server wrappers (make_unique<SimpleActionServer<T>>(...))
_NAV2_ACTION_SERVER_WRAPPERS = {"SimpleActionServer", "ActionServer"}
# Nav2 declare_parameter helpers (treated identically to declare_parameter)
_NAV2_DECLARE_PARAM_HELPERS = {
    "declare_parameter_if_not_declared",
    "nav2_util::declare_parameter_if_not_declared",
}

# Gap 5: Known message types for Nav2 wrapper classes.
_WRAPPER_MESSAGE_TYPES: dict[str, str] = {
    "TwistPublisher": "geometry_msgs::msg::Twist",
    "TwistSubscriber": "geometry_msgs::msg::Twist",
    "OdomSubscriber": "nav_msgs::msg::Odometry",
}


def _inherits_from_ros_node(
    cursor: Any,
    cache: dict[str, bool],
    depth: int = 0,
) -> bool:
    """Check if *cursor* (a CLASS_DECL) transitively inherits from a ROS2 node base.

    Walks up the inheritance chain via ``base.type.get_declaration()``.
    Results are cached by cursor USR (Unified Symbol Resolution) to avoid
    repeated walks.  Recursion is limited to 10 levels.
    """
    if depth > 10:
        return False
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return False

    usr = cursor.get_usr() if cursor.get_usr else ""
    if usr and usr in cache:
        return cache[usr]

    result = False
    for child in cursor.get_children():
        if child.kind != CursorKind.CXX_BASE_SPECIFIER:
            continue
        base_name = child.type.spelling if child.type else ""
        base_clean = re.sub(r"<.*>", "", base_name).strip()
        if base_clean in _ROS_BASE_CLASSES:
            result = True
            break
        # Check for aliased base names (e.g. lc::LifecycleNode for rclcpp_lifecycle)
        if any(s in base_clean for s in _ROS_BASE_SUBSTRINGS):
            result = True
            break
        # Resolve the base class declaration and check recursively
        base_decl = child.type.get_declaration() if child.type else None
        # ``Base<T>`` is an implicit specialization that carries no bases of
        # its own; the template the specifier names does.
        tmpl = next(
            (c for c in child.get_children() if c.kind == CursorKind.TEMPLATE_REF),
            None,
        )
        if tmpl is not None and tmpl.referenced is not None:
            base_decl = tmpl.referenced
        if base_decl is not None and base_decl.kind in (
            CursorKind.CLASS_DECL, CursorKind.STRUCT_DECL,
            CursorKind.CLASS_TEMPLATE,
        ):
            if base_decl.is_definition():
                if _inherits_from_ros_node(base_decl, cache, depth + 1):
                    result = True
                    break

    if usr:
        cache[usr] = result
    return result


_SYSTEM_FILE_PREFIXES = ("/opt/", "/usr/")


def _is_workspace_cursor(cursor: Any) -> bool:
    """Whether *cursor* is declared in a file outside the installed system trees."""
    loc = cursor.location.file
    return loc is not None and not loc.name.startswith(_SYSTEM_FILE_PREFIXES)


def _base_specs(cursor: Any) -> list[tuple[Any, bool]]:
    """``(base declaration, is_template)`` for each direct base of a class cursor.

    A base written ``EchoBase<Msg>`` is an implicit specialization whose
    declaration libclang reports without its own bases; the base specifier's
    TEMPLATE_REF child names the template, which is what the walk needs.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    out: list[tuple[Any, bool]] = []
    for child in cursor.get_children():
        if child.kind != CursorKind.CXX_BASE_SPECIFIER:
            continue
        tmpl = next(
            (c for c in child.get_children() if c.kind == CursorKind.TEMPLATE_REF),
            None,
        )
        decl = None
        if tmpl is not None:
            decl = tmpl.referenced
        elif child.type is not None:
            decl = child.type.get_declaration()
        if decl is None or decl.kind not in (
            CursorKind.CLASS_DECL, CursorKind.STRUCT_DECL, CursorKind.CLASS_TEMPLATE,
        ):
            continue
        is_template = tmpl is not None or decl.kind == CursorKind.CLASS_TEMPLATE
        out.append((decl, is_template))
    return out


def _class_family(
    class_cursor: Any, depth: int = 0,
) -> tuple[list[Any], list[Any]]:
    """The workspace bases of a node class, most-base first, and its template bases.

    Bases declared in the installed ROS trees (``rclcpp::Node`` and friends)
    are neither: their code is the runtime's. A template base is returned
    apart: its constructor cannot be walked as a template, so parse_node
    analyses a concrete copy of it (template_bases.py) or refuses it
    (RCLLF-H015); its own bases are still part of the family.
    """
    bases: list[Any] = []
    templates: list[Any] = []
    if depth > 10:
        return bases, templates
    for decl, is_template in _base_specs(class_cursor):
        if not _is_workspace_cursor(decl):
            continue
        definition = decl if decl.is_definition() else decl.get_definition()
        if definition is None:
            continue
        sub_bases, sub_templates = _class_family(definition, depth + 1)
        for b in sub_bases:
            if b not in bases:
                bases.append(b)
        for t in sub_templates:
            if t not in templates:
                templates.append(t)
        if is_template:
            if definition not in templates:
                templates.append(definition)
        elif definition not in bases:
            bases.append(definition)
    return bases, templates


_family_cache: dict[int, list[Any]] = {}


def _in_family(parent: Any, class_cursor: Any) -> bool:
    """Whether *parent* is the node class or one of its workspace base classes."""
    if parent is None:
        return False
    if parent == class_cursor:
        return True
    fam = _family_cache.get(class_cursor.hash)
    if fam is None:
        fam = _class_family(class_cursor)[0]
        _family_cache[class_cursor.hash] = fam
    return any(parent == b for b in fam)


_ENDPOINT_CREATE_CALLS = frozenset({
    "create_publisher", "create_subscription", "create_service", "create_client",
    "create_generic_publisher", "create_generic_subscription",
    "create_wall_timer", "create_timer",
})


def _template_endpoint_calls(template: Any) -> list[str]:
    """The ``create_*`` calls in a template base's constructors.

    A token scan: libclang does not resolve a call on a dependent ``this``.
    Methods the constructor names are scanned too (one level), so a
    ``setup()`` helper counts.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    ctor_tokens: list[str] = []
    methods: dict[str, list[str]] = {}
    for child in template.get_children():
        if child.kind == CursorKind.CONSTRUCTOR:
            ctor_tokens += _cursor_tokens(child)
        elif child.kind in (CursorKind.CXX_METHOD, CursorKind.FUNCTION_TEMPLATE):
            methods[child.spelling] = _cursor_tokens(child)
    scanned = list(ctor_tokens)
    for name, toks in methods.items():
        if name in ctor_tokens:
            scanned += toks
    found: list[str] = []
    for tok in scanned:
        if tok in _ENDPOINT_CREATE_CALLS and tok not in found:
            found.append(tok)
    return found


def _main_node_class_names(tu: Any) -> list[str]:
    """Class names ``main()`` of the primary file builds with ``make_shared``/``make_unique``.

    In order of appearance. These name the node class an executable runs,
    ahead of the scoring heuristic of ``_find_node_class``.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    main_file = tu.spelling
    names: list[str] = []
    for top in tu.cursor.get_children():
        if top.kind != CursorKind.FUNCTION_DECL or top.spelling != "main":
            continue
        if not top.is_definition():
            continue
        if top.location.file is None or top.location.file.name != main_file:
            continue
        for call in top.walk_preorder():
            if call.kind != CursorKind.CALL_EXPR:
                continue
            if call.spelling not in ("make_shared", "make_unique"):
                continue
            for ref in call.walk_preorder():
                if ref.kind == CursorKind.TYPE_REF:
                    name = re.sub(r"^(class|struct)\s+", "", ref.spelling).strip()
                    if name and name not in names:
                        names.append(name)
    return names


def _find_node_class(tu: Any, skip: frozenset[str] = frozenset()) -> Any | None:
    """Return the most-derived CLASS_DECL that inherits from a ROS2 node base.

    Collects all matching classes in the translation unit. The class
    ``main()`` builds with ``make_shared`` or the component registration names
    wins when it is a candidate; otherwise the most-derived one (last
    definition in source order, which is typically the concrete node class
    rather than a utility base wrapper) is picked. A class template is never
    the answer while a concrete class exists.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None

    cache: dict[str, bool] = {}
    candidates: list[Any] = []

    for cursor in _preorder(tu):
        if cursor.kind not in (
            CursorKind.CLASS_DECL, CursorKind.STRUCT_DECL,
            CursorKind.CLASS_TEMPLATE,
        ):
            continue
        if not cursor.is_definition():
            continue
        if cursor.spelling in skip:
            # The concrete copy of a template base (template_bases.py).
            continue
        if _inherits_from_ros_node(cursor, cache):
            candidates.append(cursor)

    if not candidates:
        return None

    concrete = [c for c in candidates if c.kind != CursorKind.CLASS_TEMPLATE]
    if concrete:
        candidates = concrete
    hints = _main_node_class_names(tu)
    component = _extract_component_class(tu)
    if component:
        hints.append(component)
    for hint in hints:
        short = hint.rsplit("::", 1)[-1]
        named = [c for c in candidates if c.spelling == short]
        if len(named) > 1:
            named = [c for c in named if _qualified_class_name(c).endswith(hint)] or named
        if named:
            return named[-1]

    # Score candidates to pick the most-concrete node class.
    # Prefer classes defined in the main source file over those pulled in via
    # headers, and penalise names that look like internal/iterator types.
    main_file = tu.spelling  # path of the primary source file
    _INTERNAL_NAMES = ("iterator", "value", "detail", "impl", "helper", "base")
    _SYSTEM_PREFIXES = ("/opt/", "/usr/")

    def _score(c: Any) -> int:
        score = 0
        loc = c.location.file
        # A class from the main file or a workspace header beats one from an
        # installed ROS header: rclcpp_lifecycle::LifecycleNode itself is a
        # candidate whenever its definition is visible (it won
        # over helper_method_example's HelperNode).
        if loc and (loc.name == main_file or not loc.name.startswith(_SYSTEM_PREFIXES)):
            score += 2
        try:
            from clang.cindex import CursorKind
            for child in c.get_children():
                if child.kind == CursorKind.CONSTRUCTOR and child.is_definition():
                    score += 1
                    break
        except Exception:
            pass
        name_lower = c.spelling.lower()
        if not name_lower.endswith("node") and any(s in name_lower for s in _INTERNAL_NAMES):
            score -= 2
        return score

    # Among candidates with the highest score, pick the last in source order.
    best_score = max(_score(c) for c in candidates)
    best = [c for c in candidates if _score(c) == best_score]
    return best[-1]


def _find_ros_base(class_cursor: Any, depth: int = 0) -> str:
    """Walk up the inheritance chain to find the ultimate ROS2 base class name.

    Returns the canonical name (e.g. ``"rclcpp_lifecycle::LifecycleNode"``) when
    found, or the closest resolvable approximation when headers are missing.
    """
    if depth > 10:
        return ""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return ""
    for child in class_cursor.get_children():
        if child.kind != CursorKind.CXX_BASE_SPECIFIER:
            continue
        base_name = child.type.spelling if child.type else ""
        base_clean = re.sub(r"<.*>", "", base_name).strip()
        if base_clean in _ROS_BASE_CLASSES:
            return base_clean
        # Check for aliased base names (e.g. lc::LifecycleNode)
        if any(s in base_clean for s in _LIFECYCLE_BASE_SUBSTRINGS):
            return "rclcpp_lifecycle::LifecycleNode"
        if "::Node" in base_clean or base_clean == "Node":
            return "rclcpp::Node"
        base_decl = child.type.get_declaration() if child.type else None
        tmpl = next(
            (c for c in child.get_children() if c.kind == CursorKind.TEMPLATE_REF),
            None,
        )
        if tmpl is not None and tmpl.referenced is not None:
            base_decl = tmpl.referenced
        if base_decl is not None and base_decl.kind in (
            CursorKind.CLASS_DECL, CursorKind.STRUCT_DECL,
            CursorKind.CLASS_TEMPLATE,
        ):
            if base_decl.is_definition():
                result = _find_ros_base(base_decl, depth + 1)
                if result:
                    return result
    return ""


def _base_class_spelling(class_cursor: Any) -> str:
    """Return the ROS2 base class spelling, walking up the inheritance chain.

    Falls back to a direct-base-name heuristic when ``_find_ros_base`` cannot
    resolve the full chain (e.g. missing nav2_util headers).
    """
    result = _find_ros_base(class_cursor)
    if result:
        return result
    # Heuristic fallback: inspect the direct base class name
    try:
        from clang.cindex import CursorKind
        for child in class_cursor.get_children():
            if child.kind != CursorKind.CXX_BASE_SPECIFIER:
                continue
            base_name = child.type.spelling if child.type else ""
            base_clean = re.sub(r"<.*>", "", base_name).strip()
            if any(s in base_clean for s in _LIFECYCLE_BASE_SUBSTRINGS):
                return "rclcpp_lifecycle::LifecycleNode"
            if "::Node" in base_clean or base_clean in ("Node", "rclcpp::Node"):
                return "rclcpp::Node"
    except Exception:
        pass
    return ""


def _ros_node_name_from_constructor(constructor_cursor: Any) -> str | None:
    """Return the ROS node name from the ``Node(...)`` base initializer.

    A node's runtime identity is the string literal it passes to its
    ``rclcpp::Node`` / ``rclcpp_lifecycle::LifecycleNode`` base constructor
    (``: Node("action_client")``), which is what shows up as
    ``rcl_node_init.node_name`` in a trace. Deriving it from the class name
    instead is only ever a guess, and a wrong guess silently breaks
    trace-to-model resolution in lf_eval.

    Only the *base initializer* is inspected — not the constructor body — so
    unrelated string literals (topic names, parameter names, log messages)
    cannot be mistaken for the node name. Returns ``None`` when no literal is
    present, which is the legitimate case for a node that takes its name as a
    constructor argument or from ``NodeOptions``; the caller then falls back to
    the class-derived guess.
    """
    if constructor_cursor is None:
        return None
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None

    try:
        for child in constructor_cursor.get_children():
            # Skip the constructor body outright — a literal in there is a
            # topic/parameter/log string, never the node name. Base and member
            # initializers are the cursor's non-COMPOUND_STMT expression
            # children; libclang wraps each in an UNEXPOSED_EXPR, so the
            # CALL_EXPR naming the base class sits *inside* the child rather
            # than being the child itself.
            if child.kind == CursorKind.COMPOUND_STMT:
                continue
            if child.kind not in (CursorKind.UNEXPOSED_EXPR, CursorKind.CALL_EXPR):
                continue

            for node_call in child.walk_preorder():
                if node_call.kind != CursorKind.CALL_EXPR:
                    continue
                spelling = (node_call.spelling or "").strip()
                base_clean = re.sub(r"<.*>", "", spelling).strip().split("::")[-1]
                # Member initializers (count_(0)) and the implicit
                # std::basic_string conversion around the literal are not the
                # base-class call we want.
                if base_clean not in ("Node", "LifecycleNode"):
                    continue
                for desc in node_call.walk_preorder():
                    if desc.kind != CursorKind.STRING_LITERAL:
                        continue
                    tokens = _cursor_tokens(desc)
                    if not tokens:
                        continue
                    raw = tokens[0]
                    if raw.startswith('"') and raw.endswith('"'):
                        raw = raw[1:-1]
                    raw = raw.strip()
                    # The first literal in the base initializer is the node
                    # name; anything after it (namespace, options) is not.
                    return raw or None
    except Exception:
        return None
    return None


def _qualified_class_name(cursor: Any) -> str:
    """Return ``ns::Outer::Cls`` for a class cursor from its semantic parents.

    Read from the AST, never guessed from the package name.  Anonymous
    namespaces are skipped (the name is not spellable from another scope).
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return cursor.spelling
    parts = [cursor.spelling]
    parent = cursor.semantic_parent
    while parent is not None and parent.kind != CursorKind.TRANSLATION_UNIT:
        if parent.spelling:
            parts.append(parent.spelling)
        parent = parent.semantic_parent
    return "::".join(reversed(parts))
