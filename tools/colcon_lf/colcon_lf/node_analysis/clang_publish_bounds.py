# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Publish bounds per callback for the node analyser: publish sites, their
count and exactness, deadline handlers and caller analysis.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import re
from collections import Counter
from typing import Any, Callable

from colcon_lf.node_analysis.models import (
    CallbackInfo,
    PublisherInfo,
)
from colcon_lf.node_analysis.clang_toolchain import _preorder
from colcon_lf.node_analysis.clang_cursors import _callback_form, _cursor_tokens, _outer_namespace
from colcon_lf.node_analysis.clang_scans import _PUBLISH_CALL_NAMES
from colcon_lf.node_analysis.clang_family import _in_family
from colcon_lf.node_analysis.clang_constructor import _is_thread_container_insert


# ---------------------------------------------------------------------------
# Publish bounds per callback (W3 slice S3)
# ---------------------------------------------------------------------------

_LOOP_KIND_NAMES = ("FOR_STMT", "WHILE_STMT", "DO_STMT", "CXX_FOR_RANGE_STMT")
_GOTO_KIND_NAMES = ("GOTO_STMT", "INDIRECT_GOTO_STMT")


class _PublishCount:
    """Publish call sites reachable from one function body, per topic.

    ``counts`` holds topics whose sites all run at most once per call,
    ``unbounded`` topics with a site in a loop or a nested lambda (reason per
    topic). ``everything`` is set when no count of the body can be trusted
    (goto, recursion, a publish on a publisher the analyzer cannot name, a
    member helper without a visible body, an escape). ``escape`` is set when
    a call the analyzer does not follow receives ``this``, a publisher or a
    publishing callable: that callee can publish from any callback, so the
    whole class loses its bounds. ``serialized_unnamed`` is set by a
    serialized publish on a publisher the analyzer cannot name.
    """

    def __init__(self) -> None:
        self.counts: dict[str, int] = {}
        self.unbounded: dict[str, str] = {}
        self.serialized: set[str] = set()
        self.everything: str | None = None
        self.escape: str | None = None
        self.serialized_unnamed: str | None = None

    def anything(self) -> bool:
        """True when the body may publish at all."""
        return bool(self.counts or self.unbounded or self.everything or self.escape
                    or self.serialized_unnamed)

    def add(self, topic: str, n: int, looped: str | None) -> None:
        if looped is not None:
            self.unbounded.setdefault(topic, looped)
        else:
            self.counts[topic] = self.counts.get(topic, 0) + n

    def merge(self, other: "_PublishCount", looped: str | None) -> None:
        for topic, n in other.counts.items():
            self.add(topic, n, looped)
        for topic, why in other.unbounded.items():
            self.unbounded.setdefault(topic, why)
        self.serialized |= other.serialized
        if other.everything and not self.everything:
            self.everything = other.everything
        self.escape = self.escape or other.escape
        self.serialized_unnamed = self.serialized_unnamed or other.serialized_unnamed

    def bounds(self, topics: list[str]) -> tuple[dict[str, int | None], dict[str, str]]:
        """``(publish_bounds, publish_unbounded)`` over the counted and the *topics*."""
        bounds: dict[str, int | None] = {}
        why: dict[str, str] = {}
        for topic in sorted(set(self.counts) | set(self.unbounded) | set(topics)):
            if self.everything:
                bounds[topic], why[topic] = None, self.everything
            elif topic in self.unbounded:
                bounds[topic], why[topic] = None, self.unbounded[topic]
            elif topic in self.counts:
                bounds[topic] = self.counts[topic]
            else:
                # Used (publishers_used) but no counted call site: unknown.
                bounds[topic], why[topic] = None, "publish call site not counted"
        return bounds, why


def _publish_call_topic(call: Any, publisher_var_map: dict[str, str]) -> tuple[bool, str | None]:
    """``(is_publish, topic)`` for a CALL_EXPR. Same token rule as publishers_used."""
    from clang.cindex import CursorKind

    if call.spelling not in _PUBLISH_CALL_NAMES:
        return False, None
    callee = next(iter(call.get_children()), None)
    if callee is None or callee.kind != CursorKind.MEMBER_REF_EXPR:
        return False, None
    for tok in _cursor_tokens(callee):
        if tok in publisher_var_map:
            return True, publisher_var_map[tok]
    ref = call.referenced
    parent = getattr(ref, "semantic_parent", None) if ref is not None else None
    if parent is not None and "Publisher" in (parent.spelling or ""):
        return True, None
    return False, None


def _is_serialized_publish(call: Any) -> bool:
    """True when the called ``publish`` overload takes a serialized message."""
    ref = call.referenced
    if ref is None:
        return False
    try:
        arg_types = [a.type.spelling for a in ref.get_arguments()]
    except Exception:
        return False
    return any("SerializedMessage" in t or "serialized_message" in t for t in arg_types)


# Callees in these namespaces never publish on the node's publishers behind
# the analyzer's back (rclcpp's own publish calls are counted as sites).
_TRUSTED_NAMESPACES = frozenset({"rclcpp", "rclcpp_lifecycle", "rcl", "rmw", "rcutils"})
# Calls that only wrap or forward a value: the wrapped value escapes where the
# result goes, not into the wrapper itself.
_PASS_THROUGH_CALLS = frozenset({
    "bind", "bind_front", "bind_back", "ref", "cref", "move", "forward", "mem_fn",
})
# Thread spawns: the callable runs on a new thread, never inside a callback
# dispatch, and the binding keys a publish's origin by the dispatch on the
# publishing thread (corr_runtime.cpp), so it adds nothing to any burst.
_THREAD_SPAWN_CALLS = frozenset({"thread", "jthread", "async"})
# message_filters calls of the admitted synchronizer form (see check_call).
_MESSAGE_FILTERS_TRUSTED_CALLS = frozenset({"subscribe", "registerCallback", "registerDropCallback"})
_PUBLISHER_TYPE_RE = re.compile(r"\brclcpp(?:_lifecycle)?::\w*Publisher(?:Base)?\b")
_RCL_NODE_TYPE_RE = re.compile(r"\brclcpp(?:_lifecycle)?::(?:Node|LifecycleNode)\b")
_SYSTEM_PREFIXES = ("/usr/", "/opt/")


def _in_system_header(cursor: Any) -> bool:
    loc = cursor.location.file
    return loc is None or loc.name.startswith(_SYSTEM_PREFIXES)


def _type_reaches(t: Any, node_re: re.Pattern, depth: int = 0) -> str | None:
    """What of the node a value of type *t* can reach: a publisher, the node, or None.

    Pointers, references, template arguments (through the canonical spelling)
    and the fields of project structs (two levels deep) are seen through.
    """
    from clang.cindex import CursorKind, TypeKind

    canon = t.get_canonical()
    spelling = canon.spelling
    if _PUBLISHER_TYPE_RE.search(spelling):
        return "a publisher"
    if node_re.search(spelling) or _RCL_NODE_TYPE_RE.search(spelling):
        return "the node"
    if depth >= 2:
        return None
    while canon.kind in (TypeKind.POINTER, TypeKind.LVALUEREFERENCE, TypeKind.RVALUEREFERENCE):
        canon = canon.get_pointee().get_canonical()
    decl = canon.get_declaration()
    if decl is None or decl.kind not in (CursorKind.STRUCT_DECL, CursorKind.CLASS_DECL):
        return None
    if _in_system_header(decl):
        return None
    for field_cursor in decl.get_children():
        if field_cursor.kind == CursorKind.FIELD_DECL:
            why = _type_reaches(field_cursor.type, node_re, depth + 1)
            if why:
                return f"{why} (field {decl.spelling}::{field_cursor.spelling})"
    return None


_FUNCTION_KINDS = ("CXX_METHOD", "FUNCTION_DECL", "CONSTRUCTOR", "DESTRUCTOR",
                   "FUNCTION_TEMPLATE", "CONVERSION_FUNCTION")


def _strip_expr(c: Any) -> Any:
    """*c* without the implicit casts and parentheses around it."""
    while c.kind.name in ("UNEXPOSED_EXPR", "PAREN_EXPR"):
        kids = list(c.get_children())
        if len(kids) != 1:
            break
        c = kids[0]
    return c


def _is_plain_assignment(c: Any) -> bool:
    """Whether the BINARY_OPERATOR *c* is ``=`` (not ``==``, ``+`` and so on)."""
    kids = list(c.get_children())
    if len(kids) != 2:
        return False
    end = kids[0].extent.end.offset
    for tok in c.get_tokens():
        if tok.extent.start.offset >= end:
            return tok.spelling == "="
    return False


def _outside_storage(target: Any) -> str | None:
    """Where storing into the expression *target* keeps a value beyond the frame.

    None for a member of the node reached through ``this`` (the node keeps
    it) and for a plain local or by-value parameter (gone with the frame).
    A global, a static, a reference, a pointer target or anything the
    analyzer does not recognise keeps it outside the node, where any code
    can publish through it.
    """
    from clang.cindex import CursorKind, StorageClass, TypeKind

    c = _strip_expr(target)
    if c.kind == CursorKind.MEMBER_REF_EXPR:
        kids = list(c.get_children())
        if not kids:
            return None  # implicit this
        base = _strip_expr(kids[0])
        if base.kind == CursorKind.CXX_THIS_EXPR:
            return None
        if base.type.get_canonical().kind == TypeKind.POINTER:
            return f"the target of {base.spelling or 'a pointer'}"
        return _outside_storage(base)
    ref = c.referenced if c.kind == CursorKind.DECL_REF_EXPR else (
        c if c.kind == CursorKind.VAR_DECL else None)
    if ref is not None:
        if ref.type.get_canonical().kind in (TypeKind.LVALUEREFERENCE, TypeKind.RVALUEREFERENCE):
            return f"the reference {ref.spelling}"
        if ref.kind == CursorKind.PARM_DECL:
            return None
        if ref.kind == CursorKind.VAR_DECL:
            if ref.storage_class == StorageClass.STATIC or (
                    ref.semantic_parent is None
                    or ref.semantic_parent.kind.name not in _FUNCTION_KINDS):
                return f"the global or static {ref.spelling}"
            return None
    return f"the storage at line {c.location.line}"


def _count_publish_sites(
    body: Any,
    class_cursor: Any,
    publisher_var_map: dict[str, str],
    _stack: tuple[str, ...] = (),
) -> _PublishCount:
    """Count the publish call sites of *body* (a method or lambda cursor).

    A site in a loop or in a lambda nested in *body* has no bound. A call to a
    member function of the node class is followed, its sites count once per
    call site of the helper. A call to any other function with a visible body
    outside the system headers is followed too, without the publisher names:
    the node's publishers have other names there, so any publish in it gives
    no bound. Every call outside the class is also safe only when nothing it
    receives reaches the node, since the callee may keep it and publish from
    another callback: ``this``, a publisher, the node through a pointer or a
    struct field, a member function pointer or a lambda that publishes make
    it an escape, and the class loses every bound. rclcpp, rcl, rmw and
    rcutils callees are trusted, and so are the values wrapped in the
    arguments of such a call.
    """
    from clang.cindex import CursorKind

    result = _PublishCount()
    usr = body.get_usr() or f"{body.spelling}@{body.location.line}"
    stack = (*_stack, usr)
    class_name = class_cursor.type.get_canonical().spelling
    node_re = re.compile(rf"(?<![\w:]){re.escape(class_name)}\b")

    def escape_of(arg: Any) -> str | None:
        """What of the node the argument expression *arg* hands to its callee."""
        kind = arg.kind
        if kind == CursorKind.CXX_THIS_EXPR:
            return "this"
        if kind == CursorKind.LAMBDA_EXPR:
            inner = _count_publish_sites(arg, class_cursor, publisher_var_map, stack)
            if inner.anything():
                return f"a lambda that publishes (line {arg.location.line})"
            return None
        if kind in (CursorKind.DECL_REF_EXPR, CursorKind.MEMBER_REF_EXPR):
            ref = arg.referenced
            if (kind == CursorKind.DECL_REF_EXPR and ref is not None
                    and ref.kind == CursorKind.CXX_METHOD and _in_family(ref.semantic_parent, class_cursor)):
                defn = ref.get_definition()
                if ref.get_usr() in stack or defn is None or _count_publish_sites(
                        defn, class_cursor, publisher_var_map, stack).anything():
                    return f"member function {ref.spelling}"
                return None
            why = _type_reaches(arg.type, node_re)
            if why:
                return why
            if ref is not None and ref.kind == CursorKind.VAR_DECL and "lambda at" in ref.type.spelling:
                for d in ref.get_children():
                    if d.kind == CursorKind.LAMBDA_EXPR:
                        return escape_of(d)
            return None
        if kind == CursorKind.CALL_EXPR:
            ref = arg.referenced
            if ref is not None and _outer_namespace(ref) in _TRUSTED_NAMESPACES:
                # An rclcpp handle (a timer holding a bound callback): rclcpp
                # owns the callable, and its calls are trusted.
                return None
            if ref is not None and ref.spelling in _THREAD_SPAWN_CALLS and _outer_namespace(ref) == "std":
                return None  # a thread or a future: its callable runs off any dispatch
            why = _type_reaches(arg.type, node_re)
            if why:
                return why
            if ref is None or not (ref.spelling in _PASS_THROUGH_CALLS
                                   or ref.kind == CursorKind.CONSTRUCTOR):
                # Another call: its own arguments are checked where it is walked.
                return None
        for child in arg.get_children():
            why = escape_of(child)
            if why:
                return why
        return None

    def check_call(c: Any, ref: Any, line: int) -> None:
        name = ref.spelling if ref is not None else (c.spelling or "an unnamed callee")
        if ref is not None and ref.spelling in _PASS_THROUGH_CALLS:
            return
        if (ref is not None and ref.spelling in _MESSAGE_FILTERS_TRUSTED_CALLS
                and _outer_namespace(ref) == "message_filters"):
            # The admitted synchronizer form
            # (message_filters_scan.py) hands the node to Subscriber::subscribe
            # only to create the input subscription, and registerCallback
            # stores a callable the library calls synchronously inside that
            # input's rclcpp callback, which the analysis models as the
            # <cb>_via_<member> subscription callbacks. registerDropCallback
            # stores the ExactTime drop callable, also run inside that input
            # callback. A drop callback that publishes is still counted as a
            # publishing callback of the node, which has no reaction of its
            # own, so its edge stays refused (publisher_callback_kind). Every other form is
            # refused by RCLLF-H003, so neither call can publish from
            # anywhere else.
            return
        if (ref is not None and ref.spelling in _THREAD_SPAWN_CALLS
                and _outer_namespace(ref) == "std"):
            return
        if _is_thread_container_insert(c):
            return  # a thread built in place: its callable runs off any dispatch
        if _PUBLISHER_TYPE_RE.search(c.type.get_canonical().spelling):
            return  # a publisher copy, alias or move: tracked where it is passed on
        try:
            args = list(c.get_arguments()) if ref is not None else list(c.get_children())
        except Exception:
            args = list(c.get_children())
        if name == "operator=" and args and any(
                d.kind == CursorKind.MEMBER_REF_EXPR for d in args[0].walk_preorder()) and next(
                d for d in args[0].walk_preorder()
                if d.kind == CursorKind.MEMBER_REF_EXPR).spelling == "deadline_callback":
            return  # a deadline handler: folded into its subscription callback
        for arg in args:
            why = escape_of(arg)
            if why:
                reason = f"call to {name} at line {line} receives {why}"
                result.escape = result.escape or reason
                result.everything = result.everything or reason
                return

    def check_store(target: Any, value: Any, line: int) -> None:
        """An assignment or a static initializer: the stored value may escape."""
        why = escape_of(value)
        where = why and _outside_storage(target)
        if where:
            reason = f"assignment at line {line} stores {why} in {where}"
            result.escape = result.escape or reason
            result.everything = result.everything or reason

    def walk(c: Any, looped: str | None, trusted_arg: bool) -> None:
        kind = c.kind.name
        line = c.location.line
        if c.kind == CursorKind.BINARY_OPERATOR and _is_plain_assignment(c):
            lhs, rhs = c.get_children()
            check_store(lhs, rhs, line)
        elif (c.kind == CursorKind.VAR_DECL and c.storage_class.name == "STATIC"):
            init = [d for d in c.get_children() if d.kind.is_expression()]
            if init:
                check_store(c, init[-1], line)
        elif (c.kind == CursorKind.CALL_EXPR and c.spelling == "operator="
              and c.referenced is not None):
            args = list(c.get_arguments())
            if len(args) == 2:
                check_store(args[0], args[1], line)
        child_trusted = trusted_arg and kind in ("UNEXPOSED_EXPR", "PAREN_EXPR")
        if kind in _LOOP_KIND_NAMES:
            looped = looped or f"loop at line {line}"
        elif kind in _GOTO_KIND_NAMES and not result.everything:
            result.everything = f"goto at line {line}"
        elif c.kind == CursorKind.LAMBDA_EXPR:
            looped = looped or f"lambda at line {line}"
        elif c.kind == CursorKind.CALL_EXPR:
            is_publish, topic = _publish_call_topic(c, publisher_var_map)
            if is_publish:
                if topic is None:
                    result.everything = result.everything or (
                        f"publish on a publisher the analyzer cannot name at line {line}")
                    if _is_serialized_publish(c):
                        result.serialized_unnamed = result.serialized_unnamed or (
                            f"serialized publish on a publisher the analyzer cannot name "
                            f"at line {line}")
                else:
                    result.add(topic, 1, looped)
                    if _is_serialized_publish(c):
                        result.serialized.add(topic)
            else:
                ref = c.referenced
                callable_ref = ref is not None and ref.kind in (
                    CursorKind.CXX_METHOD, CursorKind.FUNCTION_DECL, CursorKind.CONSTRUCTOR,
                    CursorKind.FUNCTION_TEMPLATE, CursorKind.CONVERSION_FUNCTION)
                defn = ref.get_definition() if callable_ref else None
                if callable_ref and ref.kind == CursorKind.CXX_METHOD and _in_family(ref.semantic_parent, class_cursor):
                    if ref.get_usr() in stack:
                        result.everything = result.everything or (
                            f"recursive call of {ref.spelling} at line {line}")
                    elif defn is None:
                        result.everything = result.everything or (
                            f"member {ref.spelling} called at line {line} has no visible body")
                    else:
                        result.merge(
                            _count_publish_sites(defn, class_cursor, publisher_var_map, stack),
                            looped and f"{looped} (through {ref.spelling})",
                        )
                elif callable_ref and _outer_namespace(ref) in _TRUSTED_NAMESPACES:
                    child_trusted = True
                elif (callable_ref and ref.kind == CursorKind.CXX_METHOD
                      and "lambda at" in ref.semantic_parent.type.spelling):
                    pass  # calls a lambda: its body is walked where it is written
                elif trusted_arg and (ref is None or ref.kind == CursorKind.CONSTRUCTOR
                                      or ref.spelling in _PASS_THROUGH_CALLS):
                    child_trusted = True  # wraps a value handed to a trusted callee
                else:
                    if defn is not None and not _in_system_header(defn):
                        if defn.get_usr() in stack:
                            result.everything = result.everything or (
                                f"recursive call of {ref.spelling} at line {line}")
                        else:
                            result.merge(
                                _count_publish_sites(defn, class_cursor, {}, stack),
                                looped and f"{looped} (through {ref.spelling})",
                            )
                    # Followed or not, the callee may keep what it receives
                    # and publish through it from another callback.
                    check_call(c, ref, line)
        for child in c.get_children():
            walk(child, looped, child_trusted)

    for child in body.get_children():
        walk(child, None, False)
    return result


def _deadline_handler_bodies(
    sub_call: Any,
    owner: Any,
    class_cursor: Any,
    members: list[Any],
    definition_of: Callable[[Any], Any | None] | None = None,
) -> tuple[list[Any], str | None]:
    """Bodies of the requested-deadline-missed handler of one create_subscription.

    Returns ``(bodies, unresolved)``. The options argument is followed when it
    names a local variable of *owner* (the creating method), a field of the
    node class (searched in every member, *members*) or calls a function
    whose definition is visible. *definition_of* resolves a callee to its
    definition; the default is the cursor's own ``get_definition()``, and
    ``parse_node`` passes a resolver that also finds the bodies the
    preamble-skipping parse dropped (a helper defined in a header).
    There, an assignment to
    ``event_callbacks.deadline_callback`` of a lambda or of
    ``std::bind(&Class::method, ...)`` gives the handler. Options with no such
    assignment give no handler. Anything the analyzer cannot follow (a
    parameter, a global, an opaque initializer, options handed to another
    call, a handler that is neither form) sets *unresolved*: the handler may
    publish, so the callback's bounds become unknown.
    """
    from clang.cindex import CursorKind

    if definition_of is None:
        def definition_of(ref: Any) -> Any | None:
            return ref.get_definition()

    children = list(sub_call.get_children())
    if len(children) < 5:
        return [], None
    opts = children[4]
    line = sub_call.location.line

    def strip(c: Any) -> Any:
        while c.kind in (CursorKind.UNEXPOSED_EXPR, CursorKind.PAREN_EXPR,
                         CursorKind.UNARY_OPERATOR):
            kids = list(c.get_children())
            if len(kids) != 1:
                break
            c = kids[0]
        return c

    def init_scope(expr: Any, what: str) -> tuple[Any | None, str | None]:
        """``(scope, unresolved)`` for the initializer *expr* of the options *what*."""
        expr = strip(expr)
        ref = expr.referenced if expr.kind == CursorKind.CALL_EXPR else None
        if ref is not None and ref.kind == CursorKind.CONSTRUCTOR:
            args = list(expr.get_arguments())
            if not args:
                return None, None  # default constructed: no handler yet
            if len(args) == 1:
                return init_scope(args[0], what)  # a copy or a move
        if ref is not None and ref.kind in (CursorKind.FUNCTION_DECL, CursorKind.CXX_METHOD):
            defn = definition_of(ref)
            if defn is not None:
                return defn, None
        return None, (f"{what} is initialized at line {expr.location.line} from an expression "
                      "the analyzer cannot follow")

    def passed_on(scope: Any, var: Any) -> str | None:
        """A call in *scope* other than create_subscription that receives *var* itself."""
        for c in scope.walk_preorder():
            if c.kind != CursorKind.CALL_EXPR or c.spelling == "create_subscription":
                continue
            try:
                args = list(c.get_arguments())
            except Exception:
                continue
            for arg in args:
                a = strip(arg)
                if a.kind == CursorKind.CALL_EXPR and a.referenced is not None and (
                        a.referenced.kind == CursorKind.CONSTRUCTOR):
                    kids = list(a.get_arguments())
                    a = strip(kids[0]) if len(kids) == 1 else a
                if a.kind in (CursorKind.DECL_REF_EXPR, CursorKind.MEMBER_REF_EXPR) and a.referenced == var:
                    return (f"subscription options {var.spelling} are passed to {c.spelling} "
                            f"at line {c.location.line}")
        return None

    scopes: list[tuple[Any, Any]] = []  # (function body to search, variable or field, or None)
    for desc in opts.walk_preorder():
        kind = desc.kind
        if kind not in (CursorKind.DECL_REF_EXPR, CursorKind.MEMBER_REF_EXPR, CursorKind.CALL_EXPR):
            continue
        ref = desc.referenced
        if ref is None:
            return [], f"options of create_subscription at line {line} cannot be resolved"
        if kind == CursorKind.CALL_EXPR and ref.kind == CursorKind.CONSTRUCTOR:
            if not list(desc.get_arguments()):
                return [], None  # rclcpp::SubscriptionOptions(): no handler
            continue  # a copy or conversion: the copied options are further down
        if kind == CursorKind.DECL_REF_EXPR and ref.kind == CursorKind.VAR_DECL and ref.semantic_parent == owner:
            scopes.append((owner, ref))
            for init in ref.get_children():
                if init.kind.is_expression():
                    scope, why = init_scope(init, f"options variable {ref.spelling}")
                    if why:
                        return [], why
                    if scope is not None:
                        scopes.append((scope, None))
            why = passed_on(owner, ref)
            if why:
                return [], why
            break
        if (kind == CursorKind.MEMBER_REF_EXPR and ref.kind == CursorKind.FIELD_DECL
                and _in_family(ref.semantic_parent, class_cursor)):
            for init in ref.get_children():
                if init.kind.is_expression():
                    scope, why = init_scope(init, f"options field {ref.spelling}")
                    if why:
                        return [], why
                    if scope is not None:
                        scopes.append((scope, None))
            for method in members:
                scopes.append((method, ref))
                why = passed_on(method, ref)
                if why:
                    return [], why
                if method.kind != CursorKind.CONSTRUCTOR:
                    continue
                kids = list(method.get_children())
                for i, kid in enumerate(kids[:-1]):  # member initializer list
                    if kid.kind == CursorKind.MEMBER_REF and kid.referenced == ref:
                        scope, why = init_scope(kids[i + 1], f"options field {ref.spelling}")
                        if why:
                            return [], why
                        if scope is not None:
                            scopes.append((scope, None))
            break
        if kind == CursorKind.CALL_EXPR and ref.kind in (CursorKind.FUNCTION_DECL, CursorKind.CXX_METHOD):
            defn = definition_of(ref)
            if defn is None:
                return [], (f"options of create_subscription at line {line} come from "
                            f"{ref.spelling}, which has no visible body")
            scopes.append((defn, None))
            break
        return [], (f"options of create_subscription at line {line} name {ref.spelling}, "
                    "which is not a local variable or a field of the node class")

    bodies: list[Any] = []
    for scope, var in scopes:
        for c in scope.walk_preorder():
            if c.kind not in (CursorKind.CALL_EXPR, CursorKind.BINARY_OPERATOR):
                continue
            kids = list(c.get_children())
            if len(kids) < 2:
                continue
            lhs = kids[0]
            lhs_refs = [d for d in lhs.walk_preorder() if d.kind == CursorKind.MEMBER_REF_EXPR]
            if not lhs_refs or lhs_refs[0].spelling != "deadline_callback":
                continue
            if var is not None and not any(
                    d.kind in (CursorKind.DECL_REF_EXPR, CursorKind.MEMBER_REF_EXPR)
                    and d.referenced == var
                    for d in lhs.walk_preorder()):
                continue
            found = False
            for rhs in kids[1:]:
                for d in rhs.walk_preorder():
                    if d.kind == CursorKind.LAMBDA_EXPR:
                        bodies.append(d)
                        found = True
                        break
                    if (d.kind in (CursorKind.DECL_REF_EXPR, CursorKind.MEMBER_REF_EXPR)
                            and d.referenced is not None
                            and d.referenced.kind == CursorKind.CXX_METHOD
                            and _in_family(d.referenced.semantic_parent, class_cursor)
                            and d.referenced.get_definition() is not None):
                        bodies.append(d.referenced.get_definition())
                        found = True
                        break
                if found:
                    break
            if not found:
                return [], (f"deadline handler assigned at line {c.location.line} is not a "
                            "lambda or a member function of the node class")
    return bodies, None


def _analyze_callers(
    class_cursor: Any,
    tu: Any,
    callbacks: dict[str, CallbackInfo],
    lambda_bodies: dict[str, Any] | None = None,
) -> None:
    """Fill ``callers`` and fold a member helper's publishes into its callers.

    A callback that publishes through a member helper publishes
    from its own invocation, so the helper's topics join the callback's
    ``publishers_used`` (transitively, as a lambda callback already folds the
    member functions it calls). ``callers`` lets the generator attribute a
    helper's publishes to the reactions that call it. It is set only where
    the caller set is closed: a private, non-virtual method of a class with
    no friend and a visible definition of every method it declares. A use of
    the method that is not a direct call (``&Node::helper`` bound or passed
    on) is recorded as a ``<...>`` caller, so the helper is never taken to
    run only inside its callers.
    """
    try:
        from clang.cindex import AccessSpecifier, CursorKind
    except ImportError:
        return
    lambda_bodies = lambda_bodies or {}

    def extent(c: Any) -> tuple:
        return (c.extent.start.offset, c.extent.end.offset)

    lambda_names = {extent(c): name for name, c in lambda_bodies.items()}
    own_kinds = (CursorKind.CXX_METHOD, CursorKind.CONSTRUCTOR, CursorKind.DESTRUCTOR)

    def own_method(ref: Any) -> bool:
        return (ref is not None and ref.kind == CursorKind.CXX_METHOD
                and _in_family(ref.semantic_parent, class_cursor))

    calls: dict[str, set[str]] = {}  # caller -> member functions it calls
    callers: dict[str, set[str]] = {}  # member function -> its callers
    called: Counter = Counter()  # (caller, callee) -> direct calls
    used: Counter = Counter()  # (caller, callee) -> references

    def visit(cursor: Any, owner: str) -> None:
        for child in cursor.get_children():
            inner = owner
            if child.kind == CursorKind.LAMBDA_EXPR:
                inner = lambda_names.get(extent(child)) or f"<lambda in {owner}>"
            elif child.kind == CursorKind.CALL_EXPR and own_method(child.referenced):
                name = child.referenced.spelling
                calls.setdefault(owner, set()).add(name)
                callers.setdefault(name, set()).add(owner)
                called[(owner, name)] += 1
            elif child.kind in (CursorKind.MEMBER_REF_EXPR, CursorKind.DECL_REF_EXPR) and own_method(
                    child.referenced):
                used[(owner, child.referenced.spelling)] += 1
            visit(child, inner)

    complete = True
    for decl in class_cursor.get_children():
        if decl.kind == CursorKind.FRIEND_DECL:
            complete = False
        elif decl.kind in (*own_kinds, CursorKind.FUNCTION_TEMPLATE):
            if decl.get_definition() is None and not (
                decl.is_pure_virtual_method() or decl.is_default_method()
                or getattr(decl, "is_deleted_method", lambda: False)()
            ):
                complete = False
    for method in _preorder(tu):
        if (method.kind not in own_kinds or not _in_family(method.semantic_parent, class_cursor)
                or not method.is_definition()):
            continue
        owner = method.spelling if method.kind == CursorKind.CXX_METHOD else f"<{method.kind.name.lower()}>"
        visit(method, owner)
    for (owner, name), n in used.items():
        if n > called[(owner, name)]:
            callers.setdefault(name, set()).add(f"<used, not called, in {owner}>")

    for name, cb_info in callbacks.items():
        ref = next((m for m in class_cursor.get_children()
                    if m.kind == CursorKind.CXX_METHOD and m.spelling == name), None)
        closed = (complete and ref is not None and ref.access_specifier == AccessSpecifier.PRIVATE
                  and not ref.is_virtual_method())
        cb_info.callers = sorted(callers.get(name, set())) if closed else None

    changed = True
    while changed:
        changed = False
        for owner, callees in calls.items():
            caller = callbacks.get(owner)
            if caller is None:
                continue
            topics = set(caller.publishers_used)
            for callee in callees:
                if callee in callbacks:
                    topics |= set(callbacks[callee].publishers_used)
            if topics != set(caller.publishers_used):
                caller.publishers_used = sorted(topics)
                changed = True


def _analyze_publish_bounds(
    class_cursor: Any,
    tu: Any,
    publisher_var_map: dict[str, str],
    publishers: list[PublisherInfo],
    callbacks: dict[str, CallbackInfo],
    lambda_bodies: dict[str, Any] | None = None,
    definition_of: Callable[[Any], Any | None] | None = None,
) -> None:
    """Fill ``publish_bounds``, ``missing_handler_publishers`` and ``serialized_publish``.

    W3 slice S3: the burst bound k of a correspondence edge is
    proven here when every publish call site of the edge's publisher in the
    callback runs at most once per invocation. A deadline handler's
    publishes are folded into its subscription callback: the binding runs the
    handler instead of the callback in the drain reaction, so the bound is the
    larger of the two counts, never their sum. *lambda_bodies* maps the
    synthesized name of a lambda callback to its lambda cursor.
    *definition_of* is handed to :func:`_deadline_handler_bodies`.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return
    lambda_bodies = lambda_bodies or {}

    def extent(c: Any) -> tuple:
        return (c.extent.start.offset, c.extent.end.offset)

    lambda_names = {extent(c): name for name, c in lambda_bodies.items()}

    members = [
        c for c in _preorder(tu)
        if c.kind in (CursorKind.CXX_METHOD, CursorKind.CONSTRUCTOR)
        and _in_family(c.semantic_parent, class_cursor) and c.is_definition()
    ]
    serialized: set[str] = set()
    escape: str | None = None
    serialized_unnamed: str | None = None
    for method in members:
        count = _count_publish_sites(method, class_cursor, publisher_var_map)
        serialized |= count.serialized
        escape = escape or count.escape
        serialized_unnamed = serialized_unnamed or count.serialized_unnamed
        cb_info = callbacks.get(method.spelling) if method.kind == CursorKind.CXX_METHOD else None
        if cb_info is not None:
            cb_info.publish_bounds, cb_info.publish_unbounded = count.bounds(cb_info.publishers_used)
    for name, body in lambda_bodies.items():
        count = _count_publish_sites(body, class_cursor, publisher_var_map)
        serialized |= count.serialized
        escape = escape or count.escape
        serialized_unnamed = serialized_unnamed or count.serialized_unnamed
        cb_info = callbacks[name]
        cb_info.publish_bounds, cb_info.publish_unbounded = count.bounds(cb_info.publishers_used)

    def unknown(cb_info: CallbackInfo, why: str) -> None:
        topics = set(cb_info.publishers_used) | set(cb_info.publish_bounds)
        cb_info.publish_bounds = {t: None for t in sorted(topics)}
        cb_info.publish_unbounded = {t: why for t in sorted(topics)}

    for method in members:
        for call in method.walk_preorder():
            if call.kind != CursorKind.CALL_EXPR or call.spelling != "create_subscription":
                continue
            children = list(call.get_children())
            form, found = _callback_form(children[3] if len(children) >= 4 else None)
            cb_name = found if form == "method" else (
                lambda_names.get(extent(found)) if form == "lambda" else None)
            cb_info = callbacks.get(cb_name) if cb_name else None
            if cb_info is None:
                continue
            handlers, unresolved = _deadline_handler_bodies(
                call, method, class_cursor, members, definition_of)
            if unresolved:
                unknown(cb_info, f"deadline handler: {unresolved}")
                continue
            for handler in handlers:
                count = _count_publish_sites(handler, class_cursor, publisher_var_map)
                serialized |= count.serialized
                if count.everything:
                    unknown(cb_info, f"deadline handler: {count.everything}")
                h_bounds, h_why = count.bounds([])
                for topic, n in h_bounds.items():
                    if topic not in cb_info.missing_handler_publishers:
                        cb_info.missing_handler_publishers.append(topic)
                    if topic not in cb_info.publishers_used:
                        cb_info.publishers_used = sorted({*cb_info.publishers_used, topic})
                    have = cb_info.publish_bounds.get(topic, 0)
                    if topic in cb_info.publish_bounds and have is None:
                        continue
                    if n is None:
                        cb_info.publish_bounds[topic] = None
                        cb_info.publish_unbounded[topic] = f"deadline handler: {h_why[topic]}"
                    else:
                        cb_info.publish_bounds[topic] = max(have, n)
                cb_info.missing_handler_publishers.sort()

    if escape:
        # The callee that received the node can publish from any callback.
        for cb_info in callbacks.values():
            unknown(cb_info, f"the node escapes: {escape}")
    for pub in publishers:
        # A serialized publish on a publisher the analyzer cannot name may be
        # on any of the node's publishers.
        if pub.topic in serialized or serialized_unnamed:
            pub.serialized_publish = True
