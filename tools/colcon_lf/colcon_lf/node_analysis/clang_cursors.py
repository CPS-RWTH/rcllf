# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Cursor-level readers for the node analyser: tokens, string literals,
topic-name expressions, parameter-backed topic fields, callback forms,
free-timer arguments, template arguments and enclosing namespaces.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import re
from typing import Any

from colcon_lf.node_analysis.clang_toolchain import _preorder


# ---------------------------------------------------------------------------
# Token helpers (libclang)
# ---------------------------------------------------------------------------

def _cursor_tokens(cursor: Any) -> list[str]:
    """Return the raw spelling of all tokens in a cursor's extent."""
    try:
        return [t.spelling for t in cursor.get_tokens()]
    except Exception:
        return []


def _first_string_literal(cursor: Any) -> str | None:
    """Return the first STRING_LITERAL descendant value of a CALL_EXPR cursor.

    Uses walk_preorder so it handles arbitrarily nested implicit casts and
    UNEXPOSED_EXPR wrappers that libclang inserts around string arguments.
    Stops at the first non-MEMBER_REF_EXPR child to avoid reading the method
    name itself.

    Also handles ``constexpr`` / ``const char[]`` variables: if no inline
    string literal is found, looks for a DECL_REF_EXPR pointing to a VAR_DECL
    and extracts the string from the variable's initializer.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None
    # Skip the first child (MEMBER_REF_EXPR = the method reference "create_publisher")
    # and search remaining subtree for the first string literal.
    children = list(cursor.get_children())
    search_roots = children[1:] if len(children) > 1 else children
    for root in search_roots:
        for desc in root.walk_preorder():
            if desc.kind == CursorKind.STRING_LITERAL:
                tokens = _cursor_tokens(desc)
                if tokens:
                    raw = tokens[0]
                    if raw.startswith('"') and raw.endswith('"'):
                        return raw[1:-1]
                    return raw

    # Fallback: look for a DECL_REF_EXPR pointing to a constexpr/const variable
    first_var_name: str | None = None
    for root in search_roots:
        for desc in root.walk_preorder():
            if desc.kind == CursorKind.DECL_REF_EXPR:
                ref = desc.referenced
                if ref is not None and ref.kind == CursorKind.VAR_DECL:
                    result = _string_from_var_decl(ref)
                    if result is not None:
                        return result
                    # Remember the variable name for the placeholder fallback
                    if first_var_name is None:
                        first_var_name = desc.spelling or None
    # Last resort: use the variable name as a placeholder so the topic is
    # visible in output even when it's determined at runtime via parameters.
    if first_var_name:
        return f"${{{first_var_name}}}"
    return None


# Cursor kinds that may legitimately appear in the subtree of a *lone* string
# literal argument: libclang wraps string arguments in implicit casts and
# unexposed expressions, and a ``std::string`` parameter adds a constructor
# call around the literal. Anything outside this set means the topic argument
# expression does more than name one literal string.
_LITERAL_WRAPPER_KINDS = frozenset({
    "STRING_LITERAL",
    "UNEXPOSED_EXPR",
    "PAREN_EXPR",
    "CSTYLE_CAST_EXPR",
    "CXX_STATIC_CAST_EXPR",
    "CXX_CONST_CAST_EXPR",
    "CXX_FUNCTIONAL_CAST_EXPR",
    # std::string / rclcpp::Node's const std::string & parameter
    "CALL_EXPR",
    "CXX_CONSTRUCT_EXPR",
    "CXX_TEMPORARY_OBJECT_EXPR",
    "CXX_BIND_TEMPORARY_EXPR",
    "MATERIALIZE_TEMPORARY_EXPR",
    "TYPE_REF",
    "NAMESPACE_REF",
    "TEMPLATE_REF",
    "DECL_REF_EXPR",  # names std::string / operator overloads, see below
})

# Kinds that unambiguously prove the expression computes the name rather than
# naming a literal: string concatenation, ternaries, member/array access,
# ``std::to_string`` results, lambdas, etc.
_DYNAMIC_MARKER_KINDS = frozenset({
    "BINARY_OPERATOR",
    "COMPOUND_ASSIGNMENT_OPERATOR",
    "CONDITIONAL_OPERATOR",
    "MEMBER_REF_EXPR",
    "ARRAY_SUBSCRIPT_EXPR",
    "LAMBDA_EXPR",
    "UNARY_OPERATOR",
    "INTEGER_LITERAL",
    "FLOATING_LITERAL",
})


def classify_topic_expression(
    kinds: list[str],
    *,
    literal_count: int,
    referenced_var_names: list[str],
    resolved_const_count: int = 0,
) -> tuple[bool, str]:
    """Decide whether a topic-argument expression resolves to one static name.

    Pure function over already-extracted facts so it is unit-testable without
    libclang (the caller does the AST walking).

    Parameters
    ----------
    kinds:
        ``CursorKind.name`` for every cursor in the topic argument's subtree,
        in pre-order.
    literal_count:
        How many ``STRING_LITERAL`` cursors the subtree contains. Note that a
        C++ adjacent-literal concatenation (``"a" "b"``) is a *single*
        STRING_LITERAL cursor, so >1 means genuinely separate operands.
    referenced_var_names:
        Names of ``DECL_REF_EXPR`` cursors referencing a variable/field whose
        value could **not** be resolved statically.
    resolved_const_count:
        How many ``DECL_REF_EXPR`` cursors reference a ``constexpr`` /
        ``const char[]`` variable whose initializer *was* resolved (by
        ``_string_from_var_decl``). Such a reference is as good as an inline
        literal: ``_first_string_literal`` returns the real name for it, so it
        must not be reported as dynamic even though ``literal_count`` is 0 —
        the literal lives in the *declaration's* subtree, not the call's.

    Returns
    -------
    (is_dynamic, reason)
        ``is_dynamic`` is True when the expression is *not* a lone resolvable
        string literal — the RCLLF-H004 condition. ``reason`` is a short
        human-readable classification used in warning/diagnostic text
        (``""`` when not dynamic).
    """
    # A resolved const reference counts as a literal for every check below.
    effective_literals = literal_count + resolved_const_count
    # Structural markers first: they name the *shape* of the computation
    # (BINARY_OPERATOR, CONDITIONAL_OPERATOR, ...), which is a more useful
    # reason string than a bare literal count.
    for kind in kinds:
        if kind in _DYNAMIC_MARKER_KINDS:
            return True, f"computed expression ({kind})"
    if effective_literals > 1:
        return True, "multiple string literals (concatenation)"
    if effective_literals == 0:
        if referenced_var_names:
            return True, f"variable reference ('{referenced_var_names[0]}')"
        return True, "no string literal in the argument expression"
    # Exactly one literal and no dynamic markers — but an *unresolved* variable
    # reference alongside it still means the name is composed at runtime
    # (e.g. a helper call `make_name(prefix_, "suffix")`).
    if referenced_var_names:
        return True, f"string literal combined with variable '{referenced_var_names[0]}'"
    unknown = [k for k in kinds if k not in _LITERAL_WRAPPER_KINDS]
    if unknown:
        return True, f"unexpected node in topic expression ({unknown[0]})"
    return False, ""


def _topic_argument_roots(cursor: Any) -> list[Any]:
    """Return the subtree roots ``_first_string_literal`` searches for *cursor*.

    Mirrors ``_first_string_literal``'s "skip the first child (the
    MEMBER_REF_EXPR naming the method)" rule so the classifier sees exactly the
    same cursors the extractor does.
    """
    children = list(cursor.get_children())
    return children[1:] if len(children) > 1 else children


def _classify_topic_argument(cursor: Any, arg_index: int = 0) -> tuple[bool, str]:
    """Classify a pub/sub CALL_EXPR's topic argument via :func:`classify_topic_expression`.

    ``arg_index`` is the zero-based position of the topic among the call's
    arguments: 0 for ``create_publisher(topic, ...)``, 1 for the Nav2 wrapper
    constructors ``make_unique<TwistPublisher>(node, topic, ...)``.

    Returns ``(is_dynamic, reason)``. Fails *safe* (not dynamic) when libclang
    is unavailable, so behaviour outside a parsing environment is unchanged.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return False, ""

    kinds: list[str] = []
    literal_count = 0
    resolved_const_count = 0
    referenced_var_names: list[str] = []
    # Only the topic argument subtree names the topic; the node, QoS and
    # callback arguments around it are irrelevant (and full of dynamic-looking
    # nodes).
    roots = _topic_argument_roots(cursor)
    if len(roots) <= arg_index:
        return True, "no arguments"
    for desc in roots[arg_index].walk_preorder():
        name = desc.kind.name
        kinds.append(name)
        if desc.kind == CursorKind.STRING_LITERAL:
            literal_count += 1
        elif desc.kind == CursorKind.DECL_REF_EXPR:
            ref = desc.referenced
            if ref is not None and ref.kind == CursorKind.VAR_DECL:
                # A resolvable constexpr/const char[] initializer is as good as
                # an inline literal — that is exactly what _first_string_literal
                # resolves, so it must not be reported as dynamic.
                if _string_from_var_decl(ref) is None:
                    referenced_var_names.append(desc.spelling or "<unnamed>")
                else:
                    resolved_const_count += 1
            elif ref is not None and ref.kind == CursorKind.FIELD_DECL:
                referenced_var_names.append(desc.spelling or "<unnamed>")
    return classify_topic_expression(
        kinds,
        literal_count=literal_count,
        referenced_var_names=referenced_var_names,
        resolved_const_count=resolved_const_count,
    )


def _topic_argument_literal(cursor: Any, arg_index: int = 0) -> str | None:
    """Return the name the topic argument at *arg_index* spells, or None.

    Same rules as ``_first_string_literal`` (inline literal first, then a
    resolvable constant, then the ``${var}`` placeholder), but searched only in
    the argument :func:`_classify_topic_argument` classifies. Searching the
    whole call took ``"base"`` from ``get_node("base")`` in a Nav2 wrapper call
    and a log string from a subscription callback.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None
    roots = _topic_argument_roots(cursor)
    if len(roots) <= arg_index:
        return None
    root = roots[arg_index]
    for desc in root.walk_preorder():
        if desc.kind == CursorKind.STRING_LITERAL:
            tokens = _cursor_tokens(desc)
            if tokens:
                raw = tokens[0]
                if raw.startswith('"') and raw.endswith('"'):
                    return raw[1:-1]
                return raw
    first_var_name: str | None = None
    for desc in root.walk_preorder():
        if desc.kind == CursorKind.DECL_REF_EXPR:
            ref = desc.referenced
            if ref is not None and ref.kind == CursorKind.VAR_DECL:
                result = _string_from_var_decl(ref)
                if result is not None:
                    return result
                if first_var_name is None:
                    first_var_name = desc.spelling or None
    if first_var_name:
        return f"${{{first_var_name}}}"
    return None


def _unwrap_expr(cursor: Any) -> Any:
    """Strip implicit casts, parentheses and copy/move constructions around an expression."""
    from clang.cindex import CursorKind
    while True:
        children = list(cursor.get_children())
        if len(children) != 1:
            return cursor
        if cursor.kind in (CursorKind.UNEXPOSED_EXPR, CursorKind.PAREN_EXPR):
            cursor = children[0]
            continue
        ref = cursor.referenced if cursor.kind == CursorKind.CALL_EXPR else None
        if ref is not None and ref.kind == CursorKind.CONSTRUCTOR:
            cursor = children[0]
            continue
        return cursor


def _topic_argument_field(cursor: Any, arg_index: int = 0) -> Any | None:
    """The FIELD_DECL when the topic argument is exactly one member of ``this``, else None.

    ``create_subscription(twin_topic_, ...)`` names a member, so the
    topic is the member's value, which ``_param_backed_fields`` may tie to a
    declared parameter.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None
    roots = _topic_argument_roots(cursor)
    if len(roots) <= arg_index:
        return None
    expr = _unwrap_expr(roots[arg_index])
    ref = expr.referenced if expr.kind == CursorKind.MEMBER_REF_EXPR else None
    if ref is None or ref.kind != CursorKind.FIELD_DECL:
        return None
    base = [_unwrap_expr(c) for c in expr.get_children()]
    if any(b.kind != CursorKind.CXX_THIS_EXPR for b in base):
        return None
    return ref


# Operators on a std::string that leave their left operand unchanged.
_READONLY_OPERATORS = frozenset({
    "operator==", "operator!=", "operator<", "operator>", "operator<=", "operator>=",
    "operator+", "operator<<",
})


def _binds_mutably(callee: Any, index: int) -> bool:
    """Whether argument *index* of a call to *callee* may be written through.

    True for a non-const lvalue or an rvalue reference parameter (a move), and
    whenever the callee or its parameter is unknown.
    """
    from clang.cindex import TypeKind
    if callee is None:
        return True
    params = list(callee.get_arguments())
    if index >= len(params):
        return False  # a C variadic argument is passed by value
    t = params[index].type
    if t.kind == TypeKind.RVALUEREFERENCE:
        return True
    return t.kind == TypeKind.LVALUEREFERENCE and not t.get_pointee().is_const_qualified()


def _field_use(stack: list[Any], ref_cursor: Any) -> tuple[bool, Any | None]:
    """Classify one MEMBER_REF_EXPR of a field: ``(is_write, assigned_expression)``.

    *stack* holds the ancestors of *ref_cursor*, innermost last. Only a use
    proven to leave the member unchanged is a read; every other use, including
    one this function does not recognise (a cast, a conditional operator), is
    a write. Only a plain ``=`` or a member initializer names the assigned
    expression.
    """
    from clang.cindex import CursorKind, TypeKind
    child, i = ref_cursor, len(stack) - 1
    while i >= 0 and stack[i].kind in (CursorKind.UNEXPOSED_EXPR, CursorKind.PAREN_EXPR):
        child, i = stack[i], i - 1
    if i < 0:
        return True, None
    parent = stack[i]
    if parent.kind == CursorKind.CONSTRUCTOR:
        # Member initializer: the MEMBER_REF is followed by its initializer.
        siblings = list(parent.get_children())
        pos = next((n for n, s in enumerate(siblings) if s == child), None)
        if pos is not None and pos + 1 < len(siblings):
            return True, siblings[pos + 1]
        return True, None
    if parent.kind == CursorKind.MEMBER_REF_EXPR:
        method = parent.referenced
        is_const = method is not None and method.kind == CursorKind.CXX_METHOD \
            and method.is_const_method()
        return (not is_const), None
    if parent.kind == CursorKind.CALL_EXPR:
        args = list(parent.get_arguments())
        index = next((n for n, a in enumerate(args) if a == child), None)
        if index is None:
            return True, None
        op = parent.spelling
        if op.startswith("operator"):
            if index == 0:
                if op == "operator=" and len(args) == 2:
                    return True, args[1]
                return op not in _READONLY_OPERATORS, None
            callee = parent.referenced
            if callee is not None and callee.kind == CursorKind.CXX_METHOD:
                index -= 1  # the object is the member operator's implicit argument
            return _binds_mutably(callee, index), None
        return _binds_mutably(parent.referenced, index), None
    by_value = (TypeKind.LVALUEREFERENCE, TypeKind.RVALUEREFERENCE, TypeKind.POINTER)
    if parent.kind == CursorKind.VAR_DECL:
        # A copy is a read; any reference may later be written through (a const_cast).
        return parent.type.kind in by_value, None
    if parent.kind == CursorKind.RETURN_STMT:
        # Returned by value from the method itself (not from a lambda in it): a copy.
        returns_copy = (stack and stack[0].kind == CursorKind.CXX_METHOD
                        and stack[0].result_type.kind not in by_value
                        and not any(c.kind == CursorKind.LAMBDA_EXPR for c in stack))
        return not returns_copy, None
    return True, None


def _declared_string_parameter(expr: Any) -> str | None:
    """The name of ``declare_parameter<std::string>("name", ...)`` when *expr* is exactly that call."""
    from clang.cindex import CursorKind
    call = _unwrap_expr(expr)
    if call.kind != CursorKind.CALL_EXPR or call.spelling != "declare_parameter":
        return None
    name = _first_string_literal(call)
    if not name:
        return None
    type_arg = _get_template_arg_type(call) or ""
    if "string" not in type_arg:
        children = list(call.get_children())
        default = _extract_literal_value(children[2]) if len(children) >= 3 else None
        if not isinstance(default, str):
            return None
    return name


def _cursor_flag(cursor: Any, name: str) -> bool | None:
    """``cursor.<name>()``, or None when this libclang binding lacks the query."""
    query = getattr(cursor, name, None)
    return None if query is None else bool(query())


def _is_std_string_value(field: Any) -> bool:
    """Whether *field* is a non-mutable ``std::string`` held by value.

    The canonical type must be ``std::basic_string<char>`` itself: a reference,
    a pointer, a ``string_view`` or a ``wstring`` is not proven to hold the
    parameter's value. Unknown mutability counts as mutable.
    """
    from clang.cindex import CursorKind, TypeKind
    if _cursor_flag(field, "is_mutable_field") is not False:
        return False
    t = field.type.get_canonical()
    if t.kind != TypeKind.RECORD:
        return False
    decl = t.get_declaration()
    if decl.spelling != "basic_string":
        return False
    scope = decl.semantic_parent
    while scope is not None and scope.kind == CursorKind.NAMESPACE and scope.spelling != "std":
        scope = scope.semantic_parent  # an inline namespace such as __cxx11
    if scope is None or scope.kind != CursorKind.NAMESPACE or scope.spelling != "std":
        return False
    if scope.semantic_parent is not None and \
            scope.semantic_parent.kind != CursorKind.TRANSLATION_UNIT:
        return False
    return t.get_template_argument_type(0).kind in (TypeKind.CHAR_S, TypeKind.CHAR_U)


def _has_unseen_mutator(class_cursor: Any) -> bool:
    """Whether a member function that may write a member has no definition in the TU.

    Const, deleted and pure virtual functions are exempt; any other method,
    constructor, destructor or member template whose body is not visible could
    write the member, so the proof fails.
    """
    from clang.cindex import CursorKind
    kinds = (CursorKind.CXX_METHOD, CursorKind.CONSTRUCTOR, CursorKind.DESTRUCTOR,
             CursorKind.FUNCTION_TEMPLATE, CursorKind.CONVERSION_FUNCTION)
    for c in class_cursor.get_children():
        if c.kind not in kinds:
            continue
        if _cursor_flag(c, "is_deleted_method") or _cursor_flag(c, "is_pure_virtual_method"):
            continue
        if c.kind == CursorKind.CXX_METHOD and _cursor_flag(c, "is_const_method"):
            continue
        if _cursor_flag(c, "is_default_method"):
            continue  # a defaulted function's effect is the language's, checked below for ctors
        if c.get_definition() is None:
            return True
    return False


def _write_runs_on_every_construction(
    class_cursor: Any, ctor: Any, write: Any, stack: list[Any],
) -> bool:
    """Whether the one write in *ctor* runs whenever the class is constructed.

    Every other user-declared constructor must be deleted, or a defaulted copy
    or move constructor (which copies a member that was itself so written); a
    constructor template is not proven. The write must be a member initializer
    or a top-level statement of the body with no ``return`` or ``goto`` before
    it: inside an ``if``, a loop, a ``switch``, a ``try`` or a lambda it may not run.
    """
    from clang.cindex import CursorKind
    ctor_def = ctor.get_definition() or ctor
    for c in class_cursor.get_children():
        if c.kind == CursorKind.FUNCTION_TEMPLATE and c.spelling == class_cursor.spelling:
            return False
        if c.kind != CursorKind.CONSTRUCTOR:
            continue
        if (c.get_definition() or c) == ctor_def:
            continue
        if _cursor_flag(c, "is_deleted_method"):
            continue
        if _cursor_flag(c, "is_default_method") and (
                _cursor_flag(c, "is_copy_constructor") or _cursor_flag(c, "is_move_constructor")):
            continue
        return False
    if stack and stack[-1].kind == CursorKind.CONSTRUCTOR:
        return True  # a member initializer
    # ``member = value;`` directly in the body: ctor, body, [cleanups...], operator=.
    if len(stack) < 3 or stack[1].kind != CursorKind.COMPOUND_STMT:
        return False
    j = 2
    while j < len(stack) and stack[j].kind == CursorKind.UNEXPOSED_EXPR:
        j += 1
    if j >= len(stack) or stack[j].kind != CursorKind.CALL_EXPR or stack[j].spelling != "operator=":
        return False
    if any(c.kind not in (CursorKind.UNEXPOSED_EXPR, CursorKind.PAREN_EXPR)
           for c in stack[j + 1:]):
        return False
    first = stack[2].extent.start.offset
    for c in stack[1].walk_preorder():
        if c.kind in (CursorKind.RETURN_STMT, CursorKind.GOTO_STMT, CursorKind.INDIRECT_GOTO_STMT) \
                and c.extent.start.offset < first:
            return False
    return True


def _param_backed_fields(
    class_cursor: Any, tu_full: Any, fields_by_usr: dict[str, Any],
) -> dict[str, tuple[str, Any, Any]]:
    """The members whose value is a declared string parameter's launch value.

    Maps a field USR to ``(parameter name, write cursor, constructor)`` when the private
    ``std::string`` member has exactly one write in the class's methods, in a
    constructor, and that write assigns ``declare_parameter<std::string>(...)``
    to it. The value is then fixed when the constructor returns: a later
    ``ros2 param set`` changes the parameter, not the member. Any other write
    (a parameter callback, a hook re-reading ``get_parameter``, a non-const
    reference handed out) leaves the member, and so the topic, unresolved.
    """
    try:
        from clang.cindex import AccessSpecifier, CursorKind
    except ImportError:
        return {}
    wanted = {
        usr: f for usr, f in fields_by_usr.items()
        if f.access_specifier == AccessSpecifier.PRIVATE and _is_std_string_value(f)
    }
    if not wanted:
        return {}
    # A friend or a nested class may write the member outside the methods scanned below.
    if any(c.kind in (CursorKind.FRIEND_DECL, CursorKind.CLASS_DECL, CursorKind.STRUCT_DECL,
                      CursorKind.CLASS_TEMPLATE)
           for c in class_cursor.get_children()):
        return {}
    if _has_unseen_mutator(class_cursor):
        return {}
    writes: dict[str, list[tuple[Any, Any, Any, list[Any]]]] = {usr: [] for usr in wanted}
    method_kinds = (CursorKind.CXX_METHOD, CursorKind.CONSTRUCTOR, CursorKind.DESTRUCTOR,
                    CursorKind.FUNCTION_TEMPLATE, CursorKind.CONVERSION_FUNCTION)
    seen: set[tuple[str, int]] = set()
    for method in _preorder(tu_full):
        if method.kind not in method_kinds or not method.is_definition():
            continue
        if method.semantic_parent != class_cursor:
            continue
        key = (str(method.location.file), method.extent.start.offset)
        if key in seen:
            continue
        seen.add(key)
        stack: list[Any] = []

        def visit(c: Any) -> None:
            # A member initializer names the field with a MEMBER_REF under the constructor.
            is_ref = c.kind == CursorKind.MEMBER_REF_EXPR or (
                c.kind == CursorKind.MEMBER_REF and stack and stack[-1].kind == CursorKind.CONSTRUCTOR)
            if is_ref and c.referenced is not None:
                usr = c.referenced.get_usr()
                if usr in writes:
                    is_write, value = _field_use(stack, c)
                    if is_write:
                        writes[usr].append((method, c, value, list(stack)))
            stack.append(c)
            for ch in c.get_children():
                visit(ch)
            stack.pop()

        visit(method)
    result: dict[str, tuple[str, Any, Any]] = {}
    for usr, sites in writes.items():
        if len(sites) != 1:
            continue
        method, write, value, stack = sites[0]
        if method.kind != CursorKind.CONSTRUCTOR or value is None:
            continue
        if not _write_runs_on_every_construction(class_cursor, method, write, stack):
            continue
        name = _declared_string_parameter(value)
        if name:
            result[usr] = (name, write, method)
    return result


def _note_topic_field(endpoint: Any, call_cursor: Any) -> None:
    """Remember the member an unresolved topic argument names, for ``_bind_param_backed_topics``."""
    if endpoint.topic_dynamic and not endpoint.topic:
        field = _topic_argument_field(call_cursor)
        if field is not None:
            endpoint._rcllf_topic_field = (field, call_cursor)


def _bind_param_backed_topics(endpoints: list[Any], class_cursor: Any, tu_full: Any) -> None:
    """Set ``topic_param`` on endpoints whose topic member holds a declared parameter.

    ``graph.hierarchical._resolve_topic_placeholders`` then takes the topic
    from the parameter's launch value. An endpoint made in the constructor
    counts only when it is made after the write, in the same constructor.
    """
    pending = [ep for ep in endpoints if getattr(ep, "_rcllf_topic_field", None) is not None]
    if not pending:
        return
    fields_by_usr = {ep._rcllf_topic_field[0].get_usr(): ep._rcllf_topic_field[0] for ep in pending}
    backed = _param_backed_fields(class_cursor, tu_full, fields_by_usr)
    for ep in pending:
        field, site = ep._rcllf_topic_field
        del ep._rcllf_topic_field
        hit = backed.get(field.get_usr())
        if hit is None:
            continue
        name, write, ctor = hit
        if ep.created_in == "constructor":
            # Made in the constructor: only after the write, in that constructor's body.
            same_file = str(site.location.file) == str(ctor.location.file)
            start, end = ctor.extent.start.offset, ctor.extent.end.offset
            if not same_file or not (
                write.extent.start.offset < site.extent.start.offset <= end
                and start <= site.extent.start.offset
            ):
                continue
        elif ep.created_in is None:
            continue
        ep.topic_param = name


def _string_from_var_decl(var_cursor: Any) -> str | None:
    """Extract a string literal from a VAR_DECL's initializer."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None
    for desc in var_cursor.walk_preorder():
        if desc.kind == CursorKind.STRING_LITERAL:
            tokens = _cursor_tokens(desc)
            if tokens:
                raw = tokens[0]
                if raw.startswith('"') and raw.endswith('"'):
                    return raw[1:-1]
                return raw
    return None


def _extract_literal_value(cursor: Any) -> Any | None:
    """Extract a literal value (string, int, float, bool) from a cursor subtree.

    Walks the subtree looking for STRING_LITERAL, INTEGER_LITERAL,
    FLOATING_LITERAL, or CXX_BOOL_LITERAL_EXPR nodes. A unary ``-`` or ``+``
    on a numeric literal is applied. Any other operator
    expression (binary, conditional, ``~``, ``!``, ``-kConst``) cannot be
    evaluated here and returns None, never the first literal inside it.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None
    for desc in cursor.walk_preorder():
        if desc.kind == CursorKind.UNARY_OPERATOR:
            tokens = _cursor_tokens(desc)
            operand = next(desc.get_children(), None)
            value = _extract_literal_value(operand) if operand is not None else None
            if (
                tokens
                and tokens[0] in ("-", "+")
                and isinstance(value, (int, float))
                and not isinstance(value, bool)
            ):
                return -value if tokens[0] == "-" else value
            return None
        if desc.kind in (CursorKind.BINARY_OPERATOR, CursorKind.CONDITIONAL_OPERATOR):
            return None
        if desc.kind == CursorKind.STRING_LITERAL:
            tokens = _cursor_tokens(desc)
            if tokens:
                raw = tokens[0]
                if raw.startswith('"') and raw.endswith('"'):
                    return raw[1:-1]
                return raw
        if desc.kind == CursorKind.INTEGER_LITERAL:
            tokens = _cursor_tokens(desc)
            if tokens:
                try:
                    return int(tokens[0])
                except ValueError:
                    return tokens[0]
        if desc.kind == CursorKind.FLOATING_LITERAL:
            tokens = _cursor_tokens(desc)
            if tokens:
                try:
                    return float(tokens[0])
                except ValueError:
                    return tokens[0]
        if desc.kind == CursorKind.CXX_BOOL_LITERAL_EXPR:
            tokens = _cursor_tokens(desc)
            if tokens:
                return tokens[0] == "true"
    return None


def _extract_callback_name_from_bind(cursor: Any) -> str | None:
    """Find the method name inside a ``std::bind(&Class::method, ...)`` call."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None

    def _walk(c: Any, depth: int = 0) -> str | None:
        if depth > 12:
            return None
        if c.kind == CursorKind.DECL_REF_EXPR:
            ref = c.referenced
            if ref is not None and ref.kind == CursorKind.CXX_METHOD:
                return ref.spelling
        for child in c.get_children():
            result = _walk(child, depth + 1)
            if result:
                return result
        return None

    return _walk(cursor)


def _callback_form(arg: Any | None) -> tuple[str | None, Any]:
    """Classify a timer or subscription callback argument.

    Returns ``("lambda", cursor)`` for an inline lambda, ``("method", name)``
    for ``std::bind(&Class::method, ...)`` or a bare ``&Class::method``, and
    ``(None, None)`` for anything else. Only the argument itself counts, seen
    through implicit conversions and parentheses: a lambda or a bind nested in
    a conditional, a call or any other expression names a body the analyzer
    cannot pick, so the caller quotes the argument for RCLLF-H007.
    """
    if arg is None:
        return None, None
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None, None

    def _extent(c: Any) -> tuple:
        return (c.extent.start.offset, c.extent.end.offset)

    def _strip(c: Any) -> Any:
        # Implicit conversions, temporaries, copy/move constructions and
        # parentheses wrap the written expression without changing it.
        while True:
            children = list(c.get_children())
            if c.kind in (CursorKind.UNEXPOSED_EXPR, CursorKind.PAREN_EXPR) and len(children) == 1:
                c = children[0]
            elif (c.kind == CursorKind.CALL_EXPR and len(children) == 1
                  and _extent(children[0]) == _extent(c)):
                c = children[0]
            else:
                return c

    def _member_pointer(c: Any) -> str | None:
        c = _strip(c)
        if c.kind == CursorKind.UNARY_OPERATOR:
            children = list(c.get_children())
            if len(children) != 1:
                return None
            c = _strip(children[0])
        if c.kind == CursorKind.DECL_REF_EXPR:
            ref = c.referenced
            if ref is not None and ref.kind == CursorKind.CXX_METHOD:
                return ref.spelling
        return None

    expr = _strip(arg)
    if expr.kind == CursorKind.LAMBDA_EXPR:
        return "lambda", expr
    if expr.kind == CursorKind.CALL_EXPR and expr.spelling == "bind":
        children = list(expr.get_children())
        method = _member_pointer(children[1]) if len(children) >= 2 else None
        return ("method", method) if method else (None, None)
    method = _member_pointer(expr)
    return ("method", method) if method else (None, None)


def _callback_source(arg: Any | None) -> str:
    """Source text of a callback argument the analyzer cannot model (RCLLF-H007)."""
    if arg is None:
        return "(no callback argument found)"
    text = " ".join(_cursor_tokens(arg))
    for spaced, tight in ((" :: ", "::"), (":: ", "::"), (" ::", "::"), ("( ", "("),
                          (" )", ")"), (" ,", ","), ("& ", "&"), (" < ", "<"), (" >", ">")):
        text = text.replace(spaced, tight)
    if not text:
        return "(callback argument without source tokens)"
    return text if len(text) <= 80 else text[:77] + "..."


def _is_member_call(cursor: Any) -> bool:
    """True when the CALL_EXPR's first child is the MEMBER_REF_EXPR of a method."""
    from clang.cindex import CursorKind

    first = next(iter(cursor.get_children()), None)
    return first is not None and first.kind == CursorKind.MEMBER_REF_EXPR


# The node argument of a free rclcpp::create_timer that names the node being
# analyzed: ``this``, ``shared_from_this()`` or its base/timers interface
# (optionally ``.get()`` for the raw-pointer overload), tokens joined.
_OWN_NODE_ARG = re.compile(
    r"this|(?:this->)?(?:shared_from_this|get_node_base_interface|get_node_timers_interface)"
    r"\(\)(?:\.get\(\))?")


def _enclosing_scopes(decl: Any) -> list[str]:
    """Names of the scopes around *decl*, outermost first (``["rclcpp"]``).

    A class or function scope is named ``<kind>:<name>`` so it never equals a
    namespace; an anonymous namespace is ``(anonymous)``.
    """
    scopes: list[str] = []
    parent = decl.semantic_parent
    while parent is not None and parent.kind.name != "TRANSLATION_UNIT":
        name = parent.spelling or "(anonymous)"
        scopes.append(name if parent.kind.name == "NAMESPACE" else f"{parent.kind.name}:{name}")
        parent = parent.semantic_parent
    return scopes[::-1]


def _free_timer_arguments(cursor: Any) -> tuple[dict[str, Any] | None, str]:
    """Arguments of a free ``rclcpp::create_timer`` call by parameter name.

    rclcpp (Jazzy) has three overloads: ``(node, clock, period, callback,
    group, autostart)``, ``(node_base, node_timers, clock, period, callback,
    group, autostart)`` and ``(clock, period, callback, group, node_base,
    node_timers, autostart)``. The callee's parameter names say which argument
    is which, so no position is assumed. Returns ``(args, "")`` with the
    ``period``, ``callback`` and optional ``group`` argument cursors, or
    ``(None, reason)`` when the call cannot be read as a timer of this node.
    """
    callee = cursor.referenced
    params = list(callee.get_arguments()) if callee is not None else []
    args = list(cursor.get_arguments())
    if not params or len(args) > len(params):
        return None, "the callee and its parameter names are not resolved"
    scope = _enclosing_scopes(callee)
    if scope != ["rclcpp"]:
        # A project function that is also spelled create_timer is not rclcpp's
        # timer factory; its arguments say nothing about a timer of this node.
        return None, ("the callee is " + "::".join(scope + ["create_timer"])
                      + ", not rclcpp::create_timer")
    by_name = {p.spelling: a for p, a in zip(params, args)}
    if "period" not in by_name or "callback" not in by_name:
        return None, "the call has no period or callback parameter"
    owners = [by_name[n] for n in ("node", "node_base", "node_timers") if n in by_name]
    if not owners:
        return None, "the call names no node"
    for owner in owners:
        if not _OWN_NODE_ARG.fullmatch("".join(_cursor_tokens(owner))):
            return None, ("its node argument '" + " ".join(_cursor_tokens(owner))
                          + "' is not this node")
    return by_name, ""


def _get_template_arg_type(cursor: Any, index: int = 0) -> str | None:
    """Return the spelling of template argument *index* on a CALL_EXPR cursor.

    Prefers the canonical (typedef-resolved, fully-qualified) spelling when it
    contains namespace separators (``::``), which gives e.g.
    ``custom_interfaces::action::Analyze`` instead of a short alias ``Analyze``.
    """
    try:
        n = cursor.get_num_template_arguments()
        if n is not None and n > index:
            t = cursor.get_template_argument_type(index)
            if t is not None:
                spelling = t.spelling
                if spelling and spelling != "void":
                    # If already fully-qualified, return as-is.
                    if "::" in spelling:
                        return spelling
                    # Otherwise try canonical type to resolve using-aliases
                    # (e.g. ``using Analyze = ...::action::Analyze``).
                    try:
                        canonical = t.get_canonical().spelling
                        if canonical and "::" in canonical:
                            # Strip allocator noise
                            # (e.g. Message4kb_<std::allocator<void>>)
                            clean = re.sub(
                                r"_<std::allocator<void>>", "", canonical,
                            )
                            return clean
                    except Exception:
                        pass
                    return spelling
    except Exception:
        pass
    # Fallback: scan token stream for '<type>' pattern
    tokens = _cursor_tokens(cursor)
    try:
        lt = tokens.index("<")
        gt = next(
            i for i in range(lt + 1, len(tokens)) if tokens[i] == ">"
        )
        inner = "".join(tokens[lt + 1: gt]).strip()
        if inner:
            return inner
    except (ValueError, StopIteration):
        pass
    return None


def _outer_namespace(ref: Any) -> str | None:
    """The outermost namespace that encloses *ref*, or None at global scope."""
    from clang.cindex import CursorKind

    ns = None
    parent = ref.semantic_parent
    while parent is not None and parent.kind != CursorKind.TRANSLATION_UNIT:
        if parent.kind == CursorKind.NAMESPACE:
            ns = parent.spelling
        parent = parent.semantic_parent
    return ns
