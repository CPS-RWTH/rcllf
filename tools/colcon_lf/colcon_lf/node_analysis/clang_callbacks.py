# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Callback-body analysis for the node analyser: action clients, endpoints
and timers created outside the setup scope, member variables, lifecycle
hook chaining, resets, callback bodies and thread action senders.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any

from colcon_lf.node_analysis.models import (
    ActionClientInfo,
    CallbackInfo,
    TimerInfo,
)
from colcon_lf.node_analysis.clang_toolchain import _preorder
from colcon_lf.node_analysis.clang_cursors import (
    _cursor_tokens,
    _extract_callback_name_from_bind,
    _first_string_literal,
    _get_template_arg_type,
)
from colcon_lf.node_analysis.clang_call_args import _extract_timer_offset, _extract_timer_period
from colcon_lf.node_analysis.clang_scans import _PUBLISH_CALL_NAMES
from colcon_lf.node_analysis.clang_family import _ENDPOINT_CREATE_CALLS, _class_family, _in_family
from colcon_lf.node_analysis.clang_constructor import (
    _extract_all_method_refs,
    _extract_svc_response_callback,
    _infer_lhs_varname,
    _is_thread_container_insert,
)


# ---------------------------------------------------------------------------
# Action client detection (separate pass — not in constructor)
# ---------------------------------------------------------------------------

_QUALIFIED_ACTION = re.compile(r"^(?:::)?(\w+::action::[A-Za-z]\w*)$")
_ACTION_CLIENT_WRAPPER = re.compile(r"^(?:::)?rclcpp_action::Client<(.+)>$")


def _alias_declarations(tu: Any) -> dict[str, list[tuple[Any, str]]]:
    """Map each ``using``/``typedef`` alias name to (declaring scope, aliased text).

    The aliased text is read from the declaration's tokens, so it is the
    spelling in the source even when libclang could not resolve the type.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return {}
    aliases: dict[str, list[tuple[Any, str]]] = {}
    for desc in _preorder(tu):
        if desc.kind not in (CursorKind.TYPE_ALIAS_DECL, CursorKind.TYPEDEF_DECL):
            continue
        tokens = _cursor_tokens(desc)
        if tokens and tokens[-1] == ";":
            tokens = tokens[:-1]
        if desc.kind == CursorKind.TYPE_ALIAS_DECL:
            if "=" not in tokens:
                continue
            text = "".join(tokens[tokens.index("=") + 1:])
        else:
            if len(tokens) < 3 or tokens[0] != "typedef" or tokens[-1] != desc.spelling:
                continue
            text = "".join(tokens[1:-1])
        aliases.setdefault(desc.spelling, []).append((desc.semantic_parent, text))
    return aliases


def _scope_name(cursor: Any) -> str:
    """The qualified name of a class or namespace cursor, ``""`` for the TU."""
    parts: list[str] = []
    while cursor is not None and cursor.semantic_parent is not None:
        parts.append(cursor.spelling)
        cursor = cursor.semantic_parent
    return "::".join(reversed(parts))


def _resolve_action_type_aliases(
    clients: list[ActionClientInfo], class_cursor: Any, tu: Any,
) -> None:
    """Replace an action client's alias type with the qualified type it names.

    A name is looked up the way C++ looks it up, from the node's
    class outward through its enclosing namespaces, and a qualified name
    ``a::Name`` only in the scope ``a`` names from there. A name found in
    an alias is looked up again from that alias's scope. Aliases chain, and
    ``rclcpp_action::Client<T>`` resolves to ``T``. A type with no alias in
    those scopes (one declared in a base class, a using-declaration) is left
    unchanged, so the generator refuses it rather than take a same-named
    alias from an unrelated scope.
    """
    if not any(c.action_type and not _QUALIFIED_ACTION.match(c.action_type)
               for c in clients):
        return
    aliases = _alias_declarations(tu)

    def enclosing(scope: Any) -> list[Any]:
        chain: list[Any] = []
        while scope is not None and len(chain) < 32:
            chain.append(scope)
            scope = scope.semantic_parent
        return chain

    def lookup(name: str, start: Any) -> tuple[str, Any] | None:
        global_only = name.startswith("::")
        *qualifier, leaf = name.lstrip(":").split("::")
        found = aliases.get(leaf, [])
        qual = "::".join(qualifier)
        for scope in [tu.cursor] if global_only else enclosing(start):
            if qual:
                outer = _scope_name(scope)
                want = f"{outer}::{qual}" if outer else qual
                hit = [(p, t) for p, t in found if _scope_name(p) == want]
            else:
                hit = [(p, t) for p, t in found if p == scope]
            if hit:
                return hit[0][1], hit[0][0]
        return None

    for cli in clients:
        current = cli.action_type or ""
        start = class_cursor
        for _ in range(8):
            if _QUALIFIED_ACTION.match(current):
                break
            wrapper = _ACTION_CLIENT_WRAPPER.match(current)
            if wrapper:
                current = wrapper.group(1)
                continue
            target = lookup(current, start)
            if target is None:
                break
            current, start = target
        m = _QUALIFIED_ACTION.match(current)
        if m:
            cli.action_type = m.group(1)


def _find_action_clients(tu: Any, class_cursor: Any) -> list[ActionClientInfo]:
    """Scan all methods of the class for rclcpp_action::create_client calls."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []

    clients: list[ActionClientInfo] = []

    for cursor in _preorder(tu):
        if cursor.kind != CursorKind.CALL_EXPR:
            continue
        if cursor.spelling != "create_client":
            continue
        # Verify it is inside our node class
        parent = cursor.semantic_parent
        while parent is not None:
            if parent == class_cursor:
                break
            parent = parent.semantic_parent
        else:
            continue
        action_name = _first_string_literal(cursor) or ""
        action_type = _get_template_arg_type(cursor) or ""
        clients.append(
            ActionClientInfo(action_name=action_name, action_type=action_type)
        )

    return clients


# ---------------------------------------------------------------------------
# Timers created outside the constructor/lifecycle hooks
# ---------------------------------------------------------------------------

def _find_main_outside_callbacks(
    tu: Any, class_cursor: Any,
) -> list[dict[str, str]]:
    """Node work ``main()`` does itself instead of in an executor callback.

    A call to a method the node class (or a workspace base) defines, or a
    ``publish`` on a publisher, made in ``main()`` outside any lambda. The
    stock ``spin``/``spin_some``/``add_node``/``ok``/``shutdown``/``init``,
    executor construction and parameter reads are rclcpp's own functions and
    never count. rcllf replaces ``main()``, so this work never runs
    (RCLLF-H014).
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    main_file = tu.spelling
    found: list[dict[str, str]] = []

    def visit(cursor: Any) -> None:
        for child in cursor.get_children():
            if child.kind == CursorKind.LAMBDA_EXPR:
                continue
            if child.kind == CursorKind.CALL_EXPR:
                ref = child.referenced
                if ref is not None and ref.kind == CursorKind.CXX_METHOD:
                    parent = ref.semantic_parent
                    name = None
                    if _in_family(parent, class_cursor):
                        name = ref.spelling
                    elif ref.spelling == "publish" and parent is not None and \
                            parent.spelling in ("Publisher", "LifecyclePublisher"):
                        name = "publish"
                    if name is not None:
                        entry = {"source": Path(main_file).name, "call": name}
                        if entry not in found:
                            found.append(entry)
            visit(child)

    for top in tu.cursor.get_children():
        if top.kind != CursorKind.FUNCTION_DECL or top.spelling != "main":
            continue
        if not top.is_definition():
            continue
        if top.location.file is None or top.location.file.name != main_file:
            continue
        visit(top)
    return found


# Calls that store a callback for later: a lambda passed to one of them runs
# when the timer fires, the message, request or response arrives, or the
# parameter changes, never while the constructor or lifecycle hook runs.
_DEFERRED_CALLBACK_CALLS = frozenset({
    "create_wall_timer", "create_timer",
    "create_subscription", "create_generic_subscription",
    "create_service", "async_send_request", "async_send_goal", "create_server",
    "add_on_set_parameters_callback", "add_pre_set_parameters_callback",
    "add_post_set_parameters_callback",
})


def _deferred_lambdas(root: Any) -> list[tuple[Any, str]]:
    """``(lambda, registering call)`` for each callback lambda under *root*, outermost first.

    A lambda nested in another deferred lambda is not listed again: walking
    the outer one already covers it.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    found: list[tuple[Any, str]] = []
    covered: list[tuple] = []

    def inside(c: Any) -> bool:
        key = (c.extent.start.offset, c.extent.end.offset)
        return any(lo <= key[0] and key[1] <= hi for lo, hi in covered)

    for call in root.walk_preorder():
        if call.kind != CursorKind.CALL_EXPR or call.spelling not in _DEFERRED_CALLBACK_CALLS:
            continue
        if inside(call):
            continue
        for c in call.walk_preorder():
            if c.kind == CursorKind.LAMBDA_EXPR and not inside(c):
                found.append((c, call.spelling))
                covered.append((c.extent.start.offset, c.extent.end.offset))
    return found


def _called_method_names(cursor: Any) -> set[str]:
    """Names of the member functions called under *cursor*, outside its callback lambdas."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return set()
    skipped = [
        (lam.extent.start.offset, lam.extent.end.offset)
        for lam, _call in _deferred_lambdas(cursor)
    ]
    names: set[str] = set()
    for c in cursor.walk_preorder():
        if c.kind == CursorKind.CALL_EXPR and c.spelling:
            off = c.extent.start.offset
            if any(lo <= off < hi for lo, hi in skipped):
                continue
            names.add(c.spelling)
    return names


def _setup_scope_methods(
    roots: list[Any], methods: dict[str, Any], max_depth: int = 3,
) -> set[str]:
    """Methods the constructor and lifecycle hooks run, helpers included.

    ``_walk_constructor`` follows a helper the constructor calls (up to three
    levels), so an endpoint created there is a constructor endpoint.
    """
    scope: set[str] = set()
    frontier = [r for r in roots if r is not None]
    for _ in range(max_depth):
        nxt: list[Any] = []
        for root in frontier:
            for name in _called_method_names(root):
                if name in methods and name not in scope:
                    scope.add(name)
                    nxt.append(methods[name])
        frontier = nxt
    return scope


def _lambda_description(call: Any) -> str | None:
    """``lambda at file.cpp:12`` for a create_* call whose callback is a lambda."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None
    for c in call.walk_preorder():
        if c.kind == CursorKind.LAMBDA_EXPR and c.location.file is not None:
            return f"lambda at {Path(c.location.file.name).name}:{c.location.line}"
    return None


def _out_of_scope_creations(
    tu: Any,
    class_cursor: Any,
    lifecycle_callbacks: list[str],
    scope_roots: list[Any],
    methods: dict[str, Any],
) -> list[tuple[Any, str]]:
    """``(create_* call, method name)`` for each creation outside the setup scope.

    Enumerates the family's own ``CXX_METHOD`` definitions top-down and walks
    each one's subtree for the call, rather than climbing back up via
    ``semantic_parent`` — a CALL_EXPR's ``semantic_parent`` is unreliable.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    in_scope = _setup_scope_methods(scope_roots, methods)
    found: list[tuple[Any, str]] = []
    # A create call in a callback lambda that the constructor, a lifecycle
    # hook or one of their helpers registers runs only when that callback
    # runs, after the startup pass.
    roots = [r for r in scope_roots if r is not None]
    roots += [methods[name] for name in sorted(in_scope) if name in methods]
    seen: set[tuple] = set()
    for root in roots:
        owner = "constructor" if root.kind == CursorKind.CONSTRUCTOR else root.spelling
        for lam, registrar in _deferred_lambdas(root):
            where = (
                f"{Path(lam.location.file.name).name}:{lam.location.line}"
                if lam.location.file is not None else "?"
            )
            for cursor in lam.walk_preorder():
                if (cursor.kind != CursorKind.CALL_EXPR
                        or cursor.spelling not in _ENDPOINT_CREATE_CALLS):
                    continue
                key = (str(cursor.location.file), cursor.extent.start.offset)
                if key in seen:
                    continue
                seen.add(key)
                found.append((cursor, f"{owner}, {registrar} callback lambda at {where}"))
    for method_cursor in _preorder(tu):
        if method_cursor.kind != CursorKind.CXX_METHOD:
            continue
        if not _in_family(method_cursor.semantic_parent, class_cursor):
            continue
        if not method_cursor.is_definition():
            continue
        method_name = method_cursor.spelling
        if method_name in lifecycle_callbacks or method_name in in_scope:
            continue  # walked by the constructor or lifecycle-hook pass
        for cursor in method_cursor.walk_preorder():
            if cursor.kind == CursorKind.CALL_EXPR and cursor.spelling in _ENDPOINT_CREATE_CALLS:
                found.append((cursor, method_name))
    return found


def _find_out_of_scope_timers(
    tu: Any,
    class_cursor: Any,
    lifecycle_callbacks: list[str],
    cbg_var_names: dict[str, str] | None = None,
    scope_roots: list[Any] | None = None,
    methods: dict[str, Any] | None = None,
) -> list["TimerInfo"]:
    """``create_wall_timer`` calls in a method that is neither the
    constructor nor a recognized lifecycle hook.

    Those two places (and the helpers they call) are the only ones the
    parser walks for resource creation and, not coincidentally, the only ones
    ``ros2_lf_bind_node`` can ever observe: the runtime drives a lifecycle
    node's configure/activate transitions *before* its single, one-shot
    handle-table collection pass (``node_binding.cpp``). A timer created
    inside an arbitrary member function (e.g. a goal-accepted callback) is
    created later, at runtime, so it is never in scope for that pass.
    """
    out_of_scope: list[TimerInfo] = []
    for cursor, method_name in _out_of_scope_creations(
            tu, class_cursor, lifecycle_callbacks, scope_roots or [], methods or {}):
        if cursor.spelling != "create_wall_timer":
            continue
        period_ms = _extract_timer_period(cursor)
        cb_name = _lambda_description(cursor) or _extract_callback_name_from_bind(cursor)
        cbg_name: str | None = None
        if cbg_var_names:
            for tok in _cursor_tokens(cursor):
                if tok in cbg_var_names:
                    cbg_name = cbg_var_names[tok]
                    break
        out_of_scope.append(
            TimerInfo(
                period_ms=period_ms,
                callback=cb_name or "",
                callback_group=cbg_name,
                member_variable=_infer_lhs_varname(cursor),
                created_in=method_name,
                offset_ms=_extract_timer_offset(period_ms),
            )
        )
    return out_of_scope


_ENDPOINT_KIND = {
    "create_publisher": "publisher",
    "create_subscription": "subscription",
    "create_service": "service",
    "create_client": "client",
    "create_generic_publisher": "generic publisher",
    "create_generic_subscription": "generic subscription",
}


def _find_unbound_endpoints(
    tu: Any,
    class_cursor: Any,
    lifecycle_callbacks: list[str],
    scope_roots: list[Any],
    methods: dict[str, Any],
) -> list[dict[str, str]]:
    """Publisher, subscription, service and client creations outside the setup scope.

    The runtime binds the endpoints that exist after the constructor, so one
    created later is never part of the generated system (RCLLF-H013).
    """
    out: list[dict[str, str]] = []
    for cursor, method_name in _out_of_scope_creations(
            tu, class_cursor, lifecycle_callbacks, scope_roots, methods):
        kind = _ENDPOINT_KIND.get(cursor.spelling)
        if kind is None:
            continue
        out.append({
            "kind": kind,
            "topic": _first_string_literal(cursor) or "(dynamic name)",
            "method": method_name,
            "callback": (
                _lambda_description(cursor)
                or _extract_callback_name_from_bind(cursor) or ""
            ),
        })
    return out


# ---------------------------------------------------------------------------
# Member variable extraction
# ---------------------------------------------------------------------------

def _extract_member_variables(class_cursor: Any) -> list[str]:
    """Return the names of member (field) variables declared in the node class."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    result: list[str] = []
    for cls in [*_class_family(class_cursor)[0], class_cursor]:
        for child in cls.get_children():
            if child.kind == CursorKind.FIELD_DECL:
                name = child.spelling
                if name and name not in result:
                    result.append(name)
    return result


# ---------------------------------------------------------------------------
# Lifecycle base-call chaining detection (RCLLF-H005)
# ---------------------------------------------------------------------------

def _hook_chains_to_base(method_cursor: Any, hook_name: str) -> bool:
    """Whether a lifecycle hook override calls the base implementation.

    Token-based rather than AST-based, deliberately. The same unresolved-header
    conditions that force ``is_lifecycle_base`` to use a broad substring check
    apply here: with a missing third-party base header, libclang cannot resolve
    the callee of ``nav2_util::LifecycleNode::on_activate(state)`` to a
    declaration, so an AST search for a resolved call would report "no base
    call" for code that has one. A qualified call is recognisable purely
    syntactically as ``::`` immediately followed by the hook name, which
    matches ``LifecycleNode::on_activate``,
    ``rclcpp_lifecycle::LifecycleNode::on_activate`` and
    ``nav2_util::LifecycleNode::on_activate`` alike.

    Only the **body** is scanned. An out-of-line definition's own declarator
    (``HelperNode::on_activate``) is itself ``::`` followed by the hook name,
    so scanning the whole cursor extent would call every such definition
    chained and the check would never fire.

    Fails open: any trouble locating or tokenizing the body returns True, so a
    parse problem cannot manufacture a diagnostic.
    """
    try:
        from clang.cindex import CursorKind

        body = None
        for child in method_cursor.get_children():
            if child.kind == CursorKind.COMPOUND_STMT:
                body = child
                break
        if body is None:
            return True

        tokens = [t.spelling for t in body.get_tokens()]
        for i in range(1, len(tokens)):
            if tokens[i] == hook_name and tokens[i - 1] == "::":
                return True
        return False
    except Exception:
        return True


# ---------------------------------------------------------------------------
# Lifecycle reset detection
# ---------------------------------------------------------------------------

def _detect_resets(method_cursor: Any, method_name: str, resources: list) -> None:
    """Walk a lifecycle method body and tag resources whose .reset() is called.

    When ``timer_.reset()`` is found, the resource whose *member_variable*
    matches ``timer_`` gets ``destroyed_in = method_name``.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return

    # Build a map from member variable name to resource object
    var_to_resource = {
        r.member_variable: r
        for r in resources
        if getattr(r, "member_variable", None)
    }
    if not var_to_resource:
        return

    for desc in method_cursor.walk_preorder():
        if desc.kind != CursorKind.MEMBER_REF_EXPR:
            continue
        if desc.spelling != "reset":
            continue
        # Tokens of a ".reset()" MEMBER_REF_EXPR include the receiver tokens too
        tokens = _cursor_tokens(desc)
        for tok in tokens:
            if tok in var_to_resource:
                r = var_to_resource[tok]
                if r.destroyed_in is None:
                    r.destroyed_in = method_name
                break


# ---------------------------------------------------------------------------
# Callback body analysis
# ---------------------------------------------------------------------------

def _analyze_callback_bodies(
    class_cursor: Any,
    tu: Any,
    cpp_path: Path,
    publisher_var_map: dict[str, str],
    svc_client_var_map: dict[str, str],
    act_client_var_map: dict[str, str],
    member_variables: list[str],
    callbacks: dict[str, CallbackInfo],
    action_servers: list | None = None,
    action_clients: list | None = None,
    service_clients: list | None = None,
) -> None:
    """Analyze callback method bodies to populate publishers_used, service/action clients, and variables.

    Mutates the CallbackInfo objects in *callbacks* in-place.
    Also populates spawns_callbacks, feedback_published, result_published on CallbackInfo,
    goal_response_callback/feedback_callback/result_callback on ActionClientInfo,
    and response_callback on ServiceClientInfo.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return

    member_var_set = set(member_variables)
    # Publisher/client member variables accessed via -> are not data reads
    _resource_vars = (
        set(publisher_var_map.keys())
        | set(svc_client_var_map.keys())
        | set(act_client_var_map.keys())
    )

    # Build reverse map: accepted/execute callback name -> action name
    # Used to resolve publish_feedback/succeed/canceled to an action name.
    _cb_to_action: dict[str, str] = {}
    for srv in (action_servers or []):
        act = srv.action_name
        for cb_field in (srv.goal_callback, srv.cancel_callback, srv.accepted_callback):
            if cb_field:
                _cb_to_action[cb_field] = act

    # SendGoalOptions field names -> ActionClientInfo field to populate
    _SEND_GOAL_OPTION_FIELDS = {
        "goal_response_callback": "goal_response_callback",
        "feedback_callback":      "feedback_callback",
        "result_callback":        "result_callback",
    }
    # Build map: action_client member variable name -> ActionClientInfo object
    _act_var_to_client: dict[str, Any] = {}
    for cli in (action_clients or []):
        if cli.member_variable:
            _act_var_to_client[cli.member_variable] = cli

    # Build map: service_client member variable name -> ServiceClientInfo object
    _svc_var_to_client: dict[str, Any] = {}
    for cli in (service_clients or []):
        if cli.member_variable:
            _svc_var_to_client[cli.member_variable] = cli

    for cursor in _preorder(tu):
        if cursor.kind != CursorKind.CXX_METHOD:
            continue
        if not _in_family(cursor.semantic_parent, class_cursor):
            continue
        if not cursor.is_definition():
            continue
        cb_name = cursor.spelling
        if cb_name not in callbacks:
            continue

        cb_info = callbacks[cb_name]
        pubs_used: set[str] = set()
        svcs_used: set[str] = set()
        acts_used: set[str] = set()
        vars_read: set[str] = set()
        vars_written: set[str] = set()

        # Walk the method body
        for desc in cursor.walk_preorder():
            if desc.kind == CursorKind.MEMBER_REF_EXPR:
                member_name = desc.spelling
                tokens = _cursor_tokens(desc)

                # Detect publisher_->publish() calls (and a tf2 broadcaster's
                # sendTransform)
                if member_name in _PUBLISH_CALL_NAMES:
                    for tok in tokens:
                        if tok in publisher_var_map:
                            pubs_used.add(publisher_var_map[tok])
                            break

                # Detect client_->async_send_request() calls
                elif member_name == "async_send_request":
                    for tok in tokens:
                        if tok in svc_client_var_map:
                            svcs_used.add(svc_client_var_map[tok])
                            break

                # Detect client_->async_send_goal() / async_cancel_goal() calls
                elif member_name in ("async_send_goal", "async_cancel_goal"):
                    for tok in tokens:
                        if tok in act_client_var_map:
                            acts_used.add(act_client_var_map[tok])
                            break

                # Detect goal_handle->publish_feedback() — action server feedback
                elif member_name == "publish_feedback":
                    action_name = _cb_to_action.get(cb_name, "?")
                    cb_info.feedback_published.append(action_name)

                # Detect goal_handle->succeed() / goal_handle->canceled() / succeeded_current()
                elif member_name in ("succeed", "canceled", "succeeded_current",
                                     "terminate_current", "abort"):
                    action_name = _cb_to_action.get(cb_name, "?")
                    if action_name not in cb_info.result_published:
                        cb_info.result_published.append(action_name)

                # Detect SendGoalOptions field assignments:
                # send_goal_options.goal_response_callback = std::bind(...)
                # Defer to post-loop pass (needs method_tokens for act_var resolution)

                elif member_name == "reset":
                    # timer_.reset() / publisher_.reset() — treat as write
                    for tok in tokens:
                        if tok in member_var_set:
                            vars_written.add(tok)
                            break

                elif member_name in member_var_set and member_name not in _resource_vars:
                    token_str = " ".join(tokens)
                    if (
                        f"{member_name} ++" in token_str
                        or f"{member_name} --" in token_str
                        or f"++ {member_name}" in token_str
                        or f"-- {member_name}" in token_str
                    ):
                        vars_written.add(member_name)
                    else:
                        vars_read.add(member_name)

            if desc.kind == CursorKind.BINARY_OPERATOR:
                tokens = _cursor_tokens(desc)
                if "=" in tokens:
                    eq_idx = tokens.index("=")
                    for i in range(eq_idx):
                        if tokens[i] in member_var_set:
                            vars_written.add(tokens[i])

            if desc.kind == CursorKind.COMPOUND_ASSIGNMENT_OPERATOR:
                tokens = _cursor_tokens(desc)
                for tok in tokens:
                    if tok in member_var_set:
                        vars_written.add(tok)
                        break

            # Detect std::thread{std::bind(&Class::execute, ...)} spawning, and a
            # thread built in place: workers_.emplace_back(&Class::execute, this, gh)
            if desc.kind == CursorKind.CALL_EXPR and (
                    desc.spelling in ("thread", "jthread", "async")
                    or _is_thread_container_insert(desc)):
                spawned = _extract_all_method_refs(desc)
                for s in spawned:
                    if s in callbacks and s not in cb_info.spawns_callbacks:
                        cb_info.spawns_callbacks.append(s)

            # Detect client_->async_send_request(request, callback) — response callback
            if (desc.kind == CursorKind.CALL_EXPR
                    and desc.spelling == "async_send_request"
                    and _svc_var_to_client):
                _extract_svc_response_callback(
                    desc, _svc_var_to_client, svc_client_var_map, callbacks,
                    member_var_set, _resource_vars, publisher_var_map,
                    act_client_var_map,
                )

        # Robust increment/decrement/assignment detection via full method tokens
        method_tokens = _cursor_tokens(cursor)
        method_token_str = " ".join(method_tokens)
        for var in member_var_set:
            if f"{var} ++" in method_token_str or f"++ {var}" in method_token_str:
                vars_written.add(var)
            if f"{var} --" in method_token_str or f"-- {var}" in method_token_str:
                vars_written.add(var)
            # Detect assignment: var followed by "=" but not "==" (e.g. timer_ = create_wall_timer(...))
            for idx, tok in enumerate(method_tokens):
                if tok == var and idx + 1 < len(method_tokens):
                    next_tok = method_tokens[idx + 1]
                    if next_tok == "=" and (idx + 2 >= len(method_tokens) or method_tokens[idx + 2] != "="):
                        vars_written.add(var)
                        break

        cb_info.publishers_used = sorted(pubs_used)
        cb_info.service_clients_used = sorted(svcs_used)
        cb_info.action_clients_used = sorted(acts_used)
        cb_info.variables_written = sorted(vars_written)
        cb_info.variables_read = sorted(vars_read - vars_written)

        # --- SendGoalOptions binding pass (token-based) ---
        # Detect: send_goal_options.goal_response_callback = std::bind(&Class::cb, ...)
        # Pattern in token stream: <field_name> = ... <method_name> ...
        # We scan for each known SendGoalOptions field name in the token stream;
        # after the "=" we look for the first token that is a known callback name.
        if _act_var_to_client:
            for field_name, target_attr in _SEND_GOAL_OPTION_FIELDS.items():
                # Find all positions of this field name in method tokens
                for tok_idx, tok in enumerate(method_tokens):
                    if tok != field_name:
                        continue
                    # Confirm next token is "=" (assignment, not comparison)
                    if tok_idx + 1 >= len(method_tokens):
                        continue
                    if method_tokens[tok_idx + 1] != "=":
                        continue
                    if tok_idx + 2 < len(method_tokens) and method_tokens[tok_idx + 2] == "=":
                        continue  # skip "=="
                    # Scan after "=" for a known callback name
                    bound_cb: str | None = None
                    for rhs_tok in method_tokens[tok_idx + 2:]:
                        if rhs_tok in callbacks:
                            bound_cb = rhs_tok
                            break
                        if rhs_tok == ";":
                            break
                    if not bound_cb:
                        continue
                    # Assign to the matching action client
                    matched = False
                    for act_var, cli_obj in _act_var_to_client.items():
                        if act_var in method_tokens:
                            if not getattr(cli_obj, target_attr, None):
                                setattr(cli_obj, target_attr, bound_cb)
                            matched = True
                            break
                    if not matched and len(_act_var_to_client) == 1:
                        cli_obj = next(iter(_act_var_to_client.values()))
                        if not getattr(cli_obj, target_attr, None):
                            setattr(cli_obj, target_attr, bound_cb)

    # --- Fix up "?" action names by following spawns_callbacks transitively ---
    # _cb_to_action only includes direct action server callbacks (goal/cancel/accepted).
    # Spawned callbacks (e.g. execute via std::thread) are not in the map yet.
    for cb_name_key, act_name in list(_cb_to_action.items()):
        if cb_name_key in callbacks:
            for spawned in callbacks[cb_name_key].spawns_callbacks:
                if spawned not in _cb_to_action:
                    _cb_to_action[spawned] = act_name

    # Second pass: replace any "?" in feedback_published/result_published. A
    # callback no server callback reaches (a step timer) publishes
    # on the node's only action server when it has one, and stays "?" when it
    # has several (the generator then claims every server of the node).
    only_server = (
        action_servers[0].action_name if action_servers and len(action_servers) == 1 else "?")
    for cb_info in callbacks.values():
        cb_info.feedback_published = list(dict.fromkeys(
            _cb_to_action.get(cb_info.name, only_server) if a == "?" else a
            for a in cb_info.feedback_published
        ))
        cb_info.result_published = list(dict.fromkeys(
            _cb_to_action.get(cb_info.name, only_server) if a == "?" else a
            for a in cb_info.result_published
        ))


# ---------------------------------------------------------------------------
# Action handles used from a thread of the node's own (RCLLF-H011)
# ---------------------------------------------------------------------------

# Goal handle and SimpleActionServer members that send feedback or a result.
_ACTION_SEND_MEMBERS = frozenset({
    "publish_feedback", "succeed", "canceled", "abort",
    "succeeded_current", "terminate_current",
})


def _is_thread_start(desc: Any) -> bool:
    """Whether *desc* starts a thread: std::thread, std::jthread, std::async or a container insert.

    libclang reports a constructor call as CALL_EXPR, so a named
    ``std::thread t([this] { ... })`` and a temporary ``std::thread(...)``
    both match.
    """
    from clang.cindex import CursorKind
    return desc.kind == CursorKind.CALL_EXPR and (
        desc.spelling in ("thread", "jthread", "async") or _is_thread_container_insert(desc))


def _sends_on_action_handle(
    cursor: Any, method_bodies: dict[str, Any], depth: int = 0,
    seen: set[str] | None = None,
) -> bool:
    """Whether the code under *cursor*, or a method of the class it calls, sends
    action feedback or a result. Calls are followed three levels deep."""
    from clang.cindex import CursorKind
    seen = set() if seen is None else seen
    for desc in cursor.walk_preorder():
        if desc.kind == CursorKind.MEMBER_REF_EXPR and desc.spelling in _ACTION_SEND_MEMBERS:
            return True
        if depth >= 3 or desc.kind != CursorKind.CALL_EXPR:
            continue
        callee = desc.referenced
        name = callee.spelling if callee is not None else ""
        if (callee is not None and callee.kind == CursorKind.CXX_METHOD
                and name in method_bodies and name not in seen):
            seen.add(name)
            if _sends_on_action_handle(method_bodies[name], method_bodies, depth + 1, seen):
                return True
    return False


def _find_thread_action_senders(
    constructor_cursor: Any,
    method_bodies: dict[str, Any],
    action_servers: list,
) -> list[dict[str, str]]:
    """Threads the node starts itself that send action feedback or results.

    Every method of the class and the constructor is searched for a thread
    start. Its target (a method of the class or a lambda) is searched for a
    feedback publish or a result call. Such a send has no LF origin, so under
    lfc it is refused at run time and RCLLF-H011 refuses generation. One entry
    per thread target: ``{"thread", "started_in", "action"}``. The action is
    the node's only action server, or "?" when the node has several.
    """
    if not action_servers:
        return []
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    action = action_servers[0].action_name if len(action_servers) == 1 else "?"
    starters = list(method_bodies.items())
    if constructor_cursor is not None:
        starters.insert(0, ("constructor", constructor_cursor))
    found: list[dict[str, str]] = []
    keys: set[tuple[str, str]] = set()
    for started_in, body in starters:
        try:
            for desc in body.walk_preorder():
                if not _is_thread_start(desc):
                    continue
                targets: list[tuple[str, Any]] = [
                    (m, method_bodies[m]) for m in _extract_all_method_refs(desc)
                    if m in method_bodies]
                # A lambda anywhere in the start expression is the thread body
                # (a constructor call has no callee child to skip).
                for child in desc.get_children():
                    for sub in child.walk_preorder():
                        if sub.kind == CursorKind.LAMBDA_EXPR:
                            targets.append((f"lambda in {started_in}", sub))
                for thread, target in targets:
                    if (thread, started_in) in keys:
                        continue
                    if _sends_on_action_handle(target, method_bodies):
                        keys.add((thread, started_in))
                        found.append(
                            {"thread": thread, "started_in": started_in, "action": action})
        except Exception:
            continue
    return found
