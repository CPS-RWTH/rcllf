# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Endpoint extraction for the node analyser: method signatures, lambda
callbacks, class method bodies, typedef resolution, the constructor walk
that records publishers, subscribers, services, actions, timers,
parameters and callback groups, and parameter placeholder resolution.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any

from colcon_lf.node_analysis.models import (
    ActionClientInfo,
    ActionServerInfo,
    CallbackGroupInfo,
    CallbackInfo,
    CallbackParameter,
    ParameterInfo,
    PublisherInfo,
    ServiceClientInfo,
    ServiceServerInfo,
    SubscriberInfo,
    TimerInfo,
)
from colcon_lf.node_analysis.clang_toolchain import _preorder, _read_source_bytes
from colcon_lf.node_analysis.clang_cursors import (
    _callback_form,
    _callback_source,
    _classify_topic_argument,
    _cursor_tokens,
    _extract_callback_name_from_bind,
    _extract_literal_value,
    _first_string_literal,
    _free_timer_arguments,
    _get_template_arg_type,
    _is_member_call,
    _note_topic_field,
    _outer_namespace,
    _topic_argument_literal,
)
from colcon_lf.node_analysis.clang_call_args import (
    _build_options_map,
    _duration_ms,
    _extract_enum_arg,
    _extract_qos_attrs,
    _extract_qos_depth,
    _extract_timer_offset,
    _extract_timer_period,
    _extract_trailing_callback_group,
    _materialize_qos_defaults,
)
from colcon_lf.node_analysis.clang_scans import _PUBLISH_CALL_NAMES
from colcon_lf.node_analysis.clang_family import (
    _LIFECYCLE_METHODS,
    _NAV2_ACTION_SERVER_WRAPPERS,
    _NAV2_DECLARE_PARAM_HELPERS,
    _NAV2_PUBLISHER_WRAPPERS,
    _NAV2_SUBSCRIBER_WRAPPERS,
    _WRAPPER_MESSAGE_TYPES,
    _in_family,
)
from colcon_lf.node_analysis.clang_conditions import (
    _EXIT_KINDS,
    _extent_key,
    _note_member_store,
    _opens_condition,
    _undecide_after_goto,
    _undecide_unkept_publishers,
)
from colcon_lf.node_analysis.clang_units import _own_definition_files


# ---------------------------------------------------------------------------
# Method signature extractor
# ---------------------------------------------------------------------------

def _extract_method_signatures(
    class_cursor: Any,
    tu: Any,
    cpp_path: Path,
) -> dict[str, CallbackInfo]:
    """Return a dict mapping method name -> CallbackInfo with parameters."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return {}

    infos: dict[str, CallbackInfo] = {}

    # Collect methods defined in the same file (avoids parsing included headers)
    cpp_resolved = cpp_path.resolve()
    own_files = _own_definition_files(cpp_resolved, class_cursor)

    for cursor in _preorder(tu):
        if cursor.kind != CursorKind.CXX_METHOD:
            continue
        # Only methods belonging to our node class
        if not _in_family(cursor.semantic_parent, class_cursor):
            continue
        # Only definitions (not just declarations)
        if not cursor.is_definition():
            continue
        # Only from the primary source file
        if cursor.location.file is None:
            continue
        if Path(cursor.location.file.name).resolve() not in own_files:
            continue

        method_name = cursor.spelling
        params: list[CallbackParameter] = []
        for arg in cursor.get_arguments():
            pname = arg.spelling or ""
            ptype = arg.type.spelling if arg.type else ""
            # Use canonical form to resolve typedefs (e.g. SharedPtr)
            try:
                canonical = arg.type.get_canonical().spelling
                if canonical and canonical != ptype:
                    ptype = canonical
            except Exception:
                pass
            params.append(CallbackParameter(name=pname, type=ptype))

        infos[method_name] = CallbackInfo(name=method_name, parameters=params)

    return infos


def _is_action_create_client(cursor: Any) -> bool:
    """Return True if this create_client call is rclcpp_action::create_client.

    Service clients are member calls (first child is MEMBER_REF_EXPR).
    Action clients are free-function calls — first child is UNEXPOSED_EXPR
    or DECL_REF_EXPR (the namespace-qualified function reference).
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return False
    children = list(cursor.get_children())
    if not children:
        return False
    first = children[0]
    # Member call: first child is MEMBER_REF_EXPR (this->create_client)
    if first.kind == CursorKind.MEMBER_REF_EXPR:
        return False
    # Free function: look for NAMESPACE_REF to rclcpp_action in first child
    for desc in first.walk_preorder():
        if desc.kind == CursorKind.NAMESPACE_REF and desc.spelling == "rclcpp_action":
            return True
    return True  # No MEMBER_REF_EXPR = free function = action client


def _extract_all_method_refs(cursor: Any) -> list[str]:
    """Walk *cursor* subtree and return all CXX_METHOD spellings from
    DECL_REF_EXPR nodes, in document order, skipping the first child
    (which is the function reference itself).
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    methods: list[str] = []
    seen: set[str] = set()
    children = list(cursor.get_children())
    # Skip first child (the function/method reference)
    for child in children[1:]:
        for desc in child.walk_preorder():
            if desc.kind == CursorKind.DECL_REF_EXPR and desc.referenced:
                if desc.referenced.kind == CursorKind.CXX_METHOD:
                    name = desc.referenced.spelling
                    if name and name not in seen:
                        seen.add(name)
                        methods.append(name)
    return methods


# Container members that construct or take an element: on a container of
# threads the inserted element is a new thread running the callable argument.
_THREAD_CONTAINER_INSERTS = frozenset({"emplace_back", "push_back", "emplace"})


def _is_thread_container_insert(call: Any) -> bool:
    """Whether *call* inserts into a container whose elements are std threads.

    ``workers_.emplace_back(&Class::execute, this, gh)`` starts ``execute`` on
    a new thread just as ``std::thread(&Class::execute, this, gh)`` does. The
    container is recognised by the clang type of its first template argument
    (``std::thread`` or ``std::jthread``), never by the member's name.
    """
    try:
        from clang.cindex import CursorKind, TypeKind
    except ImportError:
        return False
    if call.spelling not in _THREAD_CONTAINER_INSERTS:
        return False
    children = list(call.get_children())
    if not children or children[0].kind != CursorKind.MEMBER_REF_EXPR:
        return False
    obj = next(iter(children[0].get_children()), None)
    if obj is None:
        return False
    container = obj.type.get_canonical()
    if container.kind in (TypeKind.POINTER, TypeKind.LVALUEREFERENCE, TypeKind.RVALUEREFERENCE):
        container = container.get_pointee().get_canonical()
    if container.get_num_template_arguments() < 1:
        return False
    decl = container.get_template_argument_type(0).get_canonical().get_declaration()
    return (decl is not None and decl.spelling in ("thread", "jthread")
            and _outer_namespace(decl) == "std")


def _extract_svc_response_callback(
    call_cursor: Any,
    svc_var_to_client: dict[str, Any],
    svc_client_var_map: dict[str, str],
    callbacks: dict[str, CallbackInfo],
    member_var_set: set[str],
    resource_vars: set[str],
    publisher_var_map: dict[str, str],
    act_client_var_map: dict[str, str],
) -> None:
    """Extract the response callback from an async_send_request() call.

    Handles two forms:
    - std::bind(&Class::method, ...) — links existing CallbackInfo
    - inline lambda — synthesizes a CallbackInfo with body analysis

    Mutates *svc_var_to_client* entries (sets response_callback) and may
    add new entries to *callbacks*.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return

    children = list(call_cursor.get_children())
    # Children: [MEMBER_REF_EXPR, arg0_request, arg1_callback]
    if len(children) < 3:
        return

    # Identify which service client by scanning tokens for a known member var
    tokens = _cursor_tokens(call_cursor)
    matched_cli = None
    matched_svc_name = None
    for tok in tokens:
        if tok in svc_var_to_client:
            matched_cli = svc_var_to_client[tok]
            matched_svc_name = svc_client_var_map.get(tok)
            break
    if matched_cli is None:
        # Fallback: if only one service client, use it
        if len(svc_var_to_client) == 1:
            var = next(iter(svc_var_to_client))
            matched_cli = svc_var_to_client[var]
            matched_svc_name = svc_client_var_map.get(var)
        else:
            return

    # Already resolved — skip
    if matched_cli.response_callback:
        return

    callback_arg = children[2]

    # --- Form 1: std::bind(&Class::method, ...) ---
    method_refs = _extract_all_method_refs(call_cursor)
    for ref in method_refs:
        if ref in callbacks:
            matched_cli.response_callback = ref
            return

    # --- Form 2: inline lambda ---
    lambda_cursor = None
    for desc in callback_arg.walk_preorder():
        if desc.kind == CursorKind.LAMBDA_EXPR:
            lambda_cursor = desc
            break
    if lambda_cursor is None:
        return

    # Synthesize a callback name
    svc_name = matched_svc_name or "unknown"
    synth_name = f"{svc_name}_response_callback"
    # Avoid name collisions
    if synth_name in callbacks:
        idx = 2
        while f"{synth_name}_{idx}" in callbacks:
            idx += 1
        synth_name = f"{synth_name}_{idx}"

    # Create CallbackInfo
    cb_info = CallbackInfo(name=synth_name, parameters=_lambda_parameters(lambda_cursor))
    callbacks[synth_name] = cb_info
    matched_cli.response_callback = synth_name

    _analyze_lambda_body(
        lambda_cursor, cb_info, callbacks, member_var_set, resource_vars,
        publisher_var_map, svc_client_var_map, act_client_var_map,
    )


def _lambda_parameters(lambda_cursor: Any) -> list[CallbackParameter]:
    """Parameters of a lambda, canonical type spelling preferred."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []
    params: list[CallbackParameter] = []
    for child in lambda_cursor.get_children():
        if child.kind == CursorKind.PARM_DECL:
            pname = child.spelling or ""
            ptype = child.type.spelling if child.type else ""
            try:
                canonical = child.type.get_canonical().spelling
                if canonical and canonical != ptype:
                    ptype = canonical
            except Exception:
                pass
            params.append(CallbackParameter(name=pname, type=ptype))
    return params


def _analyze_lambda_body(
    lambda_cursor: Any,
    cb_info: CallbackInfo,
    callbacks: dict[str, CallbackInfo],
    member_var_set: set[str],
    resource_vars: set[str],
    publisher_var_map: dict[str, str],
    svc_client_var_map: dict[str, str],
    act_client_var_map: dict[str, str],
) -> None:
    """Fill *cb_info*'s effects from a lambda body.

    Reads publish / async_send_request / async_send_goal calls and member
    variable reads and writes, like ``_analyze_callback_bodies`` does for a
    method. A call to a member function of the node merges that function's
    already analyzed effects (one level), so ``[this](m) { handle(m); }``
    declares what ``handle`` publishes.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return

    pubs_used: set[str] = set()
    svcs_used: set[str] = set()
    acts_used: set[str] = set()
    vars_read: set[str] = set()
    vars_written: set[str] = set()

    for desc in lambda_cursor.walk_preorder():
        if desc.kind == CursorKind.MEMBER_REF_EXPR:
            member_name = desc.spelling
            tokens = _cursor_tokens(desc)

            if member_name in _PUBLISH_CALL_NAMES:
                for tok in tokens:
                    if tok in publisher_var_map:
                        pubs_used.add(publisher_var_map[tok])
                        break
            elif member_name == "async_send_request":
                for tok in tokens:
                    if tok in svc_client_var_map:
                        svcs_used.add(svc_client_var_map[tok])
                        break
            elif member_name in ("async_send_goal", "async_cancel_goal"):
                for tok in tokens:
                    if tok in act_client_var_map:
                        acts_used.add(act_client_var_map[tok])
                        break
            elif member_name in member_var_set and member_name not in resource_vars:
                vars_read.add(member_name)

        if desc.kind == CursorKind.CALL_EXPR:
            ref = desc.referenced
            if (
                ref is not None and ref.kind == CursorKind.CXX_METHOD
                and ref.spelling in callbacks and ref.spelling != cb_info.name
            ):
                callee = callbacks[ref.spelling]
                pubs_used.update(callee.publishers_used)
                svcs_used.update(callee.service_clients_used)
                acts_used.update(callee.action_clients_used)
                vars_read.update(callee.variables_read)
                vars_written.update(callee.variables_written)

        if desc.kind == CursorKind.BINARY_OPERATOR:
            tokens = _cursor_tokens(desc)
            if "=" in tokens:
                eq_idx = tokens.index("=")
                for i in range(eq_idx):
                    if tokens[i] in member_var_set:
                        vars_written.add(tokens[i])

        if desc.kind == CursorKind.COMPOUND_ASSIGNMENT_OPERATOR:
            for tok in _cursor_tokens(desc):
                if tok in member_var_set:
                    vars_written.add(tok)
                    break

    body = " ".join(_cursor_tokens(lambda_cursor))
    for var in member_var_set:
        if any(p in body for p in (f"{var} ++", f"++ {var}", f"{var} --", f"-- {var}")):
            vars_written.add(var)

    cb_info.publishers_used = sorted(pubs_used)
    cb_info.service_clients_used = sorted(svcs_used)
    cb_info.action_clients_used = sorted(acts_used)
    cb_info.variables_written = sorted(vars_written)
    cb_info.variables_read = sorted(vars_read - vars_written)


def _synthesize_lambda_callbacks(
    subscribers: list[SubscriberInfo],
    timers: list[TimerInfo],
    callbacks: dict[str, CallbackInfo],
    member_variables: list[str],
    publisher_var_map: dict[str, str],
    svc_client_var_map: dict[str, str],
    act_client_var_map: dict[str, str],
    service_servers: list[ServiceServerInfo] | None = None,
) -> dict[str, Any]:
    """Give every lambda-callback subscription, timer and service its own callback.

    The name comes from provenance, not from the source: the entity's position
    in the node's creation order, ``lambda_subscription_<i>`` or
    ``lambda_timer_<i>``, the same index ``collect_rid_table`` emits as the
    RID's creation index, which ``ros2_lf_bind_node`` matches handles by. A
    service handler lambda is ``lambda_service_<i>`` (services are matched by
    name, not by creation index). Runs
    after ``_analyze_callback_bodies`` so a member function the lambda calls
    already has its effects. Returns the lambda cursor per synthesized
    callback name, for the publish count.
    """
    bodies: dict[str, Any] = {}
    member_var_set = set(member_variables)
    resource_vars = (
        set(publisher_var_map) | set(svc_client_var_map) | set(act_client_var_map)
    )
    for family, entities in (("subscription", subscribers), ("timer", timers),
                             ("service", service_servers or [])):
        for index, entity in enumerate(entities):
            lambda_cursor = entity.__dict__.pop("_lambda_cursor", None)
            if lambda_cursor is None:
                continue
            name = f"lambda_{family}_{index}"
            suffix = 2
            while name in callbacks:
                name = f"lambda_{family}_{index}_{suffix}"
                suffix += 1
            cb_info = CallbackInfo(name=name, parameters=_lambda_parameters(lambda_cursor))
            callbacks[name] = cb_info
            entity.callback = name
            bodies[name] = lambda_cursor
            _analyze_lambda_body(
                lambda_cursor, cb_info, callbacks, member_var_set, resource_vars,
                publisher_var_map, svc_client_var_map, act_client_var_map,
            )
    return bodies


# ---------------------------------------------------------------------------
# Helper method body collector (Gap 1)
# ---------------------------------------------------------------------------

def _collect_class_method_bodies(
    class_cursor: Any,
    tu: Any,
    cpp_path: Path | None = None,
) -> dict[str, Any]:
    """Return a mapping of method name -> CXX_METHOD cursor for the class.

    Only includes methods defined in the primary source file (when *cpp_path*
    is given) to avoid pulling in header-only utility methods.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return {}

    cpp_resolved = cpp_path.resolve() if cpp_path else None
    own_files = _own_definition_files(cpp_resolved, class_cursor)
    methods: dict[str, Any] = {}

    for cursor in _preorder(tu):
        if cursor.kind != CursorKind.CXX_METHOD:
            continue
        if not _in_family(cursor.semantic_parent, class_cursor):
            continue
        if not cursor.is_definition():
            continue
        if cpp_resolved and cursor.location.file is not None:
            if Path(cursor.location.file.name).resolve() not in own_files:
                continue
        name = cursor.spelling
        if name and name not in methods:
            methods[name] = cursor
    return methods


# ---------------------------------------------------------------------------
# Gap 3: Typedef alias resolution
# ---------------------------------------------------------------------------

def _resolve_typedef_simple_type(cursor: Any, type_str: str) -> str | None:
    """Attempt to resolve a typedef/using alias to a known wrapper class name.

    When ``make_unique<DockingActionServer>(...)`` is used and
    ``DockingActionServer`` is a typedef for ``SimpleActionServer<T>``,
    this function returns ``"SimpleActionServer"``.

    Strategy:
    1. Use libclang's canonical type on the template argument.
    2. Fall back to scanning the translation unit for ``using`` aliases.
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None

    simple = type_str.rsplit("::", 1)[-1]

    # Strategy 1: libclang canonical type
    try:
        n = cursor.get_num_template_arguments()
        if n is not None and n > 0:
            t = cursor.get_template_argument_type(0)
            if t is not None:
                canonical = t.get_canonical().spelling
                if canonical:
                    # Check if canonical contains a known wrapper name
                    for wrapper in (
                        _NAV2_ACTION_SERVER_WRAPPERS
                        | _NAV2_PUBLISHER_WRAPPERS
                        | _NAV2_SUBSCRIBER_WRAPPERS
                    ):
                        if wrapper in canonical:
                            return wrapper
    except Exception:
        pass

    # Strategy 2: scan TU for TYPE_ALIAS_DECL / TYPEDEF_DECL matching simple
    try:
        tu = cursor.translation_unit
        for desc in _preorder(tu):
            if desc.kind not in (CursorKind.TYPE_ALIAS_DECL, CursorKind.TYPEDEF_DECL):
                continue
            if desc.spelling != simple:
                continue
            # Get the underlying type spelling
            underlying = desc.underlying_typedef_type.spelling if desc.underlying_typedef_type else ""
            for wrapper in (
                _NAV2_ACTION_SERVER_WRAPPERS
                | _NAV2_PUBLISHER_WRAPPERS
                | _NAV2_SUBSCRIBER_WRAPPERS
            ):
                if wrapper in underlying:
                    return wrapper
    except Exception:
        pass

    return None


# ---------------------------------------------------------------------------
# Constructor body walker
# ---------------------------------------------------------------------------

def _walk_constructor(
    constructor_cursor: Any,
    callbacks: dict[str, CallbackInfo],
    class_method_bodies: dict[str, Any] | None = None,
    _helper_depth: int = 0,
    warnings_out: list[str] | None = None,
) -> tuple[
    list[PublisherInfo],
    list[SubscriberInfo],
    list[TimerInfo],
    list[ServiceServerInfo],
    list[ServiceClientInfo],
    list[ActionServerInfo],
    list[ActionClientInfo],
    list[CallbackGroupInfo],
    list[ParameterInfo],
    bool,          # has_param_callback
    str | None,    # param_callback_name
    dict[str, str],  # publisher_var_map: member_var -> topic
    dict[str, str],  # svc_client_var_map: member_var -> service_name
    dict[str, str],  # act_client_var_map: member_var -> action_name
]:
    """Walk the constructor AST and extract all ROS2 API calls."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return [], [], [], [], [], [], [], [], [], False, {}, {}, {}

    publishers: list[PublisherInfo] = []
    publisher_var_map: dict[str, str] = {}  # member_var_name -> topic
    svc_client_var_map: dict[str, str] = {}  # member_var_name -> service_name
    act_client_var_map: dict[str, str] = {}  # member_var_name -> action_name
    subscribers: list[SubscriberInfo] = []
    timers: list[TimerInfo] = []
    service_servers: list[ServiceServerInfo] = []
    service_clients: list[ServiceClientInfo] = []
    action_servers: list[ActionServerInfo] = []
    action_clients: list[ActionClientInfo] = []
    callback_groups: list[CallbackGroupInfo] = []
    parameters: list[ParameterInfo] = []
    has_param_callback = False
    param_callback_name: str | None = None

    # Map variable name -> callback group name (for direct 3rd-arg style)
    # e.g. exclusive_group_ is assigned to timer as 3rd argument
    cbg_var_names: dict[str, str] = {}  # var_spelling -> cbg_name

    # Phase 3.1: map options-struct variable -> callback group member name
    # e.g. {"sub_options": "exclusive_group_"} from:
    #   sub_options.callback_group = exclusive_group_;
    options_map: dict[str, str] = _build_options_map(constructor_cursor)

    def _note_nonliteral_topic(cursor: Any, api: str) -> None:
        # A topic name built from a variable, parameter, or expression cannot
        # be resolved statically; surface it so the user knows the extracted
        # graph may be missing this edge instead of failing silently.
        if warnings_out is None:
            return
        loc = getattr(cursor, "location", None)
        where = (
            f"{loc.file.name}:{loc.line}"
            if loc is not None and loc.file is not None
            else "unknown location"
        )
        msg = (
            f"{api} with non-literal topic name at {where}; "
            "the connection may be missing from the extracted graph"
        )
        if msg not in warnings_out:
            warnings_out.append(msg)

    def _note_unread_timer(cursor: Any, why: str) -> None:
        # A free rclcpp::create_timer the analyzer cannot read as
        # a timer of this node; the node then has no timer for it.
        if warnings_out is None:
            return
        loc = getattr(cursor, "location", None)
        where = (
            f"{loc.file.name}:{loc.line}"
            if loc is not None and loc.file is not None
            else "unknown location"
        )
        msg = f"rclcpp::create_timer at {where} not read as a timer of this node: {why}"
        if msg not in warnings_out:
            warnings_out.append(msg)

    def _resolve_topic_argument(cursor: Any, api: str, arg_index: int = 0) -> tuple[str, bool]:
        """Resolve a pub/sub topic-name argument. Returns ``(topic, is_dynamic)``.

        Two silent-failure modes are
        closed here:

        1. ``_first_string_literal`` returns the *first* literal in the whole
           argument subtree, so ``"prefix_" + suffix`` used to record
           ``"prefix_"`` as a complete topic name with **no** warning at all.
           The classifier now detects the extra operands, the best-effort
           literal is discarded (``topic = ""``), and the entry is flagged.
        2. The already-warned non-literal case only produced a stderr
           ``parse_warning``; nothing structured reached ``system.json``. The
           returned ``is_dynamic`` flag lands on the emitted
           ``PublisherInfo``/``SubscriberInfo`` as ``topic_dynamic`` and is
           surfaced as RCLLF-H004 by ``features/modules/dynamic_topic.py``.

        The human-readable ``parse_warning`` is kept unchanged for every
        dynamic case (analyze stderr behaviour is a superset of before).
        """
        literal = _topic_argument_literal(cursor, arg_index) or ""
        is_dynamic, _reason = _classify_topic_argument(cursor, arg_index)
        if not is_dynamic and literal:
            return literal, False
        if not is_dynamic:
            # Classified static but no name came out (an empty constant, or a
            # literal libclang gives no tokens for). An empty static topic would
            # match nothing and raise no H004, so report it as dynamic.
            _note_nonliteral_topic(cursor, api)
            return "", True
        _note_nonliteral_topic(cursor, api)
        # Keep a best-effort value only when it is the *whole* argument (the
        # `${var}` runtime-parameter placeholder from _first_string_literal's
        # last-resort branch); a partial literal from a concatenation is worse
        # than no name at all because it silently matches nothing downstream
        # while looking authoritative.
        if literal.startswith("${") and literal.endswith("}"):
            return literal, True
        return "", True

    # Fifth review: a publisher counts as created
    # unconditionally only when no branch, loop, lambda, try block or
    # short-circuit operand encloses its create call and no return, throw or
    # goto of the walked body comes before it. ``exited`` records the latter.
    # ``unsure``: a binary operator whose kind cannot be read
    # encloses the call, so the analysis does not decide (None).
    exited = False

    def _here_unconditional(cond: bool, unsure: bool = False) -> bool | None:
        if cond or exited:
            return False
        return None if unsure else True

    # Create calls whose result is assigned straight
    # to a member of this node, keyed by the call's extent.
    member_stores: dict[tuple, tuple[str, tuple]] = {}

    def _walk(cursor: Any, depth: int = 0, cond: bool = False,
              in_lambda: bool = False, unsure: bool = False) -> None:
        nonlocal has_param_callback, param_callback_name, exited

        if depth > 20:
            return

        if not in_lambda and cursor.kind in _EXIT_KINDS:
            exited = True
        if cursor.kind == CursorKind.LAMBDA_EXPR:
            in_lambda = True
        opens = _opens_condition(cursor)
        child_cond = cond or opens is True
        child_unsure = unsure or opens is None
        _note_member_store(cursor, member_stores)

        if cursor.kind == CursorKind.CALL_EXPR:
            name = cursor.spelling

            # ---- create_publisher ----------------------------------------
            if name == "create_publisher":
                topic, topic_dynamic = _resolve_topic_argument(cursor, "create_publisher")
                msg_type = _get_template_arg_type(cursor) or ""
                var_name = _infer_lhs_varname(cursor)
                qos_depth = _extract_qos_depth(cursor)
                qos_attrs = _materialize_qos_defaults(qos_depth, _extract_qos_attrs(cursor))
                publishers.append(PublisherInfo(
                    topic=topic, message_type=msg_type,
                    qos_depth=qos_depth,
                    member_variable=var_name,
                    qos_reliability=qos_attrs["reliability"],
                    qos_durability=qos_attrs["durability"],
                    qos_history=qos_attrs["history"],
                    qos_deadline_ms=qos_attrs["deadline_ms"],
                    topic_dynamic=topic_dynamic,
                    unconditional=_here_unconditional(cond, unsure),
                ))
                publishers[-1]._kept_in = member_stores.get(_extent_key(cursor))
                _note_topic_field(publishers[-1], cursor)
                if var_name and topic:
                    publisher_var_map[var_name] = topic
                return

            # ---- create_subscription -------------------------------------
            if name == "create_subscription":
                topic, topic_dynamic = _resolve_topic_argument(cursor, "create_subscription")
                msg_type = _get_template_arg_type(cursor) or ""
                # Phase 3.1: resolve callback_group via SubscriptionOptions
                # child layout: self + topic + qos + callback + options (optional)
                cbg_name: str | None = None
                sub_children = list(cursor.get_children())
                # An inline lambda gets a callback named by creation order after
                # the walk (_synthesize_lambda_callbacks). Only an
                # argument that is exactly one lambda or one bound member counts
                # (_callback_form); anything else is quoted for RCLLF-H007.
                cb_arg = sub_children[3] if len(sub_children) >= 4 else None
                form, found = _callback_form(cb_arg)
                lambda_cursor = found if form == "lambda" else None
                cb_name = found if form == "method" else None
                if len(sub_children) >= 5:
                    opts_child = sub_children[4]
                    for desc in opts_child.walk_preorder():
                        if desc.kind == CursorKind.DECL_REF_EXPR:
                            member_spelling = options_map.get(desc.spelling)
                            if member_spelling:
                                cbg_name = cbg_var_names.get(member_spelling)
                            break
                qos_depth_sub = _extract_qos_depth(cursor)
                qos_attrs_sub = _materialize_qos_defaults(
                    qos_depth_sub, _extract_qos_attrs(cursor)
                )
                sub_info = SubscriberInfo(
                    topic=topic,
                    message_type=msg_type,
                    callback=cb_name or "",
                    qos_depth=qos_depth_sub,
                    callback_group=cbg_name,
                    member_variable=_infer_lhs_varname(cursor),
                    qos_reliability=qos_attrs_sub["reliability"],
                    qos_durability=qos_attrs_sub["durability"],
                    qos_history=qos_attrs_sub["history"],
                    qos_deadline_ms=qos_attrs_sub["deadline_ms"],
                    topic_dynamic=topic_dynamic,
                    callback_expr=(
                        _callback_source(cb_arg)
                        if not cb_name and lambda_cursor is None else None
                    ),
                )
                if lambda_cursor is not None:
                    sub_info._lambda_cursor = lambda_cursor
                _note_topic_field(sub_info, cursor)
                subscribers.append(sub_info)
                return

            # ---- create_wall_timer / Node::create_timer ------------------
            # Node::create_timer(period, callback[, group]) has the same child
            # layout on the node's ROS clock. The free function
            # rclcpp::create_timer(node, clock, period, callback, ...) is read
            # by parameter name; a call for another node is
            # refused with a warning instead of being given to this node.
            if name == "create_wall_timer" or name == "create_timer":
                if name == "create_wall_timer" or _is_member_call(cursor):
                    # Child layout: self + period + callback + group (optional).
                    timer_children = list(cursor.get_children())
                    period_ms = _extract_timer_period(cursor)
                    cb_arg = timer_children[2] if len(timer_children) >= 3 else None
                    group_scope = cursor
                else:
                    free_args, why = _free_timer_arguments(cursor)
                    if free_args is None:
                        _note_unread_timer(cursor, why)
                        return
                    period_ms = _duration_ms(free_args["period"])
                    cb_arg = free_args["callback"]
                    group_scope = free_args.get("group")
                form, found = _callback_form(cb_arg)
                lambda_cursor = found if form == "lambda" else None
                cb_name = found if form == "method" else None
                # The callback group is an optional last argument. Detect it by
                # scanning the call's tokens for any known cbg variable name.
                # This is more robust than relying on a fixed child index.
                cbg_name: str | None = None
                if cbg_var_names and group_scope is not None:
                    timer_tokens = _cursor_tokens(group_scope)
                    for tok in timer_tokens:
                        if tok in cbg_var_names:
                            cbg_name = cbg_var_names[tok]
                            break
                timer_info = TimerInfo(
                    period_ms=period_ms,
                    callback=cb_name or "",
                    callback_group=cbg_name,
                    member_variable=_infer_lhs_varname(cursor),
                    offset_ms=_extract_timer_offset(period_ms),
                    callback_expr=(
                        _callback_source(cb_arg)
                        if not cb_name and lambda_cursor is None else None
                    ),
                )
                if lambda_cursor is not None:
                    timer_info._lambda_cursor = lambda_cursor
                timers.append(timer_info)
                return

            # ---- create_service ------------------------------------------
            if name == "create_service":
                svc_name = _first_string_literal(cursor) or ""
                svc_type = _get_template_arg_type(cursor) or ""
                # Children: callee, name, handler[, qos][, group]. An inline
                # lambda handler is named by creation order after the walk
                # (_synthesize_lambda_callbacks); the first method the lambda
                # body referenced (``operator->``) is not its name.
                srv_children = list(cursor.get_children())
                form, found = _callback_form(srv_children[2] if len(srv_children) >= 3 else None)
                if form == "method":
                    cb_name = found
                elif form == "lambda":
                    cb_name = None
                else:
                    cb_name = _extract_callback_name_from_bind(cursor)
                    if cb_name and cb_name.startswith("operator"):
                        cb_name = None
                srv_info = ServiceServerInfo(
                    service_name=svc_name,
                    service_type=svc_type,
                    callback=cb_name or "",
                    callback_group=_extract_trailing_callback_group(cursor, cbg_var_names),
                    member_variable=_infer_lhs_varname(cursor),
                )
                if form == "lambda":
                    srv_info._lambda_cursor = found
                service_servers.append(srv_info)
                return

            # ---- create_client (service OR action) -----------------------
            if name == "create_client":
                # Distinguish action client (rclcpp_action::create_client, a free
                # function) from service client (this->create_client, a member).
                # Heuristic: if the first child is a NAMESPACE_REF to rclcpp_action
                # or DECL_REF_EXPR (free function), it's an action client.
                is_action = _is_action_create_client(cursor)
                if is_action:
                    action_name = _first_string_literal(cursor) or ""
                    action_type = _get_template_arg_type(cursor) or ""
                    var_name = _infer_lhs_varname(cursor)
                    action_clients.append(
                        ActionClientInfo(
                            action_name=action_name,
                            action_type=action_type,
                            member_variable=var_name,
                            callback_group=_extract_trailing_callback_group(cursor, cbg_var_names),
                        )
                    )
                    if var_name and action_name:
                        act_client_var_map[var_name] = action_name
                else:
                    svc_name = _first_string_literal(cursor) or ""
                    svc_type = _get_template_arg_type(cursor) or ""
                    var_name = _infer_lhs_varname(cursor)
                    service_clients.append(
                        ServiceClientInfo(
                            service_name=svc_name,
                            service_type=svc_type,
                            member_variable=var_name,
                            callback_group=_extract_trailing_callback_group(cursor, cbg_var_names),
                        )
                    )
                    if var_name and svc_name:
                        svc_client_var_map[var_name] = svc_name
                return

            # ---- rclcpp_action::create_server ----------------------------
            if name == "create_server":
                action_name = _first_string_literal(cursor) or ""
                action_type = _get_template_arg_type(cursor) or ""
                # Extract callbacks: walk the full subtree for CXX_METHOD refs
                # (bind calls are wrapped in UNEXPOSED_EXPR layers).
                bind_cbs = _extract_all_method_refs(cursor)
                goal_cb = bind_cbs[0] if len(bind_cbs) > 0 else None
                cancel_cb = bind_cbs[1] if len(bind_cbs) > 1 else None
                accepted_cb = bind_cbs[2] if len(bind_cbs) > 2 else None
                action_servers.append(
                    ActionServerInfo(
                        action_name=action_name,
                        action_type=action_type,
                        goal_callback=goal_cb,
                        cancel_callback=cancel_cb,
                        accepted_callback=accepted_cb,
                        callback_group=_extract_trailing_callback_group(cursor, cbg_var_names),
                        member_variable=_infer_lhs_varname(cursor),
                    )
                )
                return

            # ---- create_callback_group -----------------------------------
            if name == "create_callback_group":
                cbg_type = _extract_enum_arg(cursor) or "Unknown"
                # Infer variable name: the assignment target is the parent
                # BINARY_OPERATOR or DECL_STMT / VAR_DECL.
                cbg_varname = _infer_lhs_varname(cursor)
                cbg_display = cbg_varname or f"cbg_{len(callback_groups)}"
                info = CallbackGroupInfo(name=cbg_display, type=cbg_type)
                callback_groups.append(info)
                if cbg_varname:
                    cbg_var_names[cbg_varname] = cbg_display
                return

            # ---- declare_parameter ---------------------------------------
            if name == "declare_parameter":
                param_name = _first_string_literal(cursor) or ""
                param_type = _get_template_arg_type(cursor) or ""
                # Simplify std:: prefix from type
                param_type = re.sub(r"^std::", "", param_type)
                # Extract default value from the second argument.
                # AST children: [0]=implicit self, [1]=param name, [2]=default
                default_value: Any | None = None
                children = list(cursor.get_children())
                if len(children) >= 3:
                    default_value = _extract_literal_value(children[2])
                if param_name:
                    parameters.append(
                        ParameterInfo(
                            name=param_name,
                            type=param_type,
                            default_value=default_value,
                        )
                    )
                return

            # ---- Gap 4: add_parameter (Nav2 pattern) --------------------
            if name == "add_parameter":
                param_name = _first_string_literal(cursor) or ""
                if param_name:
                    parameters.append(ParameterInfo(name=param_name, type=""))
                return

            # ---- add_on_set_parameters_callback --------------------------
            if name == "add_on_set_parameters_callback":
                has_param_callback = True
                param_callback_name = _extract_callback_name_from_bind(cursor) or None
                return

            # ---- Nav2 declare_parameter helpers --------------------------
            if name in _NAV2_DECLARE_PARAM_HELPERS or name == "declare_parameter_if_not_declared":
                param_name = _first_string_literal(cursor) or ""
                if param_name:
                    parameters.append(ParameterInfo(name=param_name, type=""))
                return

            # ---- Nav2 wrapper publisher/subscriber (make_unique<T>) ------
            # Handles: make_unique<TwistPublisher>(node, "topic", qos)
            #          make_unique<TwistSubscriber>(node, "topic", qos, cb)
            if name in ("make_unique", "make_shared"):
                type_str = _get_template_arg_type(cursor) or ""
                # Strip namespace qualifiers to get the simple class name
                simple_type = type_str.rsplit("::", 1)[-1]

                # Gap 3: Resolve typedef aliases — if the simple type is not
                # recognized, attempt to resolve via libclang canonical type
                # or token-based typedef scanning.
                if simple_type not in (
                    _NAV2_PUBLISHER_WRAPPERS | _NAV2_SUBSCRIBER_WRAPPERS
                    | _NAV2_ACTION_SERVER_WRAPPERS
                ):
                    resolved = _resolve_typedef_simple_type(cursor, type_str)
                    if resolved:
                        simple_type = resolved

                if simple_type in _NAV2_PUBLISHER_WRAPPERS:
                    # Nav2 wrappers take (node, topic, ...), so the topic is
                    # argument index 1.
                    topic, topic_dynamic = _resolve_topic_argument(
                        cursor, simple_type, arg_index=1)
                    var_name = _infer_lhs_varname(cursor)
                    # Gap 5: use known wrapper message type
                    msg_type = _WRAPPER_MESSAGE_TYPES.get(simple_type, "")
                    publishers.append(PublisherInfo(
                        topic=topic, message_type=msg_type,
                        member_variable=var_name,
                        topic_dynamic=topic_dynamic,
                        unconditional=_here_unconditional(cond, unsure)))
                    publishers[-1]._kept_in = member_stores.get(_extent_key(cursor))
                    if var_name and topic:
                        publisher_var_map[var_name] = topic
                    return
                if simple_type in _NAV2_SUBSCRIBER_WRAPPERS:
                    # See the publisher-wrapper note above: topic is index 1.
                    topic, topic_dynamic = _resolve_topic_argument(
                        cursor, simple_type, arg_index=1)
                    cb_name = _extract_callback_name_from_bind(cursor)
                    var_name = _infer_lhs_varname(cursor)
                    # Gap 5: use known wrapper message type
                    msg_type = _WRAPPER_MESSAGE_TYPES.get(simple_type, "")
                    subscribers.append(SubscriberInfo(
                        topic=topic, message_type=msg_type,
                        callback=cb_name or "",
                        member_variable=var_name,
                        topic_dynamic=topic_dynamic))
                    return
                # Nav2 SimpleActionServer wrapper:
                # make_unique<SimpleActionServer<ActionType>>(node, action_name, cb, ...)
                if simple_type in _NAV2_ACTION_SERVER_WRAPPERS:
                    action_type = _get_template_arg_type(cursor) or ""
                    action_name = _first_string_literal(cursor) or ""
                    execute_cb = _extract_callback_name_from_bind(cursor)
                    var_name = _infer_lhs_varname(cursor)
                    action_servers.append(
                        ActionServerInfo(
                            action_name=action_name,
                            action_type=action_type,
                            accepted_callback=execute_cb,
                            member_variable=var_name,
                        )
                    )
                    return

            # ---- Gap 1: Helper method traversal -------------------------
            # If this is a call to a same-class method (this->initPubSub()
            # or just initPubSub()), recursively walk that method body.
            if class_method_bodies and _helper_depth < 3:
                callee_name = cursor.spelling
                if callee_name in class_method_bodies and callee_name not in _LIFECYCLE_METHODS:
                    helper_cursor = class_method_bodies[callee_name]
                    (
                        h_pubs, h_subs, h_timers,
                        h_srv_servers, h_srv_clients,
                        h_act_servers, h_act_clients,
                        h_cbg, h_params, h_has_pcb, h_pcb_name,
                        h_pub_map, h_svc_map, h_act_map,
                    ) = _walk_constructor(
                        helper_cursor, callbacks,
                        class_method_bodies=class_method_bodies,
                        _helper_depth=_helper_depth + 1,
                    )
                    here = _here_unconditional(cond, unsure)
                    for p in h_pubs:
                        if here is False:
                            # The helper itself runs only on some paths.
                            p.unconditional = False
                        elif here is None and p.unconditional is True:
                            p.unconditional = None
                    publishers.extend(h_pubs)
                    subscribers.extend(h_subs)
                    timers.extend(h_timers)
                    service_servers.extend(h_srv_servers)
                    service_clients.extend(h_srv_clients)
                    action_servers.extend(h_act_servers)
                    action_clients.extend(h_act_clients)
                    callback_groups.extend(h_cbg)
                    parameters.extend(h_params)
                    if h_has_pcb:
                        has_param_callback = True
                    if h_pcb_name and not param_callback_name:
                        param_callback_name = h_pcb_name
                    publisher_var_map.update(h_pub_map)
                    svc_client_var_map.update(h_svc_map)
                    act_client_var_map.update(h_act_map)
                    # Don't return — still recurse children for nested calls

        # Recurse
        for child in cursor.get_children():
            _walk(child, depth + 1, child_cond, in_lambda, child_unsure)

    _walk(constructor_cursor)
    _undecide_after_goto(constructor_cursor, publishers)
    if _helper_depth == 0:
        _undecide_unkept_publishers(constructor_cursor, publishers)

    # --- Gap 2: Resolve ${variable} topic/service/action names from params ---
    _resolve_placeholders_from_params(
        publishers, subscribers, service_servers, service_clients,
        action_servers, action_clients, parameters,
        publisher_var_map, svc_client_var_map, act_client_var_map,
    )

    return (
        publishers, subscribers, timers,
        service_servers, service_clients,
        action_servers, action_clients,
        callback_groups, parameters, has_param_callback, param_callback_name,
        publisher_var_map, svc_client_var_map, act_client_var_map,
    )


def _resolve_placeholders_from_params(
    publishers: list[PublisherInfo],
    subscribers: list[SubscriberInfo],
    service_servers: list[ServiceServerInfo],
    service_clients: list[ServiceClientInfo],
    action_servers: list[ActionServerInfo],
    action_clients: list[ActionClientInfo],
    parameters: list[ParameterInfo],
    publisher_var_map: dict[str, str],
    svc_client_var_map: dict[str, str],
    act_client_var_map: dict[str, str],
) -> None:
    """Resolve ``${variable}`` placeholders in topic/service/action names.

    When a topic name is ``${speed_limit_topic}`` and there is a declared
    parameter named ``speed_limit_topic`` with a string default value, replace
    the placeholder with the parameter's default value.
    """
    # Build a lookup: param_name -> default string value
    param_defaults: dict[str, str] = {}
    for p in parameters:
        if p.default_value is not None and isinstance(p.default_value, str):
            param_defaults[p.name] = p.default_value

    if not param_defaults:
        return

    placeholder_re = re.compile(r"^\$\{(\w+)\}$")

    def _try_resolve(name: str) -> str:
        m = placeholder_re.match(name)
        if m:
            var = m.group(1)
            # Match parameter name directly or with common suffixes stripped
            if var in param_defaults:
                return param_defaults[var]
            # Try matching: variable "cmd_vel_in_topic" -> param "cmd_vel_in_topic"
            for pname, pval in param_defaults.items():
                if pname == var or pname.replace("_topic", "") == var.replace("_topic", ""):
                    return pval
        return name

    for pub in publishers:
        old = pub.topic
        pub.topic = _try_resolve(pub.topic)
        if old != pub.topic:
            # The name resolved after all — clear the RCLLF-H004 flag so the
            # diagnostic does not fire on an endpoint whose topic *is* known.
            pub.topic_dynamic = False
        if pub.member_variable and old != pub.topic:
            publisher_var_map[pub.member_variable] = pub.topic

    for sub in subscribers:
        old_sub_topic = sub.topic
        sub.topic = _try_resolve(sub.topic)
        if old_sub_topic != sub.topic:
            sub.topic_dynamic = False

    for srv in service_servers:
        srv.service_name = _try_resolve(srv.service_name)

    for cli in service_clients:
        old = cli.service_name
        cli.service_name = _try_resolve(cli.service_name)
        if cli.member_variable and old != cli.service_name:
            svc_client_var_map[cli.member_variable] = cli.service_name

    for srv in action_servers:
        srv.action_name = _try_resolve(srv.action_name)

    for cli in action_clients:
        old = cli.action_name
        cli.action_name = _try_resolve(cli.action_name)
        if cli.member_variable and old != cli.action_name:
            act_client_var_map[cli.member_variable] = cli.action_name


def _infer_lhs_varname(call_cursor: Any) -> str | None:
    """Try to infer the variable name that the result of *call_cursor* is assigned to.

    Walks up via the parent's token stream to find an assignment like
    ``exclusive_group_ = create_callback_group(...)`` and returns
    ``exclusive_group_``.
    """
    # Heuristic: read the source text on the call's own line, before the call,
    # and look for a trailing assignment.
    #
    # Sliced as BYTES, not as a str. `extent.start.offset` is a libclang byte
    # offset, so indexing a decoded `str` with it silently skews by
    # (bytes - characters) for every multi-byte character earlier in the file.
    # One em dash in a comment (3 bytes, 1 character) shifts every later offset
    # by 2, which turned `  timer_ = ` into `  timer_ = th` and made this
    # return None for every call after it in the file. That is a silent
    # extraction failure, not a crash: the resource is still recorded, just
    # with `member_variable=None`, so `_detect_resets` can no longer match it
    # and `destroyed_in` stays unset.
    start_offset = call_cursor.extent.start.offset
    if start_offset is None:
        return None
    try:
        # The file the call is written in: a constructor in a header (a
        # base class) is not in the translation unit's own file.
        start_file = call_cursor.extent.start.file
        raw = _read_source_bytes(
            start_file.name if start_file is not None
            else call_cursor.translation_unit.spelling
        )
        # Look back to the start of the current *statement* (the nearest
        # preceding ';', '{' or '}'), not just the current line: an
        # assignment like ``cancel_timer_ =\n    this->create_wall_timer(...)``
        # (action_client_node.cpp) splits the variable name onto
        # the previous line, which a same-line-only prefix never sees. Safe
        # to widen unconditionally — the regex below is anchored to the end
        # of the prefix, so any unrelated code further back before the
        # statement boundary cannot change the match.
        stmt_start = max(
            raw.rfind(b";", 0, start_offset),
            raw.rfind(b"{", 0, start_offset),
            raw.rfind(b"}", 0, start_offset),
        ) + 1
        prefix = raw[stmt_start:start_offset].decode("utf-8", errors="replace")
        # Find assignment: "  exclusive_group_ = "
        m = re.search(r"(\w+)\s*=\s*$", prefix.strip())
        if m:
            return m.group(1)
    except Exception:
        pass
    return None
