# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Call-argument readers for the node analyser: chrono literals and timer
periods, QoS arguments and profiles (message_filters inputs included),
service-client call classification and callback-group options maps.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import os
import re
from fractions import Fraction
from typing import Any

from colcon_lf.node_analysis.clang_cursors import _cursor_tokens


# ---------------------------------------------------------------------------
# Chrono literal helpers
# ---------------------------------------------------------------------------

# Exact milliseconds per unit. The binding matches a timer by its
# exact period in nanoseconds, and the generator floors the exact decimal of
# period_ms (policies.period_ms_to_ns). A float product such as 5 * 1e-6 is
# 4.9999999999999996e-06 ms, which floors to 4 ns for a 5 ns timer, so the
# literal is scaled exactly and rounded to the nearest float once, whose
# shortest repr is the literal's own decimal.
_CHRONO_SUFFIXES: dict[str, Fraction] = {
    "ns": Fraction(1, 1_000_000),
    "us": Fraction(1, 1_000),
    "ms": Fraction(1),
    "s": Fraction(1_000),
    "min": Fraction(60_000),
    "h": Fraction(3_600_000),
}


def _chrono_ms(value: str, multiplier: Fraction, exact: bool = True) -> float | None:
    """Milliseconds of the literal *value* in a unit of *multiplier* ms.

    With *exact*, None when no float carries the value exactly. A float holds
    about 16 significant digits, so a literal such as 10000000000000001ns
    (10000000000.000001 ms) rounds to 10000000000.000002 ms, one ns longer
    than the timer, and no handle would fit its RID. None leaves the period
    unresolved, which the R001 gate refuses by name instead.
    """
    try:
        ms = Fraction(value) * multiplier
    except (ValueError, ZeroDivisionError):
        return None
    out = float(ms)
    if exact and Fraction(repr(out)) != ms:
        return None
    return out


def _parse_chrono_ms(tokens: list[str]) -> float | None:
    """Return milliseconds from a token sequence like ``['500', 'ms']``."""
    if len(tokens) < 2:
        return None
    multiplier = _CHRONO_SUFFIXES.get(tokens[1])
    if multiplier is None:
        return None
    return _chrono_ms(tokens[0], multiplier)


def _extract_timer_period(cursor: Any) -> float | None:
    """Extract timer period in ms from a ``create_wall_timer`` CALL_EXPR.

    Handles both combined tokens (``500ms``) and split tokens (``500`` + ``ms``).
    The first argument is the second child of the CALL_EXPR (index 1, after the
    MEMBER_REF_EXPR method reference).
    """
    # Check second child — it's the chrono-duration argument.
    children = list(cursor.get_children())
    if len(children) < 2:
        return None
    return _duration_ms(children[1])


# rclcpp::Duration factories whose one literal argument is in the named unit
# (the free rclcpp::create_timer takes an rclcpp::Duration).
_DURATION_FACTORIES: dict[str, Fraction] = {
    "from_seconds": Fraction(1_000),
    "from_nanoseconds": Fraction(1, 1_000_000),
}
# std::chrono duration types whose constructor takes one integer count in the
# named unit: std::chrono::milliseconds(33) (tf_broadcaster_example's timer).
_CHRONO_TYPES: dict[str, Fraction] = {
    "nanoseconds": _CHRONO_SUFFIXES["ns"],
    "microseconds": _CHRONO_SUFFIXES["us"],
    "milliseconds": _CHRONO_SUFFIXES["ms"],
    "seconds": _CHRONO_SUFFIXES["s"],
    "minutes": _CHRONO_SUFFIXES["min"],
    "hours": _CHRONO_SUFFIXES["h"],
}
_INT_LITERAL = re.compile(r"(\d+)[uUlL]*")
# A decimal integer or floating literal (0.25, 1e-1, .5f, 50000000LL); group 1 is
# the value without its suffix.
_NUMBER_LITERAL = re.compile(r"((?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)[fFlLuU]*")


def _duration_ms(duration_child: Any) -> float | None:
    """Milliseconds of one duration argument: a chrono literal or an rclcpp::Duration of one."""
    tokens = _cursor_tokens(duration_child)
    if not tokens:
        return None
    # rclcpp::Duration::from_seconds(0.05) / from_nanoseconds(50000000): exactly
    # one numeric literal between the parentheses, nothing else.
    for i, tok in enumerate(tokens):
        mult = _DURATION_FACTORIES.get(tok)
        if mult is None:
            continue
        inner = tokens[i + 1:]
        lit = _NUMBER_LITERAL.fullmatch(inner[1]) if len(inner) == 3 else None
        if lit is not None and inner[0] == "(" and inner[2] == ")":
            return _chrono_ms(lit.group(1), mult)
        return None
    # std::chrono::milliseconds(33): the whole argument is one duration
    # constructor of one integer literal.
    if (len(tokens) >= 4 and tokens[-4] in _CHRONO_TYPES and tokens[-3] == "("
            and tokens[-1] == ")"):
        prefix = tokens[:-4]
        lit = _INT_LITERAL.fullmatch(tokens[-2])
        if lit is not None and prefix in ([], ["std", "::", "chrono", "::"],
                                          ["chrono", "::"]):
            return _chrono_ms(lit.group(1), _CHRONO_TYPES[tokens[-4]])
    # Combined token like "500ms" or "1s"
    for tok in tokens:
        for suffix, mult in _CHRONO_SUFFIXES.items():
            if tok.endswith(suffix) and tok[:-len(suffix)].replace(".", "", 1).isdigit():
                ms = _chrono_ms(tok[:-len(suffix)], mult)
                if ms is not None:
                    return ms
    # Separate tokens: ["500", "ms"]
    return _parse_chrono_ms(tokens[:2])


# Named QoS profiles recognized by ``_extract_qos_attrs`` (Phase 5 hardening).
# Each entry is
# the materialized attrs a bare use of that profile name implies. Depth for
# ``rclcpp::SensorDataQoS()`` / ``rmw_qos_profile_sensor_data`` is 5 (the
# actual rclcpp/rmw default; verify against the
# installed rclcpp when running inside the dev container, not just this
# table).
_NAMED_QOS_PROFILES: dict[str, dict] = {
    "SensorDataQoS": {
        "reliability": "best_effort",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 5,
    },
    "rmw_qos_profile_sensor_data": {
        "reliability": "best_effort",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 5,
    },
    "SystemDefaultsQoS": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
    },
}


def _named_qos_profile(tokens: list[str]) -> dict | None:
    """Return the materialized attrs for a recognized named QoS profile, if any.

    Matches whole identifier tokens only, so neither a string
    literal nor a longer identifier that contains a profile name counts.
    """
    for name, attrs in _NAMED_QOS_PROFILES.items():
        if name in tokens:
            return attrs
    return None


# QoS keywords recognized by ``_extract_qos_attrs``. A value is
# set only by a chained builder call (``.best_effort()``, ``->reliable()``) or
# by a whole enum token. String literals and identifiers that merely contain
# one of these words never count.
_QOS_CHAINED_CALLS: dict[str, tuple[str, str]] = {
    "best_effort": ("reliability", "best_effort"),
    "reliable": ("reliability", "reliable"),
    "transient_local": ("durability", "transient_local"),
    "durability_volatile": ("durability", "volatile"),
    "keep_all": ("history", "keep_all"),
    "keep_last": ("history", "keep_last"),
}
_QOS_ENUM_TOKENS: dict[str, tuple[str, str]] = {
    "BEST_EFFORT": ("reliability", "best_effort"),
    "RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT": ("reliability", "best_effort"),
    "RELIABLE": ("reliability", "reliable"),
    "RMW_QOS_POLICY_RELIABILITY_RELIABLE": ("reliability", "reliable"),
    "TRANSIENT_LOCAL": ("durability", "transient_local"),
    "RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL": ("durability", "transient_local"),
    "VOLATILE": ("durability", "volatile"),
    "RMW_QOS_POLICY_DURABILITY_VOLATILE": ("durability", "volatile"),
    "KEEP_ALL": ("history", "keep_all"),
    "RMW_QOS_POLICY_HISTORY_KEEP_ALL": ("history", "keep_all"),
    "KEEP_LAST": ("history", "keep_last"),
    "RMW_QOS_POLICY_HISTORY_KEEP_LAST": ("history", "keep_last"),
}
# Precedence when both values of a field appear (kept from the substring
# matcher): best_effort over reliable, transient_local over volatile,
# keep_all over keep_last.
_QOS_PRECEDENCE: dict[str, tuple[str, str]] = {
    "reliability": ("best_effort", "reliable"),
    "durability": ("transient_local", "volatile"),
    "history": ("keep_all", "keep_last"),
}
_STRING_LITERAL_RE = re.compile(r"""^(?:u8|u|U|L)?R?["']""")


def _qos_keyword_values(tokens: list[str]) -> dict[str, set[str]]:
    """Collect the QoS values each field is set to by chained calls or enum tokens."""
    found: dict[str, set[str]] = {}
    for i, tok in enumerate(tokens):
        hit = _QOS_ENUM_TOKENS.get(tok)
        if hit is None and i > 0 and tokens[i - 1] in (".", "->"):
            hit = _QOS_CHAINED_CALLS.get(tok)
        if hit is not None:
            found.setdefault(hit[0], set()).add(hit[1])
    return found


# Calls that only read a QoS object passed to them (``const rclcpp::QoS &``).
# ``subscribe`` is ``message_filters::Subscriber::subscribe``, which takes its
# QoS by value or by const reference; a ``subscribe`` declared
# outside namespace ``message_filters`` may take ``rmw_qos_profile_t &`` and
# change it, so only the message_filters one counts (``_is_reading_call``).
_QOS_READING_CALLS = frozenset({"create_publisher", "create_subscription", "subscribe"})
_QOS_NAMESPACED_READS = {"subscribe": "message_filters"}


def _is_reading_call(call: Any) -> bool:
    """True iff the CALL_EXPR *call* is a QoS-reading call (``_QOS_READING_CALLS``).

    A name in ``_QOS_NAMESPACED_READS`` counts only when the called declaration
    sits inside that namespace; an unresolved callee does not count.
    """
    if call.spelling not in _QOS_READING_CALLS:
        return False
    ns = _QOS_NAMESPACED_READS.get(call.spelling)
    if ns is None:
        return True
    from clang.cindex import CursorKind
    decl = call.referenced
    while decl is not None and decl.kind != CursorKind.TRANSLATION_UNIT:
        if decl.kind == CursorKind.NAMESPACE and decl.spelling == ns:
            return True
        decl = decl.semantic_parent
    return False


# ``rclcpp::QoS::get_rmw_qos_profile()`` hands out the profile the QoS object
# holds. Its non-const overload returns a reference, so the call
# is a read only when its result is itself read: the ancestor above the call
# decides, as for a plain reference to the variable.
_QOS_PROFILE_GETTERS = frozenset({"get_rmw_qos_profile"})
# One-argument constructor calls that copy a QoS: ``rclcpp::QoS(qos)`` and the
# implicit ``rmw_qos_profile_t`` copy of ``qos.get_rmw_qos_profile()`` passed
# by value. The copy's own use decides.
_QOS_COPY_TYPES = frozenset({"QoS", "rmw_qos_profile_s"})


def _qos_ref_target(expr: Any) -> Any | None:
    """The local ``VarDecl`` a QoS argument names, or None.

    Walks down single-child wrappers (implicit casts, the copy constructor
    ``QoS(qos)``) to a ``DECL_REF_EXPR`` and returns its referenced
    declaration when that is a variable declared inside a function body.
    """
    from clang.cindex import CursorKind
    node = expr
    for _ in range(8):
        if node.kind == CursorKind.DECL_REF_EXPR:
            ref = node.referenced
            if ref is None or ref.kind != CursorKind.VAR_DECL:
                return None
            parent = ref.semantic_parent
            if parent is None or parent.kind not in (
                    CursorKind.CONSTRUCTOR, CursorKind.CXX_METHOD, CursorKind.FUNCTION_DECL,
                    CursorKind.FUNCTION_TEMPLATE, CursorKind.LAMBDA_EXPR):
                return None
            return ref
        children = list(node.get_children())
        if len(children) != 1:
            return None
        node = children[0]
    return None


def _var_initializer(var: Any) -> Any | None:
    """The initializer expression of a ``VarDecl`` (its last expression child)."""
    exprs = [c for c in var.get_children() if c.kind.is_expression()]
    return exprs[-1] if exprs else None


def _uses_are_reads(var: Any) -> bool:
    """True iff every reference to the local *var* in its function only reads it.

    A read is an argument of a QoS-reading call (``create_publisher`` /
    ``create_subscription``) or the initializer of another variable held by
    value (a copy). Anything else (a chained ``qos.reliable()`` statement, an
    assignment, a pass to an unknown function, a reference or pointer alias
    such as ``auto & alias = qos;``) may change the profile after its
    declaration, so the variable is not followed.
    """
    from clang.cindex import CursorKind, TypeKind
    aliases = (TypeKind.LVALUEREFERENCE, TypeKind.RVALUEREFERENCE, TypeKind.POINTER)
    func = var.semantic_parent
    ok = True

    def visit(node: Any, chain: list) -> None:
        nonlocal ok
        if not ok:
            return
        if node.kind == CursorKind.DECL_REF_EXPR and node.referenced is not None \
                and node.referenced == var:
            # The nearest ancestor that is not a single-child wrapper decides.
            for anc in reversed(chain):
                if anc.kind in (CursorKind.UNEXPOSED_EXPR, CursorKind.PAREN_EXPR):
                    continue
                if anc.kind == CursorKind.CALL_EXPR and anc.spelling in _QOS_COPY_TYPES \
                        and len(list(anc.get_children())) == 1:
                    continue  # copy constructor
                if anc.kind in (CursorKind.MEMBER_REF_EXPR, CursorKind.CALL_EXPR) \
                        and anc.spelling in _QOS_PROFILE_GETTERS \
                        and len(list(anc.get_children())) == 1:
                    continue  # qos.get_rmw_qos_profile(): its use decides
                if anc.kind == CursorKind.CALL_EXPR and _is_reading_call(anc):
                    return
                if anc.kind == CursorKind.VAR_DECL and anc.type.kind not in aliases:
                    return
                ok = False
                return
            ok = False
            return
        chain.append(node)
        for child in node.get_children():
            visit(child, chain)
        chain.pop()

    visit(func, [])
    return ok


def _qos_argument(cursor: Any, index: int = 2) -> Any | None:
    """The QoS argument of a create_publisher/create_subscription call (children[2]).

    *index* is the argument's child index: 3 for a message_filters
    ``member.subscribe(this, "topic", qos, ...)`` call.

    A local variable (``auto qos = rclcpp::QoS(...).reliable(); ...
    create_publisher<T>("t", qos)``) resolves to its initializer, following
    copies (``auto qos_a = qos;``) to the first initializer that names no
    variable, but only when no statement in the function can change any link
    after its declaration (``_uses_are_reads``). Otherwise, and on a cycle
    (``rclcpp::QoS q = q;``), the current expression is returned, which stays
    unresolved (RCLLF-H000).
    """
    children = list(cursor.get_children())
    if len(children) <= index:
        return None
    expr = children[index]
    seen: set = set()
    while True:
        try:
            var = _qos_ref_target(expr)
            if var is None or var.hash in seen or not _uses_are_reads(var):
                return expr
            seen.add(var.hash)
            init = _var_initializer(var)
        except (AttributeError, ValueError):
            # Following is best effort: a cursor it cannot walk keeps the
            # expression reached so far, so an inline QoS is never lost.
            return expr
        if init is None:
            return expr
        expr = init


def _mf_subscribe_call(tu: Any, class_cursor: Any, files: set[str], member: str,
                       topic: str, qos_args: str) -> Any | None:
    """The AST call ``member.subscribe(this, "topic", qos, ...)`` of a message_filters input.

    The source scan (``message_filters_scan``) finds the input,
    this finds the same call in the AST so its QoS argument (child 3, after
    the callee, ``this`` and the topic) resolves like a create_subscription
    QoS, local variables included. Only a call inside a method or constructor
    of *class_cursor* whose QoS argument has the scanned spelling counts, and
    only when exactly one does. Otherwise (the AST degrades without the
    message_filters headers) None, and the caller keeps the scan's reading.
    Only top-level declarations from *files* (the node's source and header)
    are walked, not the included rclcpp headers.
    """
    from clang.cindex import CursorKind
    from colcon_lf.node_analysis.message_filters_scan import _norm
    want = _norm(qos_args)
    found = []
    # libclang gives an expression no semantic parent, so the walk starts at
    # the class's own constructors and methods (their definitions).
    funcs = [f for top in tu.cursor.get_children()
             if top.location.file is not None
             and os.path.realpath(str(top.location.file)) in files
             for f in top.walk_preorder()
             if f.kind in (CursorKind.CONSTRUCTOR, CursorKind.CXX_METHOD)
             and f.is_definition() and f.semantic_parent == class_cursor]
    calls = (cur for f in funcs for cur in f.walk_preorder())
    for cur in calls:
        if cur.kind != CursorKind.CALL_EXPR or cur.spelling != "subscribe":
            continue
        children = list(cur.get_children())
        if len(children) < 4 or children[0].kind != CursorKind.MEMBER_REF_EXPR:
            continue
        base = list(children[0].get_children())
        if len(base) != 1 or base[0].spelling != member:
            continue
        if f'"{topic}"' not in _cursor_tokens(children[2]):
            continue
        if _norm("".join(_cursor_tokens(children[3]))) != want:
            continue
        found.append(cur)
    return found[0] if len(found) == 1 else None


def _mf_input_qos(tu: Any, class_cursor: Any, files: set[str], inp: Any) -> dict:
    """QoS fields of one message_filters input.

    The scan's text reading (``qos_from_args``) covers an absent argument
    (``rmw_qos_profile_default``) and the literal forms. A QoS argument it
    cannot read, such as a local ``rclcpp::QoS`` variable passed as
    ``qos.get_rmw_qos_profile()``, resolves through the create_subscription
    helpers on the AST call (``_extract_qos_depth`` / ``_extract_qos_attrs``,
    argument index 3). A field neither resolves stays None: unknown, never a
    silent default (RCLLF-H000/H001).
    """
    from colcon_lf.node_analysis import message_filters_scan
    text = message_filters_scan.qos_from_args(inp.qos_args)
    fields = {**text, "qos_deadline_ms": None}
    if inp.qos_args is None:
        return fields
    try:
        call = _mf_subscribe_call(tu, class_cursor, files, inp.member, inp.topic,
                                  inp.qos_args)
    except Exception:
        call = None
    if call is None:
        return fields
    depth = _extract_qos_depth(call, 3)
    attrs = _materialize_qos_defaults(depth, _extract_qos_attrs(call, 3))
    fields["qos_deadline_ms"] = attrs["deadline_ms"]
    if depth is not None or text["qos_depth"] is None:
        fields.update(qos_depth=depth, qos_reliability=attrs["reliability"],
                      qos_durability=attrs["durability"], qos_history=attrs["history"])
    return fields


def _extract_keep_last_depth(qos_child: Any) -> int | None:
    """Return the argument of a chained ``.keep_last(n)`` call, if present.

    ``.keep_last(n)`` is the most specific depth statement in a QoS builder
    chain — it must win over the base ``QoS(depth)`` /
    ``KeepLast(m)`` constructor's own literal. Only the call's own argument
    subtree is searched (``get_children()[1:]``, skipping the
    ``MemberRefExpr`` callee at index 0) so the base constructor's literal
    nested inside the callee's receiver expression is never picked up by
    mistake.
    """
    from clang.cindex import CursorKind
    for desc in qos_child.walk_preorder():
        if desc.kind != CursorKind.CALL_EXPR or desc.spelling != "keep_last":
            continue
        call_children = list(desc.get_children())
        arg_roots = call_children[1:] if len(call_children) > 1 else call_children
        for root in arg_roots:
            for sub in root.walk_preorder():
                if sub.kind == CursorKind.INTEGER_LITERAL:
                    toks = _cursor_tokens(sub)
                    if toks:
                        try:
                            return int(toks[0])
                        except ValueError:
                            pass
        # A `.keep_last(...)` call was found but its argument literal could
        # not be read (e.g. a non-literal expression) — stop looking at
        # further `.keep_last()` calls but let the caller fall back to the
        # base-constructor search below rather than reporting no depth.
        break
    return None


def _extract_qos_depth(cursor: Any, index: int = 2) -> int | None:
    """Extract queue depth from the QoS argument of create_publisher/create_subscription.

    The QoS argument is children[2] (after the implicit self and topic), a
    local QoS variable resolved to its initializer (``_qos_argument``).
    Handles the bare-integer case: ``create_publisher<T>("topic", 10)`` and
    named-profile recognition (``rclcpp::SensorDataQoS()`` etc., Phase 5
    hardening) — a named profile with no literal integer in its token stream
    still materializes a depth from ``_NAMED_QOS_PROFILES``. A chained
    ``.keep_last(n)`` call overrides the base constructor's
    depth, matching real ``rclcpp::QoS`` semantics.
    """
    try:
        from clang.cindex import CursorKind
        qos_child = _qos_argument(cursor, index)
        if qos_child is None:
            return None

        keep_last_depth = _extract_keep_last_depth(qos_child)
        if keep_last_depth is not None:
            return keep_last_depth

        for desc in qos_child.walk_preorder():
            if desc.kind == CursorKind.INTEGER_LITERAL:
                toks = _cursor_tokens(desc)
                if toks:
                    try:
                        return int(toks[0])
                    except ValueError:
                        pass
        # No integer literal (e.g. a bare named-profile expression) — fall
        # back to the named-profile table.
        tokens = [t for t in _cursor_tokens(qos_child) if not _STRING_LITERAL_RE.match(t)]
        profile = _named_qos_profile(tokens)
        if profile is not None:
            return profile.get("depth")
    except Exception:
        pass
    return None


def _extract_qos_attrs(cursor: Any, index: int = 2) -> dict:
    """Extract QoS reliability/durability/history/deadline from a create_publisher/subscription call.

    Scans the token stream of the QoS argument (children[2]) for known method names
    chained on a ``rclcpp::QoS`` object, and recognizes named QoS profiles
    (``rclcpp::SensorDataQoS()``, ``SystemDefaultsQoS()``,
    ``rmw_qos_profile_sensor_data``, Phase 5 hardening) so a
    profile expression materializes attrs even with no chained method calls.
    Returns a dict with keys: ``reliability``, ``durability``, ``history``,
    ``deadline_ms`` (all may be None if genuinely unparseable).
    """
    result: dict = {"reliability": None, "durability": None, "history": None, "deadline_ms": None}
    try:
        qos_child = _qos_argument(cursor, index)
        if qos_child is None:
            return result
        # String literals never carry a QoS setting: a topic
        # name like "best_effort_topic" passed to a QoS helper is not one.
        tokens = [t for t in _cursor_tokens(qos_child) if not _STRING_LITERAL_RE.match(t)]
        token_str = " ".join(tokens)

        # Named-profile recognition first: a bare `rclcpp::SensorDataQoS()`
        # (no chained .best_effort()/.keep_last() calls) still materializes
        # attrs from the table. Chained method calls below can still override
        # individual fields (e.g. `rclcpp::SensorDataQoS().reliable()`).
        profile = _named_qos_profile(tokens)
        if profile is not None:
            result["reliability"] = profile.get("reliability")
            result["durability"] = profile.get("durability")
            result["history"] = profile.get("history")

        # Reliability, durability, history from chained calls and enum tokens
        found = _qos_keyword_values(tokens)
        for field, (first, second) in _QOS_PRECEDENCE.items():
            values = found.get(field, set())
            if first in values:
                result[field] = first
            elif second in values:
                result[field] = second

        # Deadline: look for .deadline(std::chrono::...) argument
        dl_match = re.search(r"deadline\s*\(\s*(\d+)\s*(ms|us|ns|s)\b", token_str)
        if dl_match:
            # A QoS deadline is not matched by its exact ns, nearest float is fine.
            result["deadline_ms"] = _chrono_ms(
                dl_match.group(1), _CHRONO_SUFFIXES[dl_match.group(2)], exact=False)
    except Exception:
        pass
    return result


def _materialize_qos_defaults(depth: int | None, attrs: dict) -> dict:
    """Materialize ROS2 defaults for a bare-int (or otherwise-unqualified) QoS argument.

    Phase 5 hardening: ``create_subscription<T>("t", 10, cb)``'s
    QoS argument token stream is just ``10`` — no chained method calls and no
    named profile — so *every* field in ``attrs`` stays ``None`` even though
    ``rclcpp::QoS(10)`` unambiguously means the ROS2 default profile:
    reliable / volatile / keep_last. Without this step ``None`` conflates
    "materialized reliable" with "could not parse" — the exact tri-state bug
    RCLLF-H000 exists to make visible. Only fills fields that are still
    ``None`` after ``_extract_qos_attrs`` — an explicit ``.best_effort()`` (or
    a named profile) is never overridden.

    Only applies when *depth* was resolved (i.e. the QoS argument was
    recognized as *some* QoS expression, not just entirely unparseable) —
    an unresolved depth alongside all-None attrs means the QoS argument
    itself could not be understood at all, which should stay ``None``
    (genuinely unknown, RCLLF-H000).
    """
    if depth is None:
        return attrs
    materialized = dict(attrs)
    if materialized.get("reliability") is None:
        materialized["reliability"] = "reliable"
    if materialized.get("durability") is None:
        materialized["durability"] = "volatile"
    if materialized.get("history") is None:
        materialized["history"] = "keep_last"
    return materialized


def _extract_timer_offset(period_ms: float | None) -> float:
    """Start offset of a timer in ms: its period, or 0.0 when the period is unknown.

    rclcpp has no offset argument. ``create_wall_timer(period, callback, group,
    autostart)``, ``Node::create_timer(period, callback, group)`` and the free
    ``rclcpp::create_timer(node, clock, period, callback, group, autostart)``
    all start the timer at creation, and the first call comes one period later.
    The LF timer gets that period as its offset, so its first tick is one period
    after the start tag, as in a stock run. An unresolved period (RCLLF-R001)
    gives 0.0; the ``execution.yaml`` period override then sets the offset too
    (``verb/generate.py``). ``nodes.<node>.timers.<timer>.offset`` overrides it.
    """
    return period_ms if period_ms is not None else 0.0


# A wait for the service response after async_send_request in the same method.
# Executor spins run the response callback in place, a
# member wait()/wait_for()/wait_until() is a condition variable or a future,
# and a sleep inside a loop polls a flag the response callback sets.
_SPIN_WAIT_CALLS = {"spin_some", "spin_once", "spin_all", "spin_until_future_complete"}
_MEMBER_WAIT_CALLS = {"wait", "wait_for", "wait_until"}
_SLEEP_CALLS = {"sleep_for", "sleep_until"}
_LOOP_KEYWORDS = {"while", "for", "do"}


def _waits_after_send(tokens: list[str]) -> bool:
    """True when a method waits for a response after its ``async_send_request`` call.

    Only the tokens after the call's closing parenthesis count, so a response
    callback passed as an argument (which may call ``future.get()``) is skipped.
    """
    try:
        start = tokens.index("async_send_request")
    except ValueError:
        return False
    depth = 0
    end = len(tokens)
    for i in range(start + 1, len(tokens)):
        if tokens[i] == "(":
            depth += 1
        elif tokens[i] == ")":
            depth -= 1
            if depth == 0:
                end = i
                break
    tail = tokens[end + 1:]
    called = {
        (tail[j - 1] if j > 0 else "", t)
        for j, t in enumerate(tail[:-1]) if tail[j + 1] == "("
    }
    names = {name for _, name in called}
    if names & _SPIN_WAIT_CALLS:
        return True
    if any(prev in (".", "->") and name in _MEMBER_WAIT_CALLS for prev, name in called):
        return True
    return bool(names & _SLEEP_CALLS and set(tail) & _LOOP_KEYWORDS)


def _classify_service_client_call(method_cursor: Any) -> str | None:
    """Classify the call style of a service client by scanning the enclosing method body.

    Scans the full token stream of the method cursor for patterns following
    ``async_send_request``:
    - ``spin_until_future_complete`` → "blocking_spin"
    - A lambda or function pointer as second arg to async_send_request → "async_callback",
      unless the method then waits for the response → "blocking_wait"
    - ``.wait (`` or ``.wait_for (`` or ``.get (`` on a future variable → "blocking_future"
    - Without a callback argument, a spin, member wait or sleep loop after the call
      → "blocking_wait"
    - Otherwise → None (undetermined)
    """
    try:
        tokens = _cursor_tokens(method_cursor)
        token_str = " ".join(tokens)

        if "spin_until_future_complete" in token_str:
            return "blocking_spin"

        # Check async_callback first: async_send_request with a lambda/bind as second arg.
        # Must precede the blocking_future check because a lambda body may contain .get()
        # on the SharedFuture arg, which would otherwise trigger a false blocking_future.
        async_match = re.search(r"async_send_request\s*\(", token_str)
        if async_match:
            rest = token_str[async_match.end():]
            if re.search(r",\s*(?:\[|\bstd\s*::\s*bind\b|\bstd\s*::\s*function\b)", rest):
                return "blocking_wait" if _waits_after_send(tokens) else "async_callback"

        # Heuristic: look for future variable followed by .wait( / .wait_for( / .get(
        if re.search(r"\.\s*(?:wait|wait_for|get)\s*\(", token_str):
            return "blocking_future"

        if async_match and _waits_after_send(tokens):
            return "blocking_wait"

    except Exception:
        pass
    return None


def _extract_trailing_callback_group(
    cursor: Any,
    cbg_var_names: dict[str, str],
) -> str | None:
    """Return the resolved callback-group name if any token in *cursor* matches
    a known group variable.

    Uses the same token-scan strategy as the create_wall_timer branch: walk
    all tokens in the call expression and return the first cbg_var_names match.
    Returns None when no group variable is present (meaning the node's default
    callback group applies — the same convention used for TimerInfo).
    """
    if not cbg_var_names:
        return None
    for tok in _cursor_tokens(cursor):
        if tok in cbg_var_names:
            return cbg_var_names[tok]
    return None


def _extract_enum_arg(cursor: Any) -> str | None:
    """Extract a trailing enum identifier from a call like ``create_callback_group(Type::Value)``."""
    tokens = _cursor_tokens(cursor)
    # Tokens look like: create_callback_group ( rclcpp :: CallbackGroupType :: MutuallyExclusive )
    # We want the last identifier before the closing paren.
    try:
        paren_close = len(tokens) - 1 - tokens[::-1].index(")")
        for i in range(paren_close - 1, -1, -1):
            t = tokens[i]
            if t.isidentifier() and t not in ("rclcpp", "CallbackGroupType"):
                return t
    except ValueError:
        pass
    return None


def _build_options_map(constructor_cursor: Any) -> dict[str, str]:
    """Scan the constructor body for SubscriptionOptions/PublisherOptions assignments.

    Detects the pattern::

        sub_options.callback_group = exclusive_group_;

    Returns a mapping ``{options_var_name: cbg_member_spelling}``, e.g.
    ``{"sub_options": "exclusive_group_"}``.
    """
    result: dict[str, str] = {}
    for cur in constructor_cursor.walk_preorder():
        tokens = [t.spelling for t in cur.get_tokens()]
        if "callback_group" not in tokens or "=" not in tokens:
            continue
        try:
            eq_idx = tokens.index("=")
        except ValueError:
            continue
        # Expect layout:  options_var  .  callback_group  =  group_member
        if (
            eq_idx >= 3
            and tokens[eq_idx - 1] == "callback_group"
            and tokens[eq_idx - 2] in (".", "->")
            and eq_idx + 1 < len(tokens)
        ):
            options_var = tokens[eq_idx - 3]
            group_member = tokens[eq_idx + 1].rstrip(";")
            result[options_var] = group_member
    return result
