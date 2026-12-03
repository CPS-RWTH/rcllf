# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Translation-unit scans for the node analyser: detected includes
(message_filters, tf2_ros), ``take`` calls, ROS sleep calls and the
component registration macro.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

from typing import Any

from colcon_lf.node_analysis.clang_toolchain import _preorder
from colcon_lf.node_analysis.clang_cursors import _cursor_tokens


# ---------------------------------------------------------------------------
# Include-directive scan (Phase 5: RCLLF-H003 message_filters detection)
# ---------------------------------------------------------------------------

# v1 allowlist for the include scan (00_design.md section 3.1).
# Extend this set, not the scan mechanism, when a new source-level hazard
# needs an include-based signal. "tf2_ros" (T5) covers
# tf2_ros::Buffer/TransformListener (both spelled with the tf2_ros
# namespace token, matching either as an #include spelling or a bare
# token/namespace-qualified reference) and, transitively, lookupTransform/
# canTransform calls made through such a buffer.
_DETECTED_INCLUDES_ALLOWLIST = ("message_filters", "tf2_ros")

# Member calls that publish through a publisher member: rclcpp's publish and a
# tf2_ros broadcaster's sendTransform, whose member the tf2 scan
# maps to /tf or /tf_static in publisher_var_map.
_PUBLISH_CALL_NAMES = ("publish", "sendTransform")


def _scan_detected_includes(tu: Any) -> list[str]:
    """Scan include directives + raw tokens for allowlisted spellings.

    Deliberately an include-directive + token/spelling scan, *not* AST
    instantiation matching: ``message_filters::Subscriber<M>``
    is a VAR_DECL/constructor call the constructor walker never visits (it
    dispatches on ``create_subscription`` spellings only), and — more
    importantly — missing third-party headers (the common case; message_filters
    is rarely on this machine's include path) leave the type unresolved, so
    AST-based matching degrades to nothing exactly when it's needed most.
    ``CursorKind.INCLUSION_DIRECTIVE`` cursors are available because
    ``parse_node`` parses with ``PARSE_DETAILED_PROCESSING_RECORD``.

    Returns the sorted, deduplicated subset of ``_DETECTED_INCLUDES_ALLOWLIST``
    found either as an ``#include`` spelling or as a bare token/spelling
    anywhere in the translation unit (covers both
    ``#include "message_filters/subscriber.h"`` and any stray textual
    reference, e.g. a fully-qualified ``message_filters::Subscriber`` even if
    the header itself failed to resolve).
    """
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return []

    found: set[str] = set()

    try:
        for cursor in _preorder(tu):
            if cursor.kind != CursorKind.INCLUSION_DIRECTIVE:
                continue
            spelling = (cursor.spelling or "").lower()
            for entry in _DETECTED_INCLUDES_ALLOWLIST:
                if entry in spelling:
                    found.add(entry)
    except Exception:
        pass

    # Fallback / supplement: raw token scan across the whole file. This is
    # robust to unresolved headers (the include directive may still be
    # present in the token stream even if libclang can't attach it as an
    # INCLUSION_DIRECTIVE cursor in every configuration) and to
    # namespace-qualified spellings appearing in code even without a
    # resolvable include.
    try:
        for tok in tu.cursor.get_tokens():
            spelling = tok.spelling
            for entry in _DETECTED_INCLUDES_ALLOWLIST:
                if entry in spelling:
                    found.add(entry)
    except Exception:
        pass

    return sorted(found)


# ---------------------------------------------------------------------------
# Explicit take() call scan (T5: RCLLF-R002 detection)
# ---------------------------------------------------------------------------

# Subscription-side pull methods (`rclcpp::SubscriptionBase`): explicit take
# bypasses the callback-delivered path LF's runtime binding assumes.
_TAKE_CALL_NAMES = ("take", "take_serialized", "take_loaned")


def _scan_take_calls(tu: Any) -> list[str]:
    """Narrow member-call token scan for explicit ``take``/``take_serialized``/``take_loaned``.

    Same rationale as ``_scan_detected_includes`` (a token scan, not AST
    instantiation matching) but *narrower*: unlike an include
    spelling, "take" alone is a common identifier (a local variable, a
    parameter name) and a bare-token scan would false-positive constantly.
    This requires the member-call shape ``. take (`` / ``-> take (`` in the
    raw token stream, which is specific to a call on a subscription handle
    (``sub_->take(...)``) without needing the subscription's static type to
    resolve (robust to the same missing-header cases the include scan
    guards against).
    """
    found: set[str] = set()
    try:
        tokens = [t.spelling for t in tu.cursor.get_tokens()]
    except Exception:
        return []

    n = len(tokens)
    for i, tok in enumerate(tokens):
        if tok not in _TAKE_CALL_NAMES:
            continue
        if i < 1 or i + 1 >= n:
            continue
        if tokens[i - 1] not in (".", "->"):
            continue
        if tokens[i + 1] != "(":
            continue
        found.add(tok)

    return sorted(found)


# ---------------------------------------------------------------------------
# ROS-time sleep scan (RCLLF-H008 detection)
# ---------------------------------------------------------------------------

_SLEEP_CALL_NAMES = ("sleep_for", "sleep_until")


def _scan_ros_sleep_calls(tu: Any) -> list[str]:
    """Token scan for ``get_clock ( ) -> sleep_for|sleep_until (``.

    The node's own clock (``get_clock()``) follows LF logical time under
    rcllf, so a sleep on it inside a reaction never returns. The shape is
    specific to that clock: a sleep on a member ``rclcpp::Clock`` (a steady
    clock, say) does not match, and the runtime clock gate still refuses a
    ROS-time sleep the scan misses. Returns ``"<call>:<line>"`` entries.
    """
    found: set[str] = set()
    try:
        tokens = list(tu.cursor.get_tokens())
    except Exception:
        return []

    spell = [t.spelling for t in tokens]
    n = len(spell)
    for i, tok in enumerate(spell):
        if tok not in _SLEEP_CALL_NAMES or i < 4 or i + 1 >= n:
            continue
        if spell[i - 4 : i] != ["get_clock", "(", ")", "->"] or spell[i + 1] != "(":
            continue
        found.add(f"{tok}:{tokens[i].location.line}")

    return sorted(found, key=lambda s: (int(s.split(":")[1]), s))


# ---------------------------------------------------------------------------
# Component macro detection
# ---------------------------------------------------------------------------

def _extract_component_class(tu: Any) -> str | None:
    """Return the class name from ``RCLCPP_COMPONENTS_REGISTER_NODE(ClassName)``."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return None

    for cursor in _preorder(tu):
        if cursor.kind == CursorKind.MACRO_INSTANTIATION:
            if cursor.spelling == "RCLCPP_COMPONENTS_REGISTER_NODE":
                tokens = _cursor_tokens(cursor)
                # Tokens: RCLCPP_COMPONENTS_REGISTER_NODE ( ns :: ClassName )
                try:
                    paren_open = tokens.index("(")
                    paren_close = tokens.index(")", paren_open)
                    inner = "".join(tokens[paren_open + 1: paren_close])
                    return inner.strip()
                except ValueError:
                    pass
    return None
