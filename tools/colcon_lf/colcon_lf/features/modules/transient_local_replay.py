# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""RCLLF-H018: a constructor sample on a transient_local publisher that rcllf cannot replay.

A node that publishes in its constructor does so before LF time starts. On a
``transient_local`` topic stock ROS 2 hands that sample to every
``transient_local`` subscriber that joins later. rcllf replays it at the start
tag when the publisher keeps one sample (``KeepLast`` depth 1); a deeper or
``KeepAll`` history would replay several samples in an order the start tag
does not define, so such a system is refused.
"""

from __future__ import annotations

from colcon_lf.features.diagnostics import (
    DetectionContext,
    Diagnostic,
    Outcome,
    PlaygroundCase,
    Severity,
    Support,
)
# The module, not the name: importing best_effort_input first loads the
# registry, which imports this module while best_effort_input is half done.
from colcon_lf.features.modules import best_effort_input
from colcon_lf.features.registry import FeatureModule, register

CODE_H018 = "RCLLF-H018"


def replayable(pub) -> bool:
    """Whether the start tag replays *pub*'s constructor sample (KeepLast depth 1)."""
    return pub.qos_history == "keep_last" and pub.qos_depth == 1


def _same(a: str, b: str) -> bool:
    return a.lstrip("/") == b.lstrip("/")


def _history(pub) -> str:
    if pub.qos_history == "keep_all":
        return "KeepAll"
    return f"KeepLast({pub.qos_depth if pub.qos_depth is not None else '?'})"


def detect(ctx: DetectionContext) -> list[Diagnostic]:
    """Emit RCLLF-H018 per constructor-published transient_local publisher it cannot replay."""
    graph = ctx.graph
    readers: list[tuple[str, str]] = []  # (node, resolved topic) of transient_local subscriptions
    for node_key, node_info in graph.nodes.items():
        for sub in node_info.subscribers:
            if sub.qos_durability == "transient_local" and not getattr(sub, "tf2_listener", None):
                topic = best_effort_input.resolved_topic(graph, node_key, sub.topic)
                readers.append((node_key, topic))
    diagnostics: list[Diagnostic] = []
    for node_key, node_info in graph.nodes.items():
        for pub in node_info.publishers:
            if (pub.qos_durability != "transient_local"
                    or not getattr(pub, "published_in_constructor", False)
                    or replayable(pub)):
                continue
            shown = best_effort_input.resolved_topic(graph, node_key, pub.topic)
            subs = sorted({n for n, t in readers if _same(t, shown)})
            if not subs:
                continue
            diagnostics.append(
                Diagnostic(
                    code=CODE_H018,
                    node=node_key,
                    topic=pub.topic,
                    message=(
                        f"node '{node_key}' publishes on '{shown}' in its constructor, a "
                        f"transient_local {_history(pub)} publisher read by "
                        f"{', '.join(repr(s) for s in subs)}. rcllf replays a constructor "
                        "sample at the start tag for KeepLast(1) only. Use a depth of 1, "
                        "or publish from a timer."
                    ),
                )
            )
    return diagnostics


MODULE = register(
    FeatureModule(
        feature_id="qos.transient_local_constructor_sample",
        title="Constructor sample on a transient_local publisher deeper than one",
        support=Support.REJECT,
        codes=(CODE_H018,),
        severity={CODE_H018: Severity.ERROR},
        detect=detect,
        conversion=(
            "error: a sample published in a constructor on a transient_local publisher is "
            "replayed at the start tag for KeepLast(1) only; generation refuses other "
            "histories unless RCLLF-H018 is acknowledged."
        ),
        playground=PlaygroundCase(
            example="transient_local_fixture/tl_latch_deep",
            expected_outcome=Outcome.REJECT,
            expected_codes=(CODE_H018,),
        ),
        docs_entry=(
            "Constructor sample on a transient_local publisher deeper than one "
            "(refused at generation)"
        ),
    )
)
