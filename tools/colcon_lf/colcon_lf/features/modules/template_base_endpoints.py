# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""RCLLF-H015: a node inherits endpoints from a template base the analyzer cannot substitute.

A template base with type parameters is analysed with the node's arguments
substituted (``template_base.py``). The other forms (a value or template
template parameter, a parameter pack, a base that is itself a template or
depends on a parameter, partial or explicit specialisations, members defined
outside the class body) cannot be, so the endpoints their constructors create
would be missing from the generated system.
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
from colcon_lf.features.registry import FeatureModule, register

CODE_H015 = "RCLLF-H015"


def detect(ctx: DetectionContext) -> list[Diagnostic]:
    """Emit RCLLF-H015 for every fact recorded on a node."""
    diagnostics: list[Diagnostic] = []
    for node_key, node_info in ctx.graph.nodes.items():
        for fact in getattr(node_info, "template_base_endpoints", []) or []:
            diagnostics.append(
                Diagnostic(
                    code=CODE_H015,
                    node=node_key,
                    topic=fact.get("topic"),
                    message=(
                        f"node '{node_key}' inherits endpoint-creating code from "
                        f"template base {fact['base']} ({fact.get('calls', '')}), "
                        f"which cannot be analysed: {fact.get('reason', 'not substituted')}. "
                        "Give the template type parameters only and define its members "
                        "in the class body, or use a non-template base"
                    ),
                )
            )
    return diagnostics


MODULE = register(
    FeatureModule(
        feature_id="inheritance.template_base_endpoints",
        title="Node inherits endpoints from a template base it cannot substitute",
        support=Support.REJECT,
        codes=(CODE_H015,),
        severity={CODE_H015: Severity.ERROR},
        detect=detect,
        conversion=(
            "error: a template base whose arguments cannot be substituted (a value or "
            "template template parameter, a parameter pack, a template or dependent base "
            "of its own, partial or explicit specialisations, members defined outside the "
            "class body) is not extracted; generation refuses the node unless RCLLF-H015 "
            "is acknowledged."
        ),
        playground=PlaygroundCase(
            example="template_base_fixture/tb_scaled",
            expected_outcome=Outcome.REJECT,
            expected_codes=(CODE_H015,),
        ),
        docs_entry=(
            "Node inherits endpoints from a template base with a value parameter, a "
            "parameter pack, a template base of its own, specialisations or members "
            "defined outside the class (refused at generation)"
        ),
    )
)
