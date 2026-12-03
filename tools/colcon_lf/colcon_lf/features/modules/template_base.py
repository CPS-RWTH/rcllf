# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""A node whose endpoints live in a template base class with type parameters.

``class Echo : public EchoBase<std_msgs::msg::Int32>``: the analyzer reads a
concrete copy of ``EchoBase`` with the arguments the node passes substituted
(``node_analysis/template_bases.py``). Forms it cannot substitute
are refused by RCLLF-H015 (``template_base_endpoints.py``).
"""

from __future__ import annotations

from colcon_lf.features.diagnostics import (
    DetectionContext,
    Diagnostic,
    Outcome,
    PlaygroundCase,
    Support,
)
from colcon_lf.features.registry import FeatureModule, register


def detect(ctx: DetectionContext) -> list[Diagnostic]:
    """Supported: no diagnostic."""
    return []


MODULE = register(
    FeatureModule(
        feature_id="inheritance.template_base",
        title="Node inherits endpoints from a template base",
        support=Support.SUPPORTED,
        codes=(),
        severity={},
        detect=detect,
        conversion=(
            "The template base is analysed with the type arguments the node passes, "
            "like a plain base class."
        ),
        playground=PlaygroundCase(
            example="template_base_fixture/tb_inherit",
            expected_outcome=Outcome.PASS,
            expected_codes=(),
        ),
        docs_entry=(
            "Node inherits endpoints from a template base with type parameters "
            "(supported, the type arguments the node passes are substituted)"
        ),
    )
)
