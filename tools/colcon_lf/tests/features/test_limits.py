# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Tests for the shipped limits source.

Covers: ids derived from the row order, every malformed row named by ``problems()``,
and that the shipped modules never need the evaluation docs: ``limits`` imports
nothing.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest

from colcon_lf.features import limits



def test_ids_follow_the_row_order():
    slugs = [slug for slug, _ in limits.LIMIT_ROWS]
    assert list(limits.limit_ids()) == slugs
    assert list(limits.limits()) == list(limits.limit_ids().values())


def test_published_ids_stay_with_their_limits():
    # The docs and the evaluation pages cite these numbers. A new limit goes at the end,
    # and a removed limit leaves its number in RETIRED_NUMBERS.
    assert limits.limit_ids() == {
        "cross-federate-loss-detection": "L1",
        "nav2-lifecycle-actions": "L2",
        "self-loop-and-startup-qos": "L3",
        "rq1-loss-row-overload": "L5",
        "legacy-edge-trigger-only": "L6",
        "fan-in-groups": "L7",
        "message-filters-sync-domain": "L8",
    }


def test_a_retired_number_is_not_given_to_a_new_limit(monkeypatch):
    monkeypatch.setattr(limits, "LIMIT_ROWS", (("a", "A."), ("b", "B."), ("c", "C.")))
    monkeypatch.setattr(limits, "RETIRED_NUMBERS", frozenset({2, 3}))
    assert limits.limit_ids() == {"a": "L1", "b": "L4", "c": "L5"}


def test_detail_pages_exist_with_their_anchors():
    docs = Path(__file__).resolve().parents[4] / "docs"
    if not docs.is_dir():
        pytest.skip("no docs/ next to this checkout")
    for slug, pages in limits.LIMIT_DETAILS.items():
        for _, target in pages:
            path, _, anchor = target.partition("#")
            text = (docs / path).read_text()
            if anchor:
                heading = anchor.replace("-", " ")
                assert f"#{anchor} }}" in text or any(
                    line.lstrip("# ").lower().replace("`", "") == heading
                    for line in text.splitlines() if line.startswith("#")
                ), f"{slug}: {target} names no heading"


def test_a_detail_entry_for_an_unknown_limit_is_named(monkeypatch):
    monkeypatch.setitem(limits.LIMIT_DETAILS, "gone", (("X", "features/x.md"),))
    assert limits.problems() == ["LIMIT_DETAILS names 'gone', which is not in LIMIT_ROWS"]


def test_committed_rows_have_no_problem():
    assert limits.problems() == []


@pytest.mark.parametrize(
    "row, message",
    [
        (("dup", "X."), "limit slug 'dup' appears twice in LIMIT_ROWS (second at L2)"),
        (("blank", "  "), "limit 'blank' (L2) has an empty statement"),
        (("wrap", "a\nb"), "limit 'wrap' (L2) has a line break in its statement"),
        (("pipe", "a | b"), "limit 'pipe' (L2) has an unescaped '|' in its statement"),
    ],
)
def test_malformed_row_is_named(monkeypatch, row, message):
    first = ("dup", "X.") if row[0] == "dup" else ("first", "X.")
    monkeypatch.setattr(limits, "LIMIT_ROWS", (first, row))
    monkeypatch.setattr(limits, "LIMIT_DETAILS", {})
    assert limits.problems() == [message]


def test_escaped_pipe_is_accepted(monkeypatch):
    monkeypatch.setattr(limits, "LIMIT_ROWS", (("pipe", r"a \| b"),))
    monkeypatch.setattr(limits, "LIMIT_DETAILS", {})
    assert limits.problems() == []


def test_limits_imports_nothing():
    tree = ast.parse(Path(limits.__file__).read_text())
    imports = [
        node for node in ast.walk(tree)
        if isinstance(node, (ast.Import, ast.ImportFrom))
        and not (isinstance(node, ast.ImportFrom) and node.module == "__future__")
    ]
    assert imports == [], [ast.unparse(node) for node in imports]


