# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""scripts/check_fanin_output.py against recorded runs (fixtures/fanin/README.md)."""

from __future__ import annotations

import importlib.util
from pathlib import Path

HERE = Path(__file__).resolve().parent
FIX = HERE / "fixtures" / "fanin"
_spec = importlib.util.spec_from_file_location("check_fanin_output", HERE.parent / "check_fanin_output.py")
cfo = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cfo)


def _check(name: str, minimum: int = 20):
    return cfo.check((FIX / name).read_text(), minimum)


def test_rcllf_one_process_passes():
    assert _check("lf-1.log") == ([], 60)


def test_rcllf_one_process_per_node_passes():
    assert _check("fed-1.log") == ([], 60)


def test_stock_run_with_b_first_fails_on_the_order():
    problems, delivered = _check("stock-2.log")
    assert delivered == 0
    assert problems == ["delivery 0: {'i': 0, 'pub': 'b', 'seq': 0}, "
                        "expected {'i': 0, 'pub': 'a', 'seq': 0}"]


def test_stock_run_that_started_late_fails():
    problems, _ = _check("stock-1.log")
    assert problems and problems[0].startswith("delivery 0: {'i': 0, 'pub': 'a', 'seq': 10}")


def test_swapped_pair_in_an_rcllf_log_fails_at_that_delivery():
    lines = (FIX / "lf-1.log").read_text().splitlines()
    lines[10], lines[11] = lines[11], lines[10]
    problems, delivered = cfo.check("\n".join(lines), 20)
    assert delivered == 10
    assert problems[0].startswith("delivery 10: {'i': 11, 'pub': 'b', 'seq': 5}")


def test_truncated_line_is_a_violation():
    lines = (FIX / "lf-1.log").read_text().splitlines()
    lines[5] = lines[5][:-20]
    problems, delivered = cfo.check("\n".join(lines), 20)
    assert delivered == 5
    assert problems[0].startswith("line 6 does not parse as a gg_rx event")


def test_too_few_deliveries_fail():
    problems, delivered = _check("lf-1.log", minimum=61)
    assert delivered == 60
    assert problems == ["60 deliveries, expected at least 61"]
