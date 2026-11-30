# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""parse_node walks each translation unit once.

Its passes each scanned the whole unit (about 200k cursors with the ROS headers);
``_preorder`` walks it once and hands every pass the same list.
"""
from colcon_lf.node_analysis.clang_parser import _preorder


class _Cursor:
    def __init__(self):
        self.walks = 0

    def walk_preorder(self):
        self.walks += 1
        yield from ("root", "child", "grandchild")


class _Unit:
    def __init__(self):
        self.cursor = _Cursor()


def test_a_unit_is_walked_once_and_every_pass_sees_the_same_preorder():
    tu = _Unit()
    first = _preorder(tu)
    second = _preorder(tu)
    assert first == ["root", "child", "grandchild"]
    assert second is first
    assert tu.cursor.walks == 1, f"walked the unit {tu.cursor.walks} times"


def test_each_unit_gets_its_own_walk():
    a, b = _Unit(), _Unit()
    assert _preorder(a) is not _preorder(b)
    assert (a.cursor.walks, b.cursor.walks) == (1, 1)
