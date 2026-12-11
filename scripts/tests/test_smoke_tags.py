# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""scripts/ci/smoke_tags.py: the runtime-smoke `loads` tags and coverage.

The real check collects the runtime tests in the dev image (lint job,
`scripts/ci/lint.sh smoke-tags`). These cases feed the real ci.yml matrix with
given collections, so they run anywhere.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'ci'))

import smoke_tags as T  # noqa: E402


def real_ci():
    with open(os.path.join(ROOT, '.github', 'workflows', 'ci.yml'), encoding='utf-8') as f:
        return f.read()


def tagged_as_needed(group_map):
    return lambda group, exprs: group_map[group][0]


def test_the_real_matrix_tags_lf_eval_and_the_condition_reads_it():
    group_map, smoke_run = T.groups(real_ci())
    tagged = {g for g, (tags, _) in group_map.items() if 'lf_eval' in tags}
    assert {'semantic-trace', 'sync-oracle', 'tf2-acq'} <= tagged
    assert T.problems(group_map, smoke_run, tagged_as_needed(group_map)) == []


def test_a_group_that_loads_lf_eval_untagged_is_flagged():
    group_map, smoke_run = T.groups(real_ci())
    found = T.problems(group_map, smoke_run,
                       lambda g, e: {'lf_eval'} if g == 'same-tag' else group_map[g][0])
    assert found == ['runtime-smoke group same-tag loads lf_eval: add `loads: lf_eval` to its '
                     'matrix entry in .github/workflows/ci.yml']


def test_a_stale_tag_is_flagged():
    group_map, smoke_run = T.groups(real_ci())
    found = T.problems(group_map, smoke_run,
                       lambda g, e: set() if g == 'tf2-acq' else group_map[g][0])
    assert found == ['runtime-smoke group tf2-acq is tagged `loads: lf_eval` but none of its '
                     'tests imports it: drop the tag']


def test_a_tool_without_a_term_in_the_condition_is_flagged():
    group_map, smoke_run = T.groups(real_ci())
    found = T.problems(group_map, smoke_run,
                       lambda g, e: {'other_tool'} | group_map[g][0] if g == 'brake-fusion'
                       else group_map[g][0])
    assert any(m.startswith('runtime-smoke group brake-fusion loads other_tool') for m in found)
    assert any(m.startswith('RCLLF_SMOKE_RUN has no term for `loads: other_tool`')
               for m in found)


def test_imports_are_followed_through_sibling_modules():
    files = {
        'test_a.py': 'from . import runtime_support as rts, helper\nimport os\n',
        'runtime_support.py': 'import yaml\n',
        'helper.py': 'from .session import open_session\n',
        'session.py': 'from lf_eval.semantic import reader\n',
        'test_b.py': 'import lf_eval.cli\n',
        'test_c.py': 'import colcon_lf.cli\n',
    }
    assert T.imported_tools({'test_a.py'}, files.get) == {'lf_eval'}
    assert T.imported_tools({'test_b.py', 'missing.py'}, files.get) == {'lf_eval'}
    assert T.imported_tools({'test_c.py'}, files.get) == set()
    assert T.imported_tools({'runtime_support.py'}, files.get) == set()


def test_a_runtime_test_no_group_selects_is_flagged():
    nodes = {'test_runtime_bna.py::test_a', 'test_runtime_capture.py::test_c',
             'test_runtime_x.py::test_x'}
    files = {'test_runtime_capture.py': 'def test_c(): pass\n',
             'test_runtime_fault_hook_outcome.py': 'def test_f(): pass\n'}
    found = T.unselected(nodes, {'test_runtime_x.py::test_x'}, files.get)
    assert found == ['runtime test test_runtime_bna.py::test_a is selected by no runtime-smoke '
                     'group, so it skips everywhere: add an entry that builds its case and '
                     'selects it']


def test_a_shards_only_file_that_needs_a_built_case_is_flagged():
    files = {'test_runtime_capture.py': 'case = rts.require_case("pubsub")\n'}
    found = T.unselected(set(), set(), files.get)
    assert found == [
        'RUN_IN_SHARDS names test_runtime_capture.py, but it calls rts.require_case: the '
        'shards skip it; select it in a runtime-smoke group',
        'RUN_IN_SHARDS names test_runtime_fault_hook_outcome.py, which does not exist']


def test_the_shards_only_files_need_no_built_case():
    found = T.unselected(set(), set(), T.read_runtime)
    assert found == []
