# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""scripts/ci/classify.sh: the code areas that narrow the code jobs.

Each case feeds real repo paths to the real script, as CI's `changes` job and
the local gate do.
"""

import os
import subprocess

import pytest
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SCRIPT = os.path.join(ROOT, 'scripts', 'ci', 'classify.sh')

LF_EVAL = 'tools/lf_eval/lf_eval/cli.py'
COLCON_LF = 'tools/colcon_lf/colcon_lf/verb/generate.py'
BINDING = 'packages/lf-frame/rcllf_binding/src/runtime.cpp'


def classify(*paths):
    r = subprocess.run([SCRIPT], input='\n'.join(paths) + '\n', text=True,
                       capture_output=True, cwd=ROOT, check=True)
    return dict(ln.split('=', 1) for ln in r.stdout.splitlines())


def areas(out):
    return {k: out[k] for k in ('code', 'full', 'lf_eval')}


NONE = dict(code='false', full='false', lf_eval='false')
FULL = dict(code='true', full='true', lf_eval='false')


@pytest.mark.parametrize('paths,expected', [
    ((LF_EVAL,), dict(code='true', full='false', lf_eval='true')),
    # Fail closed: one path outside the tool makes the whole diff full.
    ((LF_EVAL, COLCON_LF), dict(code='true', full='true', lf_eval='true')),
    ((BINDING,), FULL),
    (('tools/ros2lf/ros2lf/verb/run.py',), FULL),
    (('.github/workflows/ci.yml',), FULL),
    # The lint job checks the support matrix page against the feature registry.
    (('docs/guarantees/support-matrix.md',), FULL),
    # Text under a tool is no code at all.
    (('tools/lf_eval/README.md',), NONE),
    (('docs/index.md', 'README.md', 'mkdocs.yml'), NONE),
])
def test_areas(paths, expected):
    assert areas(classify(*paths)) == expected


def test_a_tool_area_keeps_the_docs_check_and_the_image():
    # The areas narrow only the code jobs: the docs command check still runs
    # for an lf_eval change.
    out = classify(LF_EVAL)
    assert (out['doccheck'], out['image']) == ('true', 'true')


def test_a_path_that_only_starts_like_a_tool_is_full():
    assert areas(classify('tools/lf_eval_extra/x.py'))['full'] == 'true'


def test_a_marked_docs_page_runs_the_docs_check_in_the_image():
    marked = [f'docs/{d}/{n}' for d in ('start', 'tutorials', 'guides')
              for n in sorted(os.listdir(os.path.join(ROOT, 'docs', d)))
              if n.endswith('.md') and '<!-- doccheck page' in open(
                  os.path.join(ROOT, 'docs', d, n), encoding='utf-8').read()]
    assert marked, 'no docs page carries a doccheck marker'
    out = classify(marked[0])
    assert (out['code'], out['doccheck'], out['image']) == ('false', 'true', 'true')


def test_the_outputs_are_the_changes_job_outputs():
    with open(os.path.join(ROOT, '.github', 'workflows', 'ci.yml'), encoding='utf-8') as f:
        declared = yaml.safe_load(f)['jobs']['changes']['outputs']
    assert set(classify(BINDING)) == set(declared)
