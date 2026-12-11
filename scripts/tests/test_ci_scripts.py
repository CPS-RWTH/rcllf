# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""scripts/ci/rcllf_shard.py and scripts/ci/infra_failure.py.

The fixtures in fixtures/ci_jobs/ are the failed jobs of real CI runs, from
`gh run view <id> --json jobs`, without the job URLs.
"""

import json
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
CI = os.path.join(HERE, '..', 'ci')
FIX = os.path.join(HERE, 'fixtures', 'ci_jobs')
sys.path.insert(0, CI)

import infra_failure  # noqa: E402
import rcllf_shard  # noqa: E402


def jobs(run_id):
    with open(os.path.join(FIX, f'{run_id}.json'), encoding='utf-8') as f:
        return json.load(f)['jobs']


@pytest.mark.parametrize('run_id', [
    42707983581,  # main: ghcr permission_denied at Initialize containers
    42709800036,  # a second workflow: same, on a branch
    43092879635,  # main: artifact service returned HTML on upload
])
def test_infra_runs_are_rerun(run_id):
    infra, reasons = infra_failure.classify(jobs(run_id))
    assert infra, reasons


@pytest.mark.parametrize('run_id', [
    43099785548,  # a PR: check-pins drift in Build workspace
    42098858143,  # main: real test failures
])
def test_code_failures_are_not_rerun(run_id):
    infra, reasons = infra_failure.classify(jobs(run_id))
    assert not infra
    assert any('failed in' in r for r in reasons)


def test_mixed_run_is_not_rerun():
    mixed = jobs(42707983581) + jobs(42098858143)
    assert not infra_failure.classify(mixed)[0]


def test_cli_exit_codes():
    script = os.path.join(CI, 'infra_failure.py')
    ok = subprocess.run([sys.executable, script, os.path.join(FIX, '43092879635.json')],
                        capture_output=True, text=True)
    bad = subprocess.run([sys.executable, script, os.path.join(FIX, '43099785548.json')],
                         capture_output=True, text=True)
    assert (ok.returncode, ok.stdout.split()[0]) == (0, 'infra')
    assert (bad.returncode, bad.stdout.split()[0]) == (1, 'code')


def test_assign_partitions_and_balances():
    seconds = {'a::big': 700.0, 'b::m1': 300.0, 'b::m2': 300.0, 'c::m3': 50.0}
    ids = list(seconds) + [f'd::t{i}' for i in range(100)]
    out = rcllf_shard.assign(ids, 3, 1.0, seconds)
    assert sorted(out) == sorted(ids)
    assert set(out.values()) == {1, 2, 3}
    load = {k: sum(seconds.get(t, 1.0) for t in ids if out[t] == k) for k in (1, 2, 3)}
    assert out['a::big'] not in (out['b::m1'], out['b::m2'])
    assert max(load.values()) == 700.0
    # Same answer whatever order the runner collected the tests in.
    assert rcllf_shard.assign(list(reversed(ids)), 3, 1.0, seconds) == out


def test_parse_spec_rejects_bad_specs():
    assert rcllf_shard.parse_spec('2/3') == (2, 3)
    for bad in ('0/3', '4/3', '3', 'a/b'):
        with pytest.raises(ValueError):
            rcllf_shard.parse_spec(bad)


def test_weights_file_loads(tmp_path):
    path = tmp_path / 'durations.json'
    path.write_text(json.dumps({'default_seconds': 0.5,
                                'seconds': {'tests/test_a.py::test_slow': 709.0}}))
    default, seconds = rcllf_shard.load_weights(str(path))
    assert default == 0.5
    assert seconds == {'tests/test_a.py::test_slow': 709.0}


