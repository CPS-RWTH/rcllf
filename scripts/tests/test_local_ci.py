# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""The local CI gate, scripts/ci/local_ci.py.

The drift tests read the real workflows: they fail when a CI job runs a test
command the gate does not know about (written into the workflow instead of a
scripts/ci/ step script), uses an action the gate cannot emulate, or is a new
job the gate neither runs nor names. Each drift test has a falsification twin
that injects the drift into a copy of the workflow and checks the message.
"""

import os
import re
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'ci'))

import local_ci as L  # noqa: E402


def real(path):
    with open(os.path.join(ROOT, path), encoding='utf-8') as f:
        return f.read()


def patched(changes):
    """A reader of the real files with some workflows replaced (path -> dict)."""
    def read(path):
        if path in changes:
            return yaml.safe_dump(changes[path], sort_keys=False)
        return real(path)
    return read


def ci():
    return yaml.safe_load(real(L.CI_WORKFLOW))


# Jobs of the development repository only: the export jobs, until the switch to
# the public repository.
DEV_JOBS = set()


# ---------------------------------------------------------------- drift tests

def test_every_ci_job_is_gated_or_named():
    assert L.unknown_jobs(real) == []
    gated = {j.workflow_job for j in L.plan(real)}
    assert gated | set(L.NOT_GATED) == set(ci()['jobs'])


def test_gated_jobs_run_tests_only_through_scripts_ci():
    assert L.inline_violations(real) == []


def test_step_scripts_called_by_the_workflows_exist_with_their_subcommand():
    calls = set()
    jobs = L.plan(real)
    for line in (ln for j in jobs for s in j.steps for ln in L.run_lines(s.script)):
        m = re.match(r'(scripts/ci/[\w.]+\.sh)(?: ([\w-]+))?', line)
        if m:
            calls.add((m.group(1), m.group(2)))
    assert len(calls) > 15
    for script, sub in sorted(calls):
        full = os.path.join(ROOT, script)
        assert os.access(full, os.X_OK), f'{script} is missing or not executable'
        if sub:
            assert re.search(rf'^\s+{re.escape(sub)}\)', real(script), re.M), \
                f'{script} has no subcommand {sub}'




# ------------------------------------------------- falsification of the drift tests

def test_inline_test_command_in_a_workflow_is_flagged():
    wf = ci()
    wf['jobs']['lint']['steps'].append({'name': 'Quick check', 'shell': 'bash',
                                        'run': 'cd tools/lf_eval\n'
                                               'python3 -m pytest tests/ -k fast'})
    bad = L.inline_violations(patched({L.CI_WORKFLOW: wf}))
    assert bad == [".github/workflows/ci.yml lint 'Quick check': cd tools/lf_eval",
                   ".github/workflows/ci.yml lint 'Quick check': python3 -m pytest tests/ -k fast"]


def test_expression_in_run_text_is_flagged():
    wf = ci()
    wf['jobs']['docs']['steps'].append({'name': 'Shard',
                                        'run': 'scripts/ci/docs.sh ${{ matrix.x }}'})
    bad = L.inline_violations(patched({L.CI_WORKFLOW: wf}))
    assert bad == [".github/workflows/ci.yml docs 'Shard': ${{ }} in run text "
                   "(pass it through env:)"]


def test_inline_command_in_the_composite_action_is_flagged():
    action = yaml.safe_load(real('.github/actions/build-workspace/action.yml'))
    action['runs']['steps'].append({'name': 'Smoke', 'shell': 'bash', 'run': 'colcon test'})
    bad = L.inline_violations(patched({'.github/actions/build-workspace/action.yml': action}))
    assert ".github/workflows/ci.yml lint 'Smoke': colcon test" in bad


def test_unknown_action_in_a_new_job_stops_the_plan():
    wf = ci()
    wf['jobs']['coverage'] = {'runs-on': 'ubuntu-latest', 'steps': [
        {'uses': 'actions/checkout@v4'}, {'uses': 'codecov/codecov-action@v4'}]}
    with pytest.raises(L.GateError, match='uses codecov/codecov-action@v4 is not known'):
        L.plan(patched({L.CI_WORKFLOW: wf}))


def test_new_job_with_inline_tests_is_planned_and_flagged():
    wf = ci()
    wf['jobs']['fuzz'] = {'runs-on': 'ubuntu-latest', 'steps': [
        {'uses': 'actions/checkout@v4'}, {'run': 'python3 -m pytest fuzz/'}]}
    read = patched({L.CI_WORKFLOW: wf})
    assert 'fuzz' in {j.id for j in L.plan(read)}
    assert L.inline_violations(read) == [
        ".github/workflows/ci.yml fuzz 'None': python3 -m pytest fuzz/"]


def test_container_options_stop_the_plan():
    wf = ci()
    wf['jobs']['lint']['container']['options'] = '--privileged'
    with pytest.raises(L.GateError, match=r"container \['options'\]"):
        L.plan(patched({L.CI_WORKFLOW: wf}))
    wf['jobs']['lint']['container']['options'] = '--shm-size 1g --ipc host'
    with pytest.raises(L.GateError, match=r"container \['options'\]"):
        L.plan(patched({L.CI_WORKFLOW: wf}))
    # A missing or flag-shaped value must not pass the next word to docker run.
    for text in ('--shm-size --privileged', '--shm-size', '--shm-size=',
                 '--shm-size=--privileged'):
        assert L.container_options(text) is None, text
    wf['jobs']['lint']['container']['options'] = '--shm-size --privileged'
    with pytest.raises(L.GateError, match=r"container \['options'\]"):
        L.plan(patched({L.CI_WORKFLOW: wf}))


def test_shm_size_container_option_reaches_docker_run(tmp_path, monkeypatch):
    # The semantic-trace runtime group needs /dev/shm above Docker's 64 MB
    # for the LTTng UST buffers; the gate passes it on as CI does.
    wf = ci()
    wf['jobs']['lint']['container']['options'] = '--shm-size=2g'
    lint = [j for j in L.plan(patched({L.CI_WORKFLOW: wf})) if j.id == 'lint']
    assert [j.docker_options for j in lint] == [['--shm-size', '2g']], lint
    semantic = [j for j in L.plan(real) if j.matrix.get('group') == 'semantic-trace']
    assert [j.docker_options for j in semantic] == [['--shm-size', '1g']], semantic
    cmd = _docker_cmd(tmp_path, monkeypatch, quota=False, docker_options=['--shm-size', '1g'])
    assert cmd[cmd.index('--shm-size') + 1] == '1g' and cmd.index('--shm-size') < cmd.index('img'), cmd


# ---------------------------------------------------------------- the plan

def test_plan_expands_every_matrix_entry():
    ids = {j.id for j in L.plan(real)}
    for k in range(1, 5):
        assert f'colcon-lf-{k}' in ids
    groups = [g['group'] for g in ci()['jobs']['runtime-smoke']['strategy']['matrix']['include']]
    assert {f'runtime-smoke-{g}' for g in groups} <= ids
    assert {'lint', 'binding-release', 'docs', 'docs-check'} <= ids
    every = {j.workflow_job for j in L.plan(real)}
    assert every == set(ci()['jobs']) - set(L.NOT_GATED)
    assert not every & {'lf-bench', 'brake-fusion-suites'}


def test_plan_evaluates_matrix_conditions():
    wf = ci()
    wf['jobs']['colcon-lf']['steps'].insert(1, {
        'name': 'First shard only', 'if': 'matrix.shard == 1', 'shell': 'bash',
        'run': 'scripts/ci/lint.sh shards'})
    jobs = {j.id: j for j in L.plan(patched({L.CI_WORKFLOW: wf}))}
    one = [s.name for s in jobs['colcon-lf-1'].steps if s.run_if_ok]
    two = [s.name for s in jobs['colcon-lf-2'].steps if s.run_if_ok]
    assert len(one) == len(two) + 1  # the inserted step runs on shard 1 only
    run = next(s for s in jobs['colcon-lf-2'].steps if 'colcon_lf.sh' in s.script)
    assert run.env.get('RCLLF_TEST_SHARD') == '2/4'


def test_driver_keeps_the_gates_ros_domain():
    job = next(j for j in L.plan(real) if j.id == 'runtime-smoke-brake-fusion')
    assert any(s.env.get('ROS_DOMAIN_ID') == '0' for s in job.steps)
    assert 'ROS_DOMAIN_ID' not in L.driver_script(job, 1000, 1000)


def test_driver_runs_failure_steps_only_after_a_failure():
    job = L.GateJob(id='j', workflow_job='j', matrix={}, submodules='', timeout_minutes=1,
                    container_job=True, steps=[
                        L.Step('a', 'false', 'bash', {}, '/workspace', True, False),
                        L.Step('b', 'echo hint', 'bash', {}, 'tools', False, True)])
    d = L.driver_script(job, 1, 1)
    assert 'if [ "$failed" = 0 ]; then' in d and 'if [ "$failed" = 1 ]; then' in d
    assert 'cd /workspace/tools' in d


def test_composite_steps_get_the_job_and_calling_step_env():
    wf = ci()
    wf['jobs']['lint']['env'] = {'JOB_V': 'j'}
    call = next(st for st in wf['jobs']['lint']['steps']
                if str(st.get('uses', '')).startswith('./.github/actions/build-workspace'))
    call['env'] = {'CALL_V': '${{ github.workspace }}/c'}
    job = next(j for j in L.plan(patched({L.CI_WORKFLOW: wf})) if j.id == 'lint')
    build = next(s for s in job.steps if s.script.strip() == 'scripts/ci/build_workspace.sh build')
    assert build.env['JOB_V'] == 'j' and build.env['CALL_V'] == '/workspace/c'
    assert build.env['CCACHE_DIR'] == '/workspace/.ccache'  # the action step's own env


def _with_build_call_if(cond):
    wf = ci()
    call = next(st for st in wf['jobs']['lint']['steps']
                if str(st.get('uses', '')).startswith('./.github/actions/build-workspace'))
    call['if'] = cond
    return patched({L.CI_WORKFLOW: wf})


def test_composite_call_condition_reaches_its_steps():
    job = next(j for j in L.plan(_with_build_call_if(False)) if j.id == 'lint')
    build = [s for s in job.steps if 'build_workspace.sh' in s.script]
    assert build, 'the action steps are still planned'
    ran = [s.script.strip() for s in build if s.run_if_ok or s.run_if_failed]
    assert not ran, f'steps of a composite call with if: false would run: {ran}'
    job = next(j for j in L.plan(_with_build_call_if("matrix.part == 'x' || true"))
               if j.id == 'lint')
    assert any(s.run_if_ok for s in job.steps if 'build_workspace.sh' in s.script)


def test_skipped_composite_call_skips_its_failure_steps():
    action = yaml.safe_load(real('.github/actions/build-workspace/action.yml'))
    action['runs']['steps'].append({'name': 'hint', 'if': '${{ failure() }}',
                                    'shell': 'bash', 'run': 'scripts/ci/hint.sh'})
    wf = ci()
    call = next(st for st in wf['jobs']['lint']['steps']
                if str(st.get('uses', '')).startswith('./.github/actions/build-workspace'))
    call['if'] = False
    read = patched({L.CI_WORKFLOW: wf, '.github/actions/build-workspace/action.yml': action})
    job = next(j for j in L.plan(read) if j.id == 'lint')
    hint = next(s for s in job.steps if s.script.strip() == 'scripts/ci/hint.sh')
    assert not hint.run_if_failed, 'a failure() step of a skipped composite call would run'


def test_composite_call_with_a_status_function_stops_the_plan():
    with pytest.raises(L.GateError, match='status function'):
        L.plan(_with_build_call_if('${{ always() }}'))


def test_domain_ids_skip_the_taken_ones():
    ids = L.domain_ids()
    assert 52 not in ids and 99 not in ids and len(set(ids)) == len(ids) >= 30
    assert all(0 < d < 233 for d in ids)


def test_a_second_gate_on_the_host_is_refused(tmp_path):
    lock = str(tmp_path / 'local-ci' / 'gate.lock')
    first = L.acquire_lock(lock)
    try:
        with pytest.raises(L.GateError, match=r'another local CI gate is running .*pid '):
            L.acquire_lock(lock)
    finally:
        first.close()
    L.acquire_lock(lock).close()  # free again once the first gate is done


def test_the_gate_takes_the_lock_before_it_starts(tmp_path, monkeypatch):
    lock = str(tmp_path / 'gate.lock')
    monkeypatch.setenv('LOCAL_CI_LOCK', lock)
    monkeypatch.setenv('RCLLF_QUIET_FILE', str(tmp_path / 'no-quiet'))

    def started(*_a, **_k):
        raise AssertionError('the gate started although another gate holds the lock')
    monkeypatch.setattr(L, 'fetch_commit', started)
    held = L.acquire_lock(lock)
    try:
        with pytest.raises(L.GateError, match='another local CI gate'):
            L.main(['--jobs', 'docs'])
    finally:
        held.close()


class _Args:
    memory = 8 * 1024 ** 3
    min_free = 6 * 1024 ** 3
    cpus = 2
    quota = False
    workers = 2
    parallel = 0
    stagger = 0
    quiet_file = '/nonexistent/QUIET'
    ccache_dir = '/nonexistent/ccache'


def _admitted(monkeypatch, avail_gib, peaks, ids=('lint',)):
    """The job id the gate launches first with avail_gib available, nothing running."""
    gate = L.Gate(_Args())
    gate.peaks = dict(peaks)
    monkeypatch.setattr(L, 'mem_available_bytes', lambda: avail_gib * 1024 ** 3)
    launched = []

    def launch(job, *_a):
        launched.append(job.id)
        raise StopIteration

    def sleep(_s):
        raise StopIteration  # the gate held instead of launching
    monkeypatch.setattr(gate, 'launch', launch)
    monkeypatch.setattr(L.time, 'sleep', sleep)
    jobs = [L.GateJob(id=i, workflow_job=i, matrix={}, submodules='',
                      timeout_minutes=1, container_job=True) for i in ids]
    with pytest.raises(StopIteration):
        gate.run(jobs, 'img', '/nonexistent', {})
    return launched


def _docker_cmd(tmp_path, monkeypatch, quota, docker_options=()):
    """The docker run command Gate.launch builds for one job."""
    args = _Args()
    args.quota = quota
    args.ccache_dir = str(tmp_path / 'ccache')
    gate = L.Gate(args)
    gate.sha, gate.sha8, gate.free_slots = '0' * 40, '00000000', ['4-5']
    cmds = []
    monkeypatch.setattr(L, 'sh', lambda *_a, **_kw: None)  # the tree copy
    monkeypatch.setattr(L.subprocess, 'Popen', lambda cmd, **_kw: cmds.append(cmd))
    monkeypatch.setattr(L, 'container_exists', lambda _name: False)
    job = L.GateJob(id='lint', workflow_job='lint', matrix={}, submodules='',
                    timeout_minutes=1, container_job=True, docker_options=list(docker_options))
    gate.launch(job, 60, 'img', str(tmp_path), {'plain': '/nonexistent/src'})
    return cmds[0]


def _launch_name(tmp_path, monkeypatch, gate, taken=()):
    """The --name of the docker run Gate.launch starts, or None when it starts none.

    `docker container inspect NAME` succeeds exactly for the names in `taken`.
    """
    gate.sha, gate.sha8, gate.free_slots = '0' * 40, '00000000', ['4-5']
    cmds = []
    monkeypatch.setattr(L, 'sh', lambda *_a, **_kw: None)  # the tree copy
    monkeypatch.setattr(L.subprocess, 'Popen', lambda cmd, **_kw: cmds.append(cmd))

    def run(cmd, **_kw):
        exists = cmd[:3] == ['docker', 'container', 'inspect'] and cmd[3] in taken
        return L.subprocess.CompletedProcess(cmd, 0 if exists else 1, '', '')
    monkeypatch.setattr(L.subprocess, 'run', run)
    job = L.GateJob(id='lint', workflow_job='lint', matrix={}, submodules='',
                    timeout_minutes=1, container_job=True)
    gate.launch(job, 60, 'img', str(tmp_path), {'plain': '/nonexistent/src'})
    return cmds[0][cmds[0].index('--name') + 1] if cmds else None


def test_container_names_are_unique_per_gate_run(tmp_path, monkeypatch):
    # Two gates on one commit (or a stale container of an earlier run) must not
    # share a name: the second docker run would fail on the name conflict and
    # its cleanup (docker rm -f) would remove the container the other run owns.
    args = _Args()
    args.ccache_dir = str(tmp_path / 'ccache')
    first = _launch_name(tmp_path, monkeypatch, L.Gate(args))
    second = _launch_name(tmp_path, monkeypatch, L.Gate(args))
    assert first != second, (
        f'two gate runs on one commit both name their lint container {first}: '
        'the second run\'s cleanup would docker rm -f the first run\'s container')
    for name in (first, second):
        assert re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_.-]*', name), name


def test_an_existing_container_name_is_never_launched_or_removed(tmp_path, monkeypatch):
    args = _Args()
    args.ccache_dir = str(tmp_path / 'ccache')
    gate = L.Gate(args)
    # The gate's own name for the job, then the same launch with that name
    # already taken by a container this run did not start.
    token_name = _launch_name(tmp_path, monkeypatch, gate)
    gate.created.clear()
    started = _launch_name(tmp_path, monkeypatch, gate, taken=(token_name,))
    assert token_name not in gate.created, (
        f'container {token_name} already existed, yet the gate recorded it as its '
        f'own and remove_containers would docker rm -f it (created {gate.created})')
    assert started is None, f'the gate ran docker run --name {started} on a taken name'
    assert gate.results['lint']['result'] == 'CLASH', gate.results.get('lint')


def test_cleanup_container_name_is_unique_and_checked(tmp_path, monkeypatch):
    args = _Args()
    gates = [L.Gate(args), L.Gate(args)]
    names = []
    for gate in gates:
        gate.sha8, gate.leftover = '00000000', ['/run/work/lint']
        cmds = []

        def run(cmd, _cmds=cmds, **_kw):
            _cmds.append(cmd)
            return L.subprocess.CompletedProcess(cmd, 1, '', '')
        monkeypatch.setattr(L.subprocess, 'run', run)
        L.cleanup_root_owned(gate, 'img', '/run')
        rm = [c for c in cmds if c[:2] == ['docker', 'run']]
        names.append(rm[0][rm[0].index('--name') + 1])
    assert names[0] != names[1], f'both gates name their cleanup container {names[0]}'
    # A taken cleanup name: no docker run, and the name is not recorded.
    gate = L.Gate(args)
    gate.sha8, gate.leftover = '00000000', ['/run/work/lint']
    cmds = []

    def taken(cmd, **_kw):
        cmds.append(cmd)
        return L.subprocess.CompletedProcess(cmd, 0, '', '')
    monkeypatch.setattr(L.subprocess, 'run', taken)
    L.cleanup_root_owned(gate, 'img', '/run')
    assert not [c for c in cmds if c[:2] == ['docker', 'run']], cmds
    assert gate.created == [], f'a taken cleanup name was recorded: {gate.created}'


def test_containers_are_pinned_not_throttled(tmp_path, monkeypatch):
    # A CPU quota throttles the container (cpu.max 200000 100000); CI's VM is
    # never throttled, and timing tests failed on it in an early gate run.
    cmd = _docker_cmd(tmp_path, monkeypatch, quota=False)
    assert '--cpus' not in cmd, f'a pinned container also got a CPU quota: {cmd}'
    assert cmd[cmd.index('--cpuset-cpus') + 1] == '4-5'
    cmd = _docker_cmd(tmp_path, monkeypatch, quota=True)
    assert cmd[cmd.index('--cpus') + 1] == '2' and '--cpuset-cpus' not in cmd


def test_step_names_are_interpolated():
    # The log labels each step with its name; an early gate run printed
    # "(shard ${{ matrix.shard }}/4)" for the colcon-lf test step.
    jobs = {j.id: j for j in L.plan(real)}
    names = [s.name for s in jobs['colcon-lf-3'].steps]
    assert not [n for n in names if '${{' in n], f'uninterpolated step names: {names}'
    assert any('shard 3/4' in n for n in names), names


def test_admission_counts_the_job_it_starts():
    gib = 1024 ** 3
    # A job runs: 10 GiB available, an unmeasured job budgeted at its 8 GiB limit
    # leaves 2 GiB, under the 6 GiB floor.
    assert not L.admit(10 * gib, 0, 8 * gib, 6 * gib), \
        'started a job whose budget would leave less than --min-free'
    assert L.admit(14 * gib, 0, 8 * gib, 6 * gib)
    # The running jobs' expected growth counts too: 14 - 1 - 8 < 6.
    assert not L.admit(14 * gib, 1 * gib, 8 * gib, 6 * gib)
    # A measured 3 GiB peak fits in 10 GiB.
    assert L.admit(10 * gib, 0, 3 * gib, 6 * gib)


def test_with_nothing_running_a_job_starts_when_its_budget_fits(monkeypatch):
    # The --min-free floor once held the gate for good with nothing running
    # (lint held, 19.0 GiB available, 8 GiB budget, 12 GiB floor).
    assert _admitted(monkeypatch, 10, {}) == ['lint'], \
        'held a job that fits although nothing runs'
    assert _admitted(monkeypatch, 7, {}) == [], \
        'started an 8 GiB job with 7 GiB available'
    assert _admitted(monkeypatch, 3, {'lint': 3 * 1024 ** 3}) == ['lint']


def test_a_job_too_large_for_now_does_not_hold_back_the_next(monkeypatch):
    launched = _admitted(monkeypatch, 5, {'docs': 3 * 1024 ** 3}, ids=('lint', 'docs'))
    assert launched == ['docs'], f'the gate held although docs fits: launched {launched}'


def test_budget_is_the_measured_peak_capped_at_the_limit():
    gate = L.Gate(_Args())
    job = L.GateJob(id='j', workflow_job='j', matrix={}, submodules='', timeout_minutes=1,
                    container_job=True)
    gate.peaks = {}
    assert gate.budget(job) == _Args.memory
    gate.peaks = {'j': 2 * 1024 ** 3}
    assert gate.budget(job) == 2 * 1024 ** 3
    gate.peaks = {'j': 20 * 1024 ** 3}
    assert gate.budget(job) == _Args.memory


# ---------------------------------------------------------------- expressions

CTX = {'matrix': {'part': 'colcon-lf-2', 'shard': 3}, 'env': {}, 'github': {'workspace': '/w'},
       'runner': {'os': 'Linux'}}


@pytest.mark.parametrize('expr,ok,bad', [
    (None, True, False),
    ("matrix.part == 'colcon-test'", False, False),
    ("startsWith(matrix.part, 'colcon-lf-')", True, False),
    ('matrix.shard == 3', True, False),
    ("matrix.shard == '3'", True, False),
    ('failure()', False, True),
    ('always()', True, True),
    ("!cancelled() && matrix.part != 'x'", True, True),
    ("failure() && startsWith(matrix.part, 'colcon-lf')", False, True),
    ("${{ success() || matrix.shard == 1 }}", True, False),
])
def test_step_conditions(expr, ok, bad):
    assert L.step_conditions(expr, CTX) == (ok, bad)


def test_interpolate_and_unknown_context():
    text = 'a ${{ matrix.part }} ${{ github.workspace }}/x'
    assert L.interpolate(text, CTX) == 'a colcon-lf-2 /w/x'
    with pytest.raises(L.GateError, match='context'):
        L.interpolate('${{ secrets.TOKEN }}', CTX)
    with pytest.raises(L.GateError, match='function'):
        L.evaluate('hashFiles(1)', CTX)


def test_matrix_include_adds_keys_and_entries():
    combos = L.expand_matrix({'matrix': {'shard': [1, 2], 'include': [
        {'shard': 1, 'extra': 'x'}, {'shard': 9}]}})
    assert combos == [{'shard': 1, 'extra': 'x'}, {'shard': 2}, {'shard': 9}]


# ---------------------------------------------------------------- counts and failures

def test_counts_colcon_summary_wins_within_a_step(tmp_path):
    log = tmp_path / 'j.log'
    log.write_text('\n'.join([
        '##[localci] step 1: build',
        '##[localci] step 2: colcon test',
        '============ 12 passed, 1 skipped in 3.10s =============',
        'Summary: 120 tests, 0 errors, 2 failures, 5 skipped',
        '##[localci] step 3: pytest',
        '===== 3 failed, 40 passed, 2 skipped, 1 error in 61.20s (0:01:01) =====',
        '##[localci] step 4: more',
        '7 passed in 0.50s',
    ]) + '\n')
    assert L.count_tests(L.local_log_steps(str(log))) == {
        'passed': 113 + 40 + 7, 'failed': 5, 'skipped': 7, 'errors': 1}


def test_counts_skip_the_closing_step_summary(tmp_path):
    # A job may write its counts to GITHUB_STEP_SUMMARY too; the driver prints
    # that file after the last step, and CI's log never shows it.
    log = tmp_path / 'j.log'
    log.write_text('\n'.join([
        '##[localci] step 1: lf_eval',
        '1522 passed, 166 skipped in 32.59s',
        '##[localci] step 2 skipped: colcon_lf',
        '##[localci] step summary:',
        '### lf_eval: 1522 passed, 166 skipped in 32.59s (rc=0)',
        '##[localci] memory.peak 123',
    ]) + '\n')
    counts = L.count_tests(L.local_log_steps(str(log)))
    assert counts == {'passed': 1522, 'failed': 0, 'skipped': 166, 'errors': 0}, \
        f'the step summary was counted: {counts}'


def test_driver_marks_the_tree_safe_for_git_before_the_steps():
    job = next(j for j in L.plan(real) if j.id == 'docs')
    text = L.driver_script(job, 1000, 1000)
    assert "git config --global --add safe.directory '*'" in text, \
        'steps run as root on the host user\'s tree: git refuses it'
    assert text.index('safe.directory') < text.index('##[localci] step 1:')


def test_counts_of_a_ci_log(tmp_path):
    log = tmp_path / 'ci.log'
    log.write_text(
        'lint\tRun tests\t2026-11-16T15:49:46.4644564Z ===== 5 passed in 1.00s =====\n'
        'lint\tColcon\t2026-11-16T15:49:47.0Z Summary: 10 tests, 0 errors, 0 failures, 1 skipped\n'
        'docs\tScripts\t2026-11-16T15:49:48.0Z 4 passed, 1 deselected in 0.20s\n')
    jobs = L.ci_log_steps(str(log))
    assert L.count_tests(jobs['lint']) == {'passed': 14, 'failed': 0, 'skipped': 1, 'errors': 0}
    assert L.count_tests(jobs['docs'])['passed'] == 4


def test_counts_of_a_ci_log_with_unknown_steps(tmp_path):
    # gh can name every step of a job UNKNOWN STEP; the colcon summary of one
    # step must not swallow the pytest summary of the next.
    log = tmp_path / 'ci.log'
    log.write_text(
        'lint\tUNKNOWN STEP\t2026-11-16T17:26:48.1Z ##[group]Run source setup.bash\n'
        'lint\tUNKNOWN STEP\t2026-11-16T17:43:42.6Z Summary: 10 tests, 0 errors, '
        '0 failures, 1 skipped\n'
        'lint\tUNKNOWN STEP\t2026-11-16T17:43:56.7Z ##[group]Run (cd tools/lf_eval && pytest)\n'
        'lint\tUNKNOWN STEP\t2026-11-16T17:46:06.0Z ===== 5 passed in 1.00s =====\n')
    jobs = L.ci_log_steps(str(log))
    assert L.count_tests(jobs['lint']) == {'passed': 14, 'failed': 0, 'skipped': 1, 'errors': 0}


def test_failure_lines_name_the_failures(tmp_path):
    log = tmp_path / 'j.log'
    log.write_text('\n'.join([
        'tests/test_a.py::test_ok PASSED',
        'FAILED tests/test_gen.py::test_main - AssertionError: judged',
        './test/x.py:91 in private function `_f`:',
        '- brake_fusion.pep257 D213 (./test/x.py:91)',
        '##[localci] step 7 FAILED (exit 1): Run lint',
    ]) + '\n')
    lines = L.failure_lines(str(log))
    assert lines[0].startswith('FAILED tests/test_gen.py::test_main')
    assert '- brake_fusion.pep257 D213 (./test/x.py:91)' in lines
    assert lines[-1].startswith('##[localci] step 7 FAILED')
    assert not any('PASSED' in ln for ln in lines)


def test_list_runs_without_docker(capsys):
    # --all: CI's depth-1 checkout has no origin/main to select the jobs against.
    assert L.main(['--list', '--all']) == 0
    out = capsys.readouterr().out
    assert 'runtime-smoke-brake-fusion' in out and 'lint' in out


def test_list_of_another_commit(capsys):
    assert L.main(['--list', '--all', '--commit', 'HEAD']) == 0
    assert 'lint' in capsys.readouterr().out
    with pytest.raises(L.GateError, match='no such commit'):
        L.main(['--list', '--all', '--commit', 'no-such-ref-874'])


# ---------------------------------------------------------------- job selection

PUBLIC_OUTPUTS = ('code', 'full', 'lf_eval', 'doccheck', 'image')


def _ids(outputs):
    return {j.id for j in L.select_changed(L.plan(real, outputs=outputs), outputs)}


def _public_ids(outputs):
    return {j.id for j in L.select_changed(L.plan(real, outputs=outputs), outputs)
            if j.workflow_job not in DEV_JOBS}


def _public(outputs):
    return {k: outputs[k] for k in PUBLIC_OUTPUTS}


def test_a_marked_docs_page_diff_selects_the_docs_check_job():
    # The real classifier on a real docs page: text, so only the unconditional
    # docs job and the docs command check run.
    outputs = L.classify(ROOT, 'docs/start/quickstart.md')
    assert _public(outputs) == {'code': 'false', 'full': 'false', 'lf_eval': 'false',
                                'doccheck': 'true', 'image': 'true'}
    # The Quickstart carries <!-- doccheck page -->: the docs command check runs.
    assert _public_ids(outputs) == {'docs', 'docs-check'}
    outputs = L.classify(ROOT, 'docs/guides/troubleshooting.md')
    assert outputs['doccheck'] == 'false'


def test_a_markdown_only_diff_selects_the_docs_job_only():
    outputs = L.classify(ROOT, 'README.md')
    assert _public_ids(outputs) == {'docs'}


def test_a_code_diff_selects_every_job():
    outputs = L.classify(ROOT, 'tools/colcon_lf/colcon_lf/verb/generate.py')
    assert _public(outputs) == {'code': 'true', 'full': 'true', 'lf_eval': 'false',
                                'doccheck': 'true', 'image': 'true'}
    assert _ids(outputs) == {j.id for j in L.plan(real)}


def _smoke(*groups):
    return {f'runtime-smoke-{g}' for g in groups}


ALL_SMOKE = {g['group'] for g in ci()['jobs']['runtime-smoke']['strategy']['matrix']['include']}
LF_EVAL_SMOKE = {'pubsub-service-reentrant', 'sync-oracle', 'tf2-acq', 'semantic-trace', 'bna'}


def test_an_lf_eval_diff_skips_the_full_only_jobs_and_the_groups_without_lf_eval():
    # The groups whose tests import lf_eval, colcon-lf (its runtime modules
    # import lf_eval at collection), lint and the docs checks.
    outputs = L.classify(ROOT, 'tools/lf_eval/lf_eval/cli.py')
    every = {j.id for j in L.plan(real)}
    assert every - _ids(outputs) == ({'binding-release'}
                                     | _smoke(*(ALL_SMOKE - LF_EVAL_SMOKE)))


def test_an_lf_eval_diff_with_one_other_code_path_selects_every_job():
    outputs = L.classify(ROOT, 'tools/lf_eval/lf_eval/cli.py\npackages/src/x/y.cpp')
    assert _ids(outputs) == {j.id for j in L.plan(real)}


def test_a_skipped_smoke_group_skips_every_step_and_a_needed_one_none():
    # The group decides in its steps (a job `if:` cannot read the matrix).
    outputs = L.classify(ROOT, 'tools/lf_eval/lf_eval/cli.py')
    jobs = {j.id: j for j in L.plan(real, outputs=outputs)}
    assert not any(s.run_if_ok for s in jobs['runtime-smoke-same-tag'].steps)
    assert all(s.run_if_ok for s in jobs['runtime-smoke-semantic-trace'].steps)
    # --all and --jobs plan every output 'true': every group runs its steps.
    assert all(s.run_if_ok for s in {j.id: j for j in L.plan(real)}[
        'runtime-smoke-same-tag'].steps)


def _lint_steps(path):
    outputs = L.classify(ROOT, path)
    lint = {j.id: j for j in L.plan(real, outputs=outputs)}['lint']
    return [s.name for s in lint.steps if s.run_if_ok]


TOOL_STEPS = ['Install the Python tools only', 'Run ros2lf tool tests',
              'Mark the workspace safe for git', 'Run lf_eval tool tests']


def test_a_tool_diff_runs_only_the_tool_steps_of_lint():
    # No ROS build, no ament lint, no partition or matrix check; the ros2lf
    # tests stay (ros2lf loads lf_eval when its verbs register).
    assert _lint_steps('tools/lf_eval/lf_eval/cli.py') == TOOL_STEPS


def test_a_full_diff_runs_every_lint_step_but_the_tools_only_install():
    steps = _lint_steps('packages/lf-frame/rcllf_binding/src/runtime.cpp')
    assert 'Build packages' in steps and 'Check the runtime-smoke tags and coverage' in steps
    assert 'Run tests (includes ament linting; same as scripts/lint.sh)' in steps
    assert 'Install the Python tools only' not in steps


def test_without_the_smoke_condition_every_group_would_run():
    # Falsification: drop RCLLF_SMOKE_RUN from the steps and the lf_eval diff
    # runs every group again.
    wf = ci()
    for st in wf['jobs']['runtime-smoke']['steps']:
        if str(st.get('if', '')).endswith("env.RCLLF_SMOKE_RUN == 'true'"):
            st['if'] = 'always()' if 'always()' in st['if'] else ''
    read = patched({L.CI_WORKFLOW: wf})
    outputs = L.classify(ROOT, 'tools/lf_eval/lf_eval/cli.py')
    ids = {j.id for j in L.select_changed(L.plan(read, outputs=outputs), outputs)}
    assert _smoke(*ALL_SMOKE) <= ids


def test_a_job_condition_outside_the_changes_outputs_stops_the_selection():
    job = L.GateJob(id='x', workflow_job='x', matrix={}, submodules='', timeout_minutes=1,
                    container_job=True, job_if="github.event_name == 'push'")
    with pytest.raises(L.GateError, match='github'):
        L.select_changed([job], {'code': 'true'})


def test_selection_without_the_base_ref_says_how_to_go_on():
    # A depth-1 checkout (CI's, the gate's own) has no origin/main: the gate must
    # not guess the jobs.
    with pytest.raises(L.GateError, match='no merge base .*--all'):
        L.changed_paths(ROOT, 'no-such-ref-920', 'HEAD')


def test_cheap_jobs_start_first():
    ids = [j.id for j in L.order_jobs(L.plan(real))]
    assert ids[0] == 'docs'
    assert ids[:len(L.CHEAP)] == L.CHEAP
    assert ids[len(L.CHEAP)] == L.ORDER[0]


class _Proc:
    def __init__(self, polls):
        self.polls = list(polls)

    def poll(self):
        return self.polls.pop(0) if len(self.polls) > 1 else self.polls[0]


def test_fail_fast_stops_the_running_and_pending_jobs(monkeypatch):
    args = _Args()
    args.fail_fast = True
    args.parallel = 2
    gate = L.Gate(args)
    # Two slots of --cpus 2 whatever the host has (a 2-CPU CI runner gives one slot).
    monkeypatch.setattr(L.os, 'cpu_count', lambda: 4)
    monkeypatch.setattr(L, 'mem_available_bytes', lambda: 64 * 1024 ** 3)
    monkeypatch.setattr(gate, 'reserve', lambda _running: 0)
    monkeypatch.setattr(L.time, 'sleep', lambda _s: None)
    removed = []
    monkeypatch.setattr(L.subprocess, 'run', lambda cmd, **_k: removed.append(cmd[-1]))
    polls = {'docs': [None, 1], 'lint': [None]}  # docs fails on its 2nd poll; lint runs on
    launched = []

    def launch(job, domain, *_a):
        launched.append(job.id)
        return L.Running(job, f'c-{job.id}', _Proc(polls[job.id]), None, '', 0.0, domain,
                         float('inf'))

    def finish(r, timed_out=False, stopped=False):
        result = 'STOPPED' if stopped else ('FAIL' if r.proc.poll() else 'pass')
        gate.results[r.job.id] = dict(result=result)
    monkeypatch.setattr(gate, 'launch', launch)
    monkeypatch.setattr(gate, 'finish', finish)
    jobs = [L.GateJob(id=i, workflow_job=i, matrix={}, submodules='', timeout_minutes=1,
                      container_job=True) for i in ('docs', 'lint', 'binding-release')]
    gate.run(jobs, 'img', '/nonexistent', {})
    assert launched == ['docs', 'lint'], 'a job started after the first failure'
    assert {k: v['result'] for k, v in gate.results.items()} == \
        {'docs': 'FAIL', 'lint': 'STOPPED'}
    assert removed == ['c-lint'], 'the running job was not removed by its exact name'
