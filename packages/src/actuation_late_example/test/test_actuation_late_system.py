# Copyright 2026 rcllf Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
The per-publisher output deadline against ticks derived by hand.

The three generated one-process systems of actuation_late_example (colcon lf
--package actuation_late_example --timeout "2 sec", no --fast) differ only in
lf/<stem>.execution.yaml:

    bound: publishers./actuation_node./actuation.output_deadline_ns = B = 20 ms
    off:   no publishers entry (no check at all)
    tiny:  output_deadline_ns = 0

Derivation, from the node source and the yaml alone, never from the output:

* actuation_node's timer has a literal 100 ms period. Its first tick comes one
  period after the start tag, as in stock rclcpp, so tick k runs at tag
  start + (k + 1) * 100 ms, microstep 0. With the 2 s timeout the ticks are
  k = 0..19 (the stop tag's reactions run): 20 publishes, slowed ticks 3 and 7
  at 400 ms and 800 ms. The binding's actuation_late events carry the tag both
  absolute and relative to the start, which checks the start this derivation
  uses.
* Without --fast reactor-c starts a tag's reactions only once physical time
  has reached the tag, so a publish leaves at lateness = physical - tag >= the
  time the callback spent before its publish, plus the start lag.
* Ticks 3 and 7 busy-wait W = 30 ms (steady clock) before publishing:
  lateness >= W = 30 ms > B, so they are late in `bound`, with
  lateness_ns >= 30 ms. Every other tick publishes right after its start:
  lateness = start lag + microseconds, below B on an idle host (B is 20 ms;
  the assumption is checked, not hidden: the test fails if it does not hold).
  W < 100 ms - B, so a slowed tick never makes the next one late.
* In `tiny` (B = 0) every tick is late: lateness > 0 because the publish
  happens strictly after the tag's physical instant.
* In `off` there is no actuation_late at all.
* Invariance: the late check publishes anyway, so the published values
  (tick k publishes 1000 + 7 k), the values the sink received, and the set of
  reactions that ran (callback_start: node, callback, tag) are the same in all
  three systems.
* /rosout: rosout_watch_node is a reaction subscribed to
  /rosout (declared external, so it runs at each line's arrival time; its tags
  are physical and left out of the tag-exact comparison). The sink is launched
  under the node name rcllf_binding, so the binding's logger name is one a
  node registered with rcl's /rosout handler. The binding writes its
  diagnostics to the console handler only, so they never reach /rosout and
  never run a reaction: the watcher sees no output-deadline line in any
  system, sees actuation_node's tick lines (so it is listening), and runs
  once per line it observed plus once per echo of its own line. The number
  of lines is not compared across systems: lines logged while the launch
  starts or stops reach the watcher or not depending on timing.

Skips unless the three lf_generated_actuation_late_example_* packages are
installed; under ACTUATION_LATE_NO_SKIP=1 the skip is a failure (a skipped
test is a green colcon test). ACTUATION_LATE_LOG_DIR keeps the run logs.
"""

import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess

import pytest

STEMS = ('bound', 'off', 'tiny')
MS = 1_000_000
PERIOD_NS = 100 * MS
B_NS = {'bound': 20 * MS, 'tiny': 0}   # lf/<stem>.execution.yaml, repeated on purpose
W_NS = 30 * MS                          # src/actuation_node.cpp busy wait
SLOWED = {3, 7}                         # src/actuation_node.cpp
TICKS = list(range(20))                 # tags 100..2000 ms with --timeout "2 sec"
TOPIC = '/actuation'
BOUND_S = 60


def generated(stem):
    return f'lf_generated_actuation_late_example_{stem}'


def expected_value(tick):
    return 1000 + 7 * tick


def unavailable(reason):
    if os.environ.get('ACTUATION_LATE_NO_SKIP') == '1':
        pytest.fail(f'ACTUATION_LATE_NO_SKIP=1 and the actuation_late test cannot run: {reason}')
    pytest.skip(reason)


JSON_LINE = re.compile(r'\[rcllf_binding\.trace\]: (\{.*\})\s*$')
TICK_LINE = re.compile(r'actuation tick=(\d+) value=(-?\d+) slowed=([01])')
SINK_LINE = re.compile(r'sink value=(-?\d+)')
WATCH_LINE = re.compile(r'rosout_watch from=(\S+) deadline_line=([01]) tick_line=([01])')
WATCHER = 'RosoutWatchNode'  # callback_start names the node by its class
TICKER = 'ActuationNode'


def trace_events(text):
    out = []
    for line in text.splitlines():
        m = JSON_LINE.search(line)
        if m:
            try:
                out.append(json.loads(m.group(1)))
            except json.JSONDecodeError:
                pass
    return out


class Run:
    """One generated system's run, parsed."""

    def __init__(self, stem, text):
        self.stem = stem
        self.text = text
        events = trace_events(text)
        self.callbacks = [e for e in events if e.get('event') == 'callback_start']
        self.late = [e for e in events if e.get('event') == 'actuation_late']
        self.summary = [e for e in events if e.get('event') == 'output_deadline_summary']
        self.ticks = [(int(t), int(v), int(s)) for t, v, s in TICK_LINE.findall(text)]
        self.sink = [int(v) for v in SINK_LINE.findall(text)]
        self.watched = [(n, int(d), int(t)) for n, d, t in WATCH_LINE.findall(text)]
        # The start tag: one period before the first tick. The /rosout watcher's
        # reactions run at arrival times, so they cannot give it.
        first_tick = min((int(c['tag']) for c in self.callbacks if c['node'] == TICKER),
                         default=None)
        self.start = None if first_tick is None else first_tick - PERIOD_NS

    def ran(self):
        """
        Return the logical-time reactions that ran: (node, callback, tag - start, microstep).

        The /rosout watcher's reactions run at physical arrival times and are
        checked by test_rosout_never_carries_the_deadline_diagnostics instead.
        """
        return sorted((c['node'], c['callback'], int(c['tag']) - self.start, int(c['microstep']))
                      for c in self.callbacks if c['node'] != WATCHER)

    def watcher_runs(self):
        return sum(1 for c in self.callbacks if c['node'] == WATCHER)

    def tick_of_tag(self, tag_time):
        rel = tag_time - self.start
        assert rel % PERIOD_NS == 0, f'{self.stem}: late tag {rel} ns is not on the 100 ms grid'
        return rel // PERIOD_NS - 1


def launch(stem, log_dir: Path):
    out_path = log_dir / f'{stem}.launch.out'
    env = dict(os.environ, RCLLF_TRACE_CALLBACKS='1')
    with open(out_path, 'w') as out:
        proc = subprocess.Popen(
            ['ros2', 'launch', generated(stem), f'lf_{stem}.launch.py'],
            stdout=out, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            proc.wait(timeout=BOUND_S)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
            pytest.fail(f'{generated(stem)} did not stop within {BOUND_S} s')
    return Run(stem, out_path.read_text(errors='replace'))


@pytest.fixture(scope='module')
def runs(tmp_path_factory):
    if not shutil.which('ros2'):
        unavailable('ros2 not on PATH')
    for stem in STEMS:
        out = subprocess.run(['ros2', 'pkg', 'prefix', generated(stem)],
                             capture_output=True, text=True)
        if out.returncode != 0:
            unavailable(f'{generated(stem)} not installed (colcon lf --package '
                        'actuation_late_example --timeout "2 sec" first)')
    log_dir = Path(os.environ.get('ACTUATION_LATE_LOG_DIR') or
                   tmp_path_factory.mktemp('actuation_late'))
    log_dir.mkdir(parents=True, exist_ok=True)
    return {stem: launch(stem, log_dir) for stem in STEMS}


def test_every_system_ran_the_derived_ticks(runs):
    for stem, run in runs.items():
        assert run.start is not None, f'{stem}: no callback_start lines (RCLLF_TRACE_CALLBACKS=1)'
        assert [t for t, _, _ in run.ticks] == TICKS, f'{stem}: ticks {run.ticks}'
        assert [v for _, v, _ in run.ticks] == [expected_value(t) for t in TICKS], stem
        assert {t for t, _, s in run.ticks if s} == SLOWED, stem


def test_bound_reports_exactly_the_slowed_ticks(runs):
    run = runs['bound']
    late_ticks = sorted(run.tick_of_tag(int(e['tag_time'])) for e in run.late)
    assert late_ticks == sorted(SLOWED), (
        f'bound: actuation_late at ticks {late_ticks}, derived {sorted(SLOWED)}: '
        f'{run.late}')
    for e in run.late:
        assert e['topic'] == TOPIC
        assert int(e['bound_ns']) == B_NS['bound']
        assert int(e['microstep']) == 0
        assert int(e['tag_ns']) == (run.tick_of_tag(int(e['tag_time'])) + 1) * PERIOD_NS
        assert int(e['tag_time']) - int(e['tag_ns']) == run.start, (
            f'bound: the binding puts the start tag at {int(e["tag_time"]) - int(e["tag_ns"])}, '
            f'the derivation at {run.start}')
        assert int(e['lateness_ns']) >= W_NS, f'lateness below the 30 ms busy wait: {e}'
        assert int(e['lateness_ns']) == int(e['physical_ns']) - int(e['tag_time'])
    [summary] = run.summary
    assert (summary['topic'], int(summary['checked']), int(summary['late'])) == \
        (TOPIC, len(TICKS), len(SLOWED)), summary
    # The human-readable line is logged too.
    assert len(re.findall(r'rcllf actuation_late: RID \d+ topic \'/actuation\'', run.text)) == \
        len(SLOWED)


def test_tiny_reports_every_tick(runs):
    run = runs['tiny']
    late_ticks = sorted(run.tick_of_tag(int(e['tag_time'])) for e in run.late)
    assert late_ticks == TICKS, f'tiny: actuation_late at ticks {late_ticks}'
    for e in run.late:
        assert int(e['lateness_ns']) > 0 and int(e['bound_ns']) == 0
        if run.tick_of_tag(int(e['tag_time'])) in SLOWED:
            assert int(e['lateness_ns']) >= W_NS
    [summary] = run.summary
    assert (int(summary['checked']), int(summary['late'])) == (len(TICKS), len(TICKS))


def test_off_reports_nothing(runs):
    run = runs['off']
    assert run.late == [] and run.summary == []
    # The package name contains 'actuation_late', so look for the WARN prefix
    # and the JSON event, not the bare word.
    assert 'rcllf actuation_late:' not in run.text
    assert '"event":"actuation_late"' not in run.text


def test_outputs_are_identical_with_the_check_on_off_and_always_late(runs):
    """The late check never changes what is published or which reactions run."""
    ref = runs['off']
    assert ref.sink == [expected_value(t) for t in TICKS], f'off: sink got {ref.sink}'
    for stem in ('bound', 'tiny'):
        run = runs[stem]
        assert run.ticks == ref.ticks, f'{stem}: published values differ from off'
        assert run.sink == ref.sink, (
            f'{stem}: the sink received {run.sink}, off received {ref.sink}: a late '
            f'publish was changed or dropped')
        assert run.ran() == ref.ran(), (
            f'{stem}: the reactions that ran differ from off: '
            f'only in {stem}: {sorted(set(run.ran()) - set(ref.ran()))}, '
            f'only in off: {sorted(set(ref.ran()) - set(run.ran()))}')


def test_rosout_never_carries_the_deadline_diagnostics(runs):
    """A reaction subscribed to /rosout runs no extra time when the bound is on."""
    for stem, run in runs.items():
        ticks_seen = [w for w in run.watched if w[0].endswith('actuation_node') and w[2]]
        assert ticks_seen, (
            f'{stem}: rosout_watch_node saw no actuation tick line on /rosout, so the '
            f'guard below would hold vacuously: {run.watched[:5]}')
        deadline = [w for w in run.watched if w[1]]
        assert deadline == [], (
            f'{stem}: a reaction subscribed to /rosout ran {len(deadline)} time(s) on the '
            f'output-deadline diagnostics (from {sorted({w[0] for w in deadline})}): lateness '
            f'changed the set of reactions that ran')
        # One run per observed line, plus one per echo of its own line (the
        # echoes of the last lines may miss the shutdown).
        assert len(run.watched) <= run.watcher_runs() <= 2 * len(run.watched), (
            f'{stem}: the /rosout watcher ran {run.watcher_runs()} times for '
            f'{len(run.watched)} observed lines')
