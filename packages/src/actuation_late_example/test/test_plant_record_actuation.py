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
RCLLF_PLANT_RECORD's actuator and lateness entries.

The `bound` system of actuation_late_example (output_deadline_ns 20 ms on
/actuation, 2 s timeout) runs with recording on. From the example's source
alone: tick k (k = 0..19) runs at start + (k + 1) * 100 ms, microstep 0, and
publishes std_msgs/Int64 1000 + 7 k; ticks 3 and 7 busy-wait 30 ms > 20 ms.
run.jsonl must hold one publish entry per tick at that tag whose FNV-1a 64
equals the hash of rclpy's own serialization of Int64(1000 + 7 k), one
actuation_late entry per slowed tick agreeing with the trace line, and the
lf_stop entry (2 s, 0, timeout).

Skips like test_actuation_late_system (ACTUATION_LATE_NO_SKIP=1 fails instead).
"""

import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / 'stamped_input_example' / 'test'))
import plant_record_reader as reader  # noqa: E402
import pytest  # noqa: E402
import test_actuation_late_system as al  # noqa: E402

TIMEOUT_NS = 2_000_000_000


@pytest.fixture(scope='module')
def bound_run(tmp_path_factory):
    import shutil
    import subprocess
    if not shutil.which('ros2'):
        al.unavailable('ros2 not on PATH')
    if subprocess.run(['ros2', 'pkg', 'prefix', al.generated('bound')],
                      capture_output=True).returncode != 0:
        al.unavailable(f'{al.generated("bound")} not installed')
    base = os.environ.get('ACTUATION_LATE_LOG_DIR')
    log_dir = Path(base) / 'record_bound' if base else tmp_path_factory.mktemp('record_bound')
    log_dir.mkdir(parents=True, exist_ok=True)
    rec = log_dir / 'record'
    os.environ['RCLLF_PLANT_RECORD'] = str(rec)
    try:
        run = al.launch('bound', log_dir)
    finally:
        del os.environ['RCLLF_PLANT_RECORD']
    return rec, run


def check_publishes(rec, run):
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Int64
    r = reader.RunRecord(rec / 'run.jsonl')
    assert int(r.header['lf_time_start']) == run.start, \
        f'header lf_time_start {r.header["lf_time_start"]}, derived start {run.start}'
    got = [(p['topic'], p['tag_ns'], p['microstep'], p['fnv1a64']) for p in r.publishes]
    want = [(al.TOPIC, (k + 1) * al.PERIOD_NS, 0,
             reader.fnv1a64(serialize_message(Int64(data=al.expected_value(k)))))
            for k in al.TICKS]
    assert got == want, f'publish entries {got}, derived {want}'
    assert {(p['rid'], p['cdr_len']) for p in r.publishes} == \
        {(r.publishes[0]['rid'], len(serialize_message(Int64(data=1000))))}


def check_lates(rec, run):
    r = reader.RunRecord(rec / 'run.jsonl')
    ticks = sorted(e['tag_ns'] // al.PERIOD_NS - 1 for e in r.lates)
    assert ticks == sorted(al.SLOWED), f'actuation_late entries at ticks {ticks}: {r.lates}'
    for e in r.lates:
        assert e['tag_ns'] % al.PERIOD_NS == 0 and e['microstep'] == 0, e
        assert e['bound_ns'] == al.B_NS['bound'] and e['topic'] == al.TOPIC, e
        assert e['lateness_ns'] >= al.W_NS, e
        assert e['lateness_ns'] == e['physical_ns'] - (run.start + e['tag_ns']), e
    trace = sorted((int(e['tag_time']) - run.start, int(e['physical_ns']), int(e['lateness_ns']))
                   for e in run.late)
    mine = sorted((e['tag_ns'], e['physical_ns'], e['lateness_ns']) for e in r.lates)
    assert mine == trace, f'record {mine}, trace {trace}'


def check_stop(rec):
    r = reader.RunRecord(rec / 'run.jsonl')
    assert len(r.stops) == 1, r.stops
    s = r.stops[0]
    assert (s['tag_ns'], s['microstep'], s['condition']) == (TIMEOUT_NS, 0, 'timeout'), s
    assert not (rec / 'ext.actuation.jsonl').exists()


def test_publish_entries_carry_tick_tags_and_payload_hashes(bound_run):
    check_publishes(*bound_run)


def test_actuation_late_entries_match_the_slowed_ticks_and_the_trace(bound_run):
    check_lates(*bound_run)


def test_lf_stop_is_the_timeout(bound_run):
    check_stop(bound_run[0])


FIXTURE = HERE / 'fixtures' / 'plant_record' / 'bound'


def test_fixture_from_a_real_bound_run():
    """The same checks on a recorded real run (no ROS launch needed)."""
    run = al.Run('bound', (FIXTURE / 'launch.log').read_text())
    check_publishes(FIXTURE, run)
    check_lates(FIXTURE, run)
    check_stop(FIXTURE)
