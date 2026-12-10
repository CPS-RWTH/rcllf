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
RCLLF_PLANT_RECORD against values derived by hand.

The feed of test_stamp_anchor_system (plan_feed: admitted, admitted,
late, collision pair, admitted, after_stop) runs twice with recording on:

- to the program's timeout: the lf_stop entry is (6 s, 0, timeout);
- with SIGINT 2 s after the feed (the request_stop path): lf_stop is a
  later microstep of a tag before the timeout.

plant_record_reader (written from the format, not from the binding) takes the
last entry per record id. Every field is checked against values derived from
the feed alone: dispositions, tags ceil((stamp-start)+T+R, G), late iff
arrival > stamp + T, payload bytes deserializing to the published message,
the admitted set equal to the records whose reactions ran.

Skips like test_stamp_anchor_system (STAMPED_INPUT_NO_SKIP=1 fails instead).
"""

import json
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plant_record_reader as reader  # noqa: E402
import pytest  # noqa: E402
import test_stamp_anchor_system as anchor  # noqa: E402

TOPIC_FILE = 'ext.stamped_in.jsonl'
SIGINT_AFTER_NS = 2_000_000_000


def recorded_run(tmp_path_factory, name, sigint_after_ns=None):
    anchor.require_environment()
    base = os.environ.get('STAMPED_INPUT_LOG_DIR')
    log_dir = Path(base) / name if base else tmp_path_factory.mktemp(name)
    log_dir.mkdir(parents=True, exist_ok=True)
    rec = log_dir / 'record'
    out = anchor.run_system(log_dir, extra_env={'RCLLF_PLANT_RECORD': str(rec)},
                            sigint_after_ns=sigint_after_ns)
    return (rec,) + out


@pytest.fixture(scope='module')
def timeout_run(tmp_path_factory):
    return recorded_run(tmp_path_factory, 'record_timeout')


@pytest.fixture(scope='module')
def sigint_run(tmp_path_factory):
    return recorded_run(tmp_path_factory, 'record_sigint', SIGINT_AFTER_NS)


def check_external_record(rec, start_ns, feeds, text):
    """Check every field of ext.stamped_in.jsonl; return the topic record."""
    t = reader.TopicRecord(rec / TOPIC_FILE)
    h = t.header
    assert (h['kind'], h['topic'], h['type'], h['serialization']) == \
        ('external', anchor.TOPIC, 'geometry_msgs/msg/PointStamped', 'rmw_serialize'), h
    assert t.start_ns == start_ns, \
        f'header lf_time_start {t.start_ns}, the binding anchored at {start_ns}'
    assert (h['delay_ns'], h['ingress_reserve_ns'], h['grid_ns']) == (
        anchor.T_NS, anchor.R_NS, anchor.G_NS)

    by_stamp = {e['stamp_ns']: e for e in t.first.values()}
    assert len(t.first) == len(feeds), \
        f'{len(t.first)} recorded records for {len(feeds)} published messages'
    callbacks = [e for e in anchor.trace_events(text) if e.get('event') == 'callback_start']
    ran = {int(c['ingress_record_id']) for c in callbacks if int(c['ingress_record_id']) > 0}

    for f in feeds:
        e = by_stamp.get(f.stamp_ns)
        assert e is not None, f'seq {f.seq} ({f.note}): no entry with stamp {f.stamp_ns}'
        rid = e['id']
        assert t.final[rid] == f.disposition, (
            f'seq {f.seq} ({f.note}): the reader counts it {t.final[rid]}, the feed '
            f'planned {f.disposition}')
        late = e['arrival_ns'] > f.stamp_ns + anchor.T_NS
        assert late == (f.disposition == 'late'), (
            f'seq {f.seq}: arrival - stamp = {e["arrival_ns"] - f.stamp_ns} ns against T')
        if f.disposition == 'late':
            assert e['tag_ns'] is None and e['insert_ns'] is None, e
        else:
            want = anchor.expected_tag_rel(f.stamp_ns, start_ns)
            assert e['tag_ns'] == want, (
                f'seq {f.seq} ({f.note}): recorded tag {e["tag_ns"]} ns after start, by '
                f'hand ceil(({f.stamp_ns} - {start_ns}) + {anchor.T_NS} + {anchor.R_NS}, '
                f'{anchor.G_NS}) = {want} ns')
            assert e['insert_ns'] >= e['arrival_ns'], e
        assert e['serialize_ns'] >= 0, e
        msg = t.payload(rid)
        got = (msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
               msg.header.frame_id, msg.point.x)
        assert got == (f.stamp_ns, 'feed', float(f.seq)), (f.seq, got)

    # The collided cell: the first collider's entry says admitted, its
    # correction says collision, and the reader's final is collision.
    coll = [f for f in feeds if f.disposition == 'collision']
    first = by_stamp[coll[0].stamp_ns]
    assert first['disposition'] == 'admitted', first
    corrections = [e for e in t.entries if e['ev'] == 'correction']
    assert [(c['id'], c['disposition']) for c in corrections] == \
        [(first['id'], 'collision')], corrections

    # The admitted set is the set of records whose reactions ran.
    assert set(t.admitted_ids()) == ran, (
        f'reader admitted set {t.admitted_ids()}, reactions ran for {sorted(ran)}')
    summaries = [e for e in anchor.trace_events(text) if e.get('event') == 'external_summary']
    assert len(summaries) == 1, summaries
    s = summaries[0]
    c = t.counts()
    assert {k: c.get(k, 0) for k in ('admitted', 'late', 'overrun', 'collision',
                                     'after_stop', 'refused')} == \
        {k: s[k] for k in ('admitted', 'late', 'overrun', 'collision', 'after_stop',
                           'refused')}, (c, s)
    return t


def check_timeout_run(rec, start_ns, feeds, text):
    t = check_external_record(rec, start_ns, feeds, text)
    assert t.counts() == {'admitted': 3, 'late': 1, 'collision': 2, 'after_stop': 1}
    run = reader.RunRecord(rec / 'run.jsonl')
    assert int(run.header['lf_time_start']) == start_ns
    assert len(run.stops) == 1, run.stops
    stop = run.stops[0]
    assert (stop['tag_ns'], stop['microstep'], stop['condition']) == \
        (anchor.TIMEOUT_NS, 0, 'timeout'), (
            f'lf_stop {stop}; the configured timeout is ({anchor.TIMEOUT_NS} ns, 0)')
    assert stop['source'] == 'shutdown_reaction', stop
    assert run.publishes == [] and run.lates == [], 'no bounded publisher in this example'


def check_request_stop_run(rec, start_ns, feeds, text, sigint_ns):
    check_external_record(rec, start_ns, feeds, text)
    run = reader.RunRecord(rec / 'run.jsonl')
    assert len(run.stops) == 1, run.stops
    stop = run.stops[0]
    # SIGINT -> lf_request_stop: the stop tag is (current tag, microstep + 1).
    # The feed schedules nothing between seq 6's tag (the last admitted one)
    # and the timeout, and SIGINT comes ~0.85 s after seq 6's tag, so the
    # current tag is seq 6's: the stop tag is (seq 6's tag, 1).
    last_tag = max(anchor.expected_tag_rel(f.stamp_ns, start_ns)
                   for f in feeds if f.disposition == 'admitted')
    assert last_tag < sigint_ns - start_ns < anchor.TIMEOUT_NS, (last_tag, sigint_ns - start_ns)
    assert (stop['tag_ns'], stop['microstep'], stop['condition']) == \
        (last_tag, 1, 'request_stop'), (
            f'lf_stop {stop}; by hand (seq 6 tag {last_tag} ns, microstep 1, request_stop)')


def test_timeout_run_record(timeout_run):
    rec, start_ns, now_ns, published_ns, feeds, text = timeout_run
    check_timeout_run(rec, start_ns, feeds, text)


def test_request_stop_run_record(sigint_run):
    rec, start_ns, now_ns, published_ns, feeds, text = sigint_run
    sigint_ns = json.loads((rec.parent / 'feed.json').read_text())['sigint_ns']
    check_request_stop_run(rec, start_ns, feeds, text, sigint_ns)
