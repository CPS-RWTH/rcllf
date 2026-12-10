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
compare an admitted-only replay with the live run it replays.

Both runs are directories written by test_plant_replay_system: `record/` (RCLLF_PLANT_RECORD) and
`launch.out` (RCLLF_TRACE_CALLBACKS=1 plus the node's log). Everything
compared comes from the two runs' own output; the expected replay is derived
from the live run's recording by the rule in docs/guides/external-topics.md
("Record and replay"), not from the binding's code:

- inputs: the live records whose final disposition is admitted and whose tag
  is not after the live stop tag; the replay records each with
  `replay_of` = its live id, the same stamp, tag and bytes, and nothing else;
- order: the stamped reactions ran at the same (tag, microstep), in the same
  order, on the same messages (live id through `replay_of`);
- values: the node's `stamped_in seq= sum=` lines are equal;
- outputs: the bounded publisher's (topic, tag, microstep, payload hash)
  sequence is equal;
- stop: the lf_stop tag and condition are equal;
- the replay logged no `rcllf replay: FAILED` and delivered every insert.
"""

import json
from pathlib import Path
import re

import plant_record_reader as reader

TOPIC_FILE = 'ext.stamped_in.jsonl'
TRACE = re.compile(r'\[rcllf_binding\.trace\]: (\{.*\})\s*$')
NODE_LINE = re.compile(r'stamped_in seq=(-?\d+) sum=(-?\d+)')


def trace_events(text):
    out = []
    for line in text.splitlines():
        m = TRACE.search(line)
        if m:
            try:
                out.append(json.loads(m.group(1)))
            except json.JSONDecodeError:
                pass
    return out


class Run:
    """One run directory: its recording and its launch output."""

    def __init__(self, path):
        self.path = Path(path)
        self.topic = reader.TopicRecord(self.path / 'record' / TOPIC_FILE)
        self.run = reader.RunRecord(self.path / 'record' / 'run.jsonl')
        self.text = (self.path / 'launch.out').read_text(errors='replace')
        self.events = trace_events(self.text)
        assert len(self.run.stops) == 1, f'{self.path}: {len(self.run.stops)} lf_stop entries'
        self.stop = self.run.stops[0]

    def stamped_callbacks(self):
        """(tag, microstep, record id) of every reaction that ran a stamped record."""
        return [(int(e['tag']), int(e['microstep']), int(e['ingress_record_id']))
                for e in self.events
                if e.get('event') == 'callback_start' and int(e.get('ingress_record_id', 0)) > 0]

    def node_lines(self):
        return [(int(a), int(b)) for a, b in NODE_LINE.findall(self.text)]

    def publishes(self):
        return [(p['topic'], p['tag_ns'], p['microstep'], p['fnv1a64'])
                for p in self.run.publishes]


def expected_inputs(live):
    """Live id -> first entry of every record the replay must insert."""
    stop_tag = live.stop['tag_ns']
    out = {}
    for rid in live.topic.admitted_ids():
        e = live.topic.first[rid]
        # Admitted records sit at microstep 0, so (tag, 0) <= (s, m) iff tag <= s.
        if e['tag_ns'] <= stop_tag:
            out[rid] = e
    return out


def compare(live_dir, replay_dir):
    """Raise AssertionError naming the first difference; return a summary."""
    live, rep = Run(live_dir), Run(replay_dir)
    expected = expected_inputs(live)
    assert expected, f'{live_dir}: the live run admitted nothing; nothing to compare'

    # Inputs.
    by_live = {}
    for rid, e in rep.topic.first.items():
        assert 'replay_of' in e, f'replay record {rid} has no replay_of: a live input in a replay'
        assert rep.topic.final[rid] == 'admitted', \
            f'replay record {rid} (live {e["replay_of"]}) ended {rep.topic.final[rid]}'
        by_live[e['replay_of']] = e
    extra = sorted(set(by_live) - set(expected))
    missing = sorted(set(expected) - set(by_live))
    assert not extra, (
        f'the replay inserted live record(s) {extra} that the live run did not admit '
        f'(live dispositions {[live.topic.final.get(i) for i in extra]})')
    assert not missing, f'the replay did not insert admitted live record(s) {missing}'
    for lid, e in expected.items():
        r = by_live[lid]
        for key in ('stamp_ns', 'tag_ns', 'cdr_len', 'cdr'):
            assert r[key] == e[key], f'live record {lid}: replay {key} {r[key]!r}, live {e[key]!r}'

    # Order: the stamped reactions, through replay_of to live ids.
    to_live = {rid: e['replay_of'] for rid, e in rep.topic.first.items()}
    live_cb = [(t - live.topic.start_ns, m, i) for t, m, i in live.stamped_callbacks()]
    rep_cb = [(t - rep.topic.start_ns, m, to_live.get(i, -i))
              for t, m, i in rep.stamped_callbacks()]
    assert rep_cb == live_cb, (
        'the replay ran the stamped reactions at other (elapsed tag, microstep, live id): '
        f'live {live_cb}, replay {rep_cb}')
    assert [i for _, _, i in live_cb] == sorted(expected, key=lambda i: expected[i]['tag_ns']), \
        'the live run did not run exactly its admitted records in tag order'

    # Values and outputs.
    assert rep.node_lines() == live.node_lines(), \
        f'node values differ: live {live.node_lines()}, replay {rep.node_lines()}'
    lp, rp = live.publishes(), rep.publishes()
    first = next((k for k, (a, b) in enumerate(zip(lp, rp)) if a != b), min(len(lp), len(rp)))
    assert rp == lp, f'{len(lp)} live publishes, {len(rp)} replayed; first difference at {first}'
    assert live.run.lates == [] and rep.run.lates == [], 'actuation_late in a compared run'

    # Stop.
    for key in ('tag_ns', 'microstep', 'condition'):
        assert rep.stop[key] == live.stop[key], \
            f'lf_stop {key}: live {live.stop[key]!r}, replay {rep.stop[key]!r}'

    # The binding's own verdict.
    assert 'rcllf replay: FAILED' not in rep.text, \
        [ln for ln in rep.text.splitlines() if 'rcllf replay: FAILED' in ln]
    summaries = [e for e in rep.events if e.get('event') == 'replay_summary']
    assert len(summaries) == 1, f'{len(summaries)} replay_summary lines'
    s = summaries[0]
    assert s['inserted'] == s['delivered'] == len(expected), s
    stop = (live.stop['tag_ns'], live.stop['microstep'], live.stop['condition'])
    return {'inputs': len(expected), 'callbacks': len(live_cb), 'publishes': len(lp),
            'stop': stop}
