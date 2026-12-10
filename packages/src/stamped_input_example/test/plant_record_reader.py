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
Test-side reader of an RCLLF_PLANT_RECORD directory.

Written from the format in docs/guides/external-topics.md ("Record and
replay"), not from the binding's code: JSON lines, a header first, the last
entry per record id is that record's final disposition.
"""

import base64
import json
from pathlib import Path


def read_lines(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]


class TopicRecord:
    """One ext.<topic>.jsonl."""

    def __init__(self, path):
        lines = read_lines(path)
        if not lines or lines[0].get('ev') != 'header':
            raise ValueError(f'{path}: the first line is not a header')
        self.header = lines[0]
        self.entries = lines[1:]
        self.first = {}   # id -> first `external` entry (stamp, arrival, tag, bytes)
        self.final = {}   # id -> disposition of its last entry
        for e in self.entries:
            if e['ev'] == 'external':
                if e['id'] in self.first:
                    raise ValueError(f'record {e["id"]} has two external entries')
                self.first[e['id']] = e
            elif e['ev'] != 'correction':
                raise ValueError(f'unknown entry {e}')
            elif e['id'] not in self.first:
                raise ValueError(f'correction for record {e["id"]} before its entry')
            self.final[e['id']] = e['disposition']

    @property
    def start_ns(self):
        return int(self.header['lf_time_start'])

    def admitted_ids(self):
        return sorted(i for i, d in self.final.items() if d == 'admitted')

    def counts(self):
        out = {}
        for d in self.final.values():
            out[d] = out.get(d, 0) + 1
        return out

    def payload(self, record_id):
        """Return the record's message, deserialized with the header's type name."""
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        e = self.first[record_id]
        raw = base64.b64decode(e['cdr'])
        assert len(raw) == e['cdr_len'], (record_id, len(raw), e['cdr_len'])
        return deserialize_message(raw, get_message(self.header['type']))


class RunRecord:
    """run.jsonl: actuator publications, actuation_late entries, lf_stop."""

    def __init__(self, path):
        lines = read_lines(path)
        if not lines or lines[0].get('ev') != 'header':
            raise ValueError(f'{path}: the first line is not a header')
        self.header = lines[0]
        self.publishes = [e for e in lines[1:] if e['ev'] == 'publish']
        self.lates = [e for e in lines[1:] if e['ev'] == 'actuation_late']
        self.stops = [e for e in lines[1:] if e['ev'] == 'lf_stop']


def fnv1a64(data):
    h = 0xcbf29ce484222325
    for b in data:
        h ^= b
        h = (h * 0x100000001b3) & 0xFFFFFFFFFFFFFFFF
    return f'{h:016x}'
