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
the recording checks on fixtures recorded from real runs.

fixtures/plant_record/{timeout,sigint} hold the record directory, the
feed (feed.json) and the binding's trace lines (callback_start,
external_summary, external_stamp_anchor) of one test_plant_record_system run
each (2026-11-11, dev image). Needs rclpy only for the payload check; runs
without a generated system.
"""

import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_plant_record_system as sysrec  # noqa: E402
import test_stamp_anchor_system as anchor  # noqa: E402

FIXTURES = Path(__file__).resolve().parent / 'fixtures' / 'plant_record'


def load(name):
    d = FIXTURES / name
    feed = json.loads((d / 'feed.json').read_text())
    feeds = [anchor.Feed(**f) for f in feed['feeds']]
    return d, feed, feeds, (d / 'trace.log').read_text()


def test_timeout_fixture():
    d, feed, feeds, text = load('timeout')
    sysrec.check_timeout_run(d, feed['start_ns'], feeds, text)


def test_request_stop_fixture():
    d, feed, feeds, text = load('sigint')
    sysrec.check_request_stop_run(d, feed['start_ns'], feeds, text, feed['sigint_ns'])
