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
Admitted-only tag replay against the live run it replays.

The replay launch of stamped_input_example (stamped_echo_node: the stamped
/stamped_in plus a bounded /stamped_out, lf/replay.execution.yaml) runs live
with RCLLF_PLANT_RECORD on the feed of test_stamp_anchor_system (plan_feed:
admitted, admitted, late, a collision pair, admitted, after_stop), once to
its timeout and once stopped by SIGINT (request_stop).
Each recording is then replayed REPLAYS times with RCLLF_PLANT_REPLAY, no
feeder, in fast mode (RCLLF_LF_ARGS="-f true"), recording again.
plant_replay_compare checks every replay against its live run: the admitted
inputs at their tags and nothing else, the reaction order, the node's values,
the publications and the stop tag.

Every run directory is kept under STAMPED_INPUT_LOG_DIR when set. Skips unless
lf_generated_stamped_input_example_replay is installed;
STAMPED_INPUT_NO_SKIP=1 fails instead.
"""

import os
from pathlib import Path
import signal
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plant_replay_compare as cmp  # noqa: E402
import pytest  # noqa: E402
import test_stamp_anchor_system as anchor  # noqa: E402

GENERATED = 'lf_generated_stamped_input_example_replay'
SIGINT_AFTER_NS = 2_000_000_000  # as test_plant_record_system: after every admitted tag
REPLAYS = 5  # per live run: the replay must be the same every time, not once
BOUND_S = 60


def require_environment():
    anchor.require_environment()
    out = subprocess.run(['ros2', 'pkg', 'prefix', GENERATED], capture_output=True, text=True)
    if out.returncode != 0:
        anchor.unavailable(f'{GENERATED} not installed (colcon lf --package '
                           'stamped_input_example --timeout "6 sec" first)')


def base_dir(tmp_path_factory, name):
    base = os.environ.get('STAMPED_INPUT_LOG_DIR')
    d = Path(base) / name if base else tmp_path_factory.mktemp(name)
    d.mkdir(parents=True, exist_ok=True)
    return d


def run_replay(log_dir: Path, live_record: Path):
    """Replay live_record; return (exit code, launch output)."""
    out_path = log_dir / 'launch.out'
    env = dict(os.environ, RCLLF_TRACE_CALLBACKS='1', RCLLF_PLANT_REPLAY=str(live_record),
               RCLLF_PLANT_RECORD=str(log_dir / 'record'), RCLLF_LF_ARGS='-f true')
    with open(out_path, 'w') as out:
        launch = subprocess.Popen(
            ['ros2', 'launch', GENERATED, 'lf_replay.launch.py'],
            stdout=out, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            launch.wait(timeout=BOUND_S)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
            launch.wait()
            pytest.fail(f'the replay did not stop within {BOUND_S} s')
    return launch.returncode, out_path.read_text(errors='replace')


def live_and_replays(tmp_path_factory, name, sigint_after_ns=None):
    require_environment()
    live = base_dir(tmp_path_factory, f'{name}_live')
    anchor.run_system(live, extra_env={'RCLLF_PLANT_RECORD': str(live / 'record')},
                      sigint_after_ns=sigint_after_ns, generated=GENERATED)
    replays = []
    for k in range(REPLAYS):
        d = base_dir(tmp_path_factory, f'{name}_replay{k}')
        code, text = run_replay(d, live / 'record')
        replays.append((d, code, text))
    return live, replays


@pytest.fixture(scope='module')
def timeout_runs(tmp_path_factory):
    return live_and_replays(tmp_path_factory, 'timeout')


@pytest.fixture(scope='module')
def sigint_runs(tmp_path_factory):
    return live_and_replays(tmp_path_factory, 'sigint', SIGINT_AFTER_NS)


def check(live, replays, condition):
    live_run = cmp.Run(live)
    assert live_run.stop['condition'] == condition, live_run.stop
    finals = live_run.topic.counts()
    # The feed's dispositions (plan_feed): 3 admitted, late, 2 collision, after_stop.
    assert finals == {'admitted': 3, 'late': 1, 'collision': 2, 'after_stop': 1}, finals
    assert live_run.publishes(), 'the live run recorded no publication on /stamped_out'
    for d, code, text in replays:
        assert code == 0, f'{d}: replay exited {code}'
        summary = cmp.compare(live, d)
        assert summary['inputs'] == 3, summary


def test_timeout_run_replays_exactly(timeout_runs):
    live, replays = timeout_runs
    check(live, replays, 'timeout')


def test_request_stop_run_replays_exactly(sigint_runs):
    live, replays = sigint_runs
    check(live, replays, 'request_stop')
