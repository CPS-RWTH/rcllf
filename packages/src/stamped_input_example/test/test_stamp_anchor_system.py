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
Stamp-anchored external input against tags derived by hand.

The generated one-process system of stamped_input_example (colcon lf
--package stamped_input_example --timeout "6 sec", no --fast) is launched
with RCLLF_TRACE_CALLBACKS=1. An rclpy feeder publishes PointStamped
messages whose stamps are chosen relative to the run's start tag (read from
the binding's external_stamp_anchor line) so that each message's outcome and
tag are known in advance from lf/bringup.execution.yaml alone:

    T = delay_ns = 200 ms, R = ingress_reserve_ns = 50 ms, G = grid_ns = 10 ms
    late      iff arrival > stamp + T              (decided on arrival)
    tag_rel   = ceil((stamp - start) + T + R, G)   (microstep 0)

The expected tag of every admitted message is derived in `expected_tag_rel`
below from the stamp the feeder chose, never from the system's output; the
test then compares the binding's external_arrival lines (disposition,
tag_ns), the callback_start lines (the tag each reaction ran at, the records
in tag order) and the node's own log (which seqs ran) against that.

Skips unless lf_generated_stamped_input_example_bringup is installed; under
STAMPED_INPUT_NO_SKIP=1 the skip is a failure (a skipped test is a green
colcon test).
"""

import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time

import pytest

GENERATED = 'lf_generated_stamped_input_example_bringup'
TOPIC = '/stamped_in'
# The constants of lf/bringup.execution.yaml, repeated here on purpose: the
# test must not read its expectation from the system under test.
T_NS = 200_000_000
R_NS = 50_000_000
G_NS = 10_000_000
TIMEOUT_NS = 6_000_000_000  # colcon lf --timeout "6 sec"
MS = 1_000_000
BOUND_S = 60
ACK_BOUND_S = 10  # the feeder waits this long for the system to acknowledge its burst


def ceil_to_grid(rel, grid):
    q, r = divmod(rel, grid)
    return (q + (1 if r > 0 else 0)) * grid


def expected_tag_rel(stamp_ns, start_ns):
    """Return tag - start for a message with this stamp: ceil((stamp-start)+T+R, G)."""
    return ceil_to_grid(stamp_ns - start_ns + T_NS + R_NS, G_NS)


def unavailable(reason):
    if os.environ.get('STAMPED_INPUT_NO_SKIP') == '1':
        pytest.fail(f'STAMPED_INPUT_NO_SKIP=1 and the stamp anchor test cannot run: {reason}')
    pytest.skip(reason)


def require_environment():
    if not shutil.which('ros2'):
        unavailable('ros2 not on PATH')
    out = subprocess.run(['ros2', 'pkg', 'prefix', GENERATED], capture_output=True, text=True)
    if out.returncode != 0:
        unavailable(f'{GENERATED} not installed (colcon lf --package stamped_input_example '
                    '--timeout "6 sec" first)')
    try:
        import rclpy  # noqa: F401
    except ImportError:
        unavailable('rclpy not importable')


JSON_LINE = re.compile(r'\[rcllf_binding\.trace\]: (\{.*\})\s*$')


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


def wait_for_anchor_line(path: Path, deadline_s):
    """Return the start tag from the binding's external_stamp_anchor line."""
    deadline = time.monotonic() + deadline_s
    while time.monotonic() < deadline:
        if path.exists():
            for ev in trace_events(path.read_text(errors='replace')):
                if ev.get('event') == 'external_stamp_anchor':
                    return ev
        time.sleep(0.05)
    return None


def stamp_msg(stamp_ns, seq):
    from geometry_msgs.msg import PointStamped
    m = PointStamped()
    m.header.stamp.sec = stamp_ns // 1_000_000_000
    m.header.stamp.nanosec = stamp_ns % 1_000_000_000
    m.header.frame_id = 'feed'
    m.point.x = float(seq)
    return m


class Feed:
    """One message of the feed and its outcome, known before publishing."""

    def __init__(self, seq, stamp_ns, disposition, note):
        self.seq = seq
        self.stamp_ns = stamp_ns
        self.disposition = disposition
        self.note = note


def plan_feed(start_ns, now_ns):
    """
    Choose stamps relative to the observed start tag and the wall clock.

    All messages are published right after this, within a few ms of now_ns;
    the margins below (hundreds of ms) make the on-time / late decision
    independent of that publishing jitter.
    """
    feeds = []
    # (1) on time, stamp in the future: arrival (~now) < stamp + T.
    feeds.append(Feed(1, now_ns + 300 * MS, 'admitted', 'future stamp'))
    # (2) on time, stamp 100 ms in the past: arrival < stamp + T = now + 100 ms,
    #     and its tag stamp + T + R = now + 150 ms is still ahead of the
    #     scheduler. Shows that a stale-looking stamp is still on time under T.
    feeds.append(Feed(2, now_ns - 100 * MS, 'admitted', 'past stamp, still within T'))
    # (3) late: stamp 1 s in the past, arrival > stamp + T by ~800 ms.
    feeds.append(Feed(3, now_ns - 1000 * MS, 'late', 'stamp older than T'))
    # (4, 5) collision: two on-time stamps 1 ms and 6 ms into one 10 ms cell.
    #     cell0 is a grid multiple of (stamp + T + R - start); both stamps
    #     round up to cell0 + G.
    rel0 = ceil_to_grid(now_ns + 600 * MS + T_NS + R_NS - start_ns, G_NS)
    base = start_ns + rel0 - T_NS - R_NS
    feeds.append(Feed(4, base + 1 * MS, 'collision', 'first of two in one cell'))
    feeds.append(Feed(5, base + 6 * MS, 'collision', 'second of two in one cell'))
    # (6) on time, a cell of its own after the collided one.
    feeds.append(Feed(6, now_ns + 900 * MS, 'admitted', 'future stamp, own cell'))
    # (7) after the stop tag: stamp past the program's timeout, on time.
    feeds.append(Feed(7, start_ns + TIMEOUT_NS + 1000 * MS, 'after_stop', 'tag past timeout'))
    return feeds


def run_system(log_dir: Path, extra_env=None, sigint_after_ns=None, generated=GENERATED):
    """
    Launch, feed and wait for the end.

    generated names the lf_generated package (the replay launch).

    extra_env is added to the launch's environment (for example
    RCLLF_PLANT_RECORD). With sigint_after_ns the launch gets SIGINT that
    long after now_ns (the binding's request_stop path) instead of running
    to its timeout.
    """
    launch_out = log_dir / 'launch.out'
    env = dict(os.environ, RCLLF_TRACE_CALLBACKS='1', **(extra_env or {}))
    sigint_ns = None
    with open(launch_out, 'w') as out:
        launch = subprocess.Popen(
            ['ros2', 'launch', generated, f"lf_{generated.rsplit('_', 1)[1]}.launch.py"],
            stdout=out, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            anchor = wait_for_anchor_line(launch_out, 30)
            assert anchor is not None, \
                'the binding never logged external_stamp_anchor (RCLLF_TRACE_CALLBACKS=1)'
            assert (anchor['delay_ns'], anchor['ingress_reserve_ns'], anchor['grid_ns']) == \
                (T_NS, R_NS, G_NS), f'the generated system carries other constants: {anchor}'
            start_ns = int(anchor['start_ns'])

            import rclpy
            from geometry_msgs.msg import PointStamped
            from rclpy.duration import Duration
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            rclpy.init()
            node = None
            try:
                node = rclpy.create_node('stamp_anchor_feeder')
                pub = node.create_publisher(
                    PointStamped, TOPIC,
                    QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
                deadline = time.monotonic() + 20
                while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
                    time.sleep(0.05)
                assert pub.get_subscription_count() > 0, \
                    'the system never subscribed to /stamped_in'
                time.sleep(0.5)  # discovery settles; still far below the timeout
                now_ns = time.time_ns()
                feeds = plan_feed(start_ns, now_ns)
                assert now_ns - start_ns < TIMEOUT_NS - 2_000_000_000, \
                    'the feed started too late for its tags to precede the stop tag'
                for f in feeds:
                    pub.publish(stamp_msg(f.stamp_ns, f.seq))
                published_ns = time.time_ns()
                # A reliable writer that is destroyed drops the samples the
                # reader has not acknowledged yet; under CPU load that is the
                # tail of this burst. Keep it until every one is acknowledged.
                assert pub.wait_for_all_acked(Duration(seconds=ACK_BOUND_S)), (
                    f'the system did not acknowledge the {len(feeds)} fed messages '
                    f'within {ACK_BOUND_S} s')
            finally:
                if node is not None:
                    node.destroy_node()
                rclpy.shutdown()
            if sigint_after_ns is not None:
                time.sleep(max(0.0, (now_ns + sigint_after_ns - time.time_ns()) / 1e9))
                sigint_ns = time.time_ns()
                os.killpg(launch.pid, signal.SIGINT)
            try:
                launch.wait(timeout=BOUND_S)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()
                pytest.fail(f'the generated system did not stop within {BOUND_S} s')
        finally:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()
    (log_dir / 'feed.json').write_text(json.dumps({
        'start_ns': start_ns, 'now_ns': now_ns, 'published_ns': published_ns,
        'sigint_ns': sigint_ns, 'feeds': [vars(f) for f in feeds]}, indent=1))
    return start_ns, now_ns, published_ns, feeds, launch_out.read_text(errors='replace')


@pytest.fixture(scope='module')
def system_run(tmp_path_factory):
    require_environment()
    log_dir = Path(os.environ.get('STAMPED_INPUT_LOG_DIR') or tmp_path_factory.mktemp('anchor'))
    log_dir.mkdir(parents=True, exist_ok=True)
    return run_system(log_dir)


def test_every_message_lands_on_its_hand_derived_tag(system_run):
    start_ns, now_ns, published_ns, feeds, text = system_run
    events = trace_events(text)
    arrivals = [e for e in events if e.get('event') == 'external_arrival']
    by_stamp = {}
    for a in arrivals:
        by_stamp.setdefault(int(a['stamp_ns']), []).append(a)
    # One line per message, plus one: the first message of the collided cell
    # (seq 4) was admitted when it arrived and is reported again, with
    # disposition collision, when seq 5 lands in its cell and both are refused.
    assert len(arrivals) == len(feeds) + 1, (
        f'{len(arrivals)} external_arrival lines for {len(feeds)} published messages '
        '(+1 collision re-report)')
    first_collider = [f for f in feeds if f.disposition == 'collision'][0]
    lines = by_stamp[first_collider.stamp_ns]
    assert [a['disposition'] for a in lines] == ['admitted', 'collision'], lines
    assert len({int(a['record_id']) for a in lines}) == 1, lines
    for f in feeds:
        if f is not first_collider:
            assert len(by_stamp.get(f.stamp_ns, [])) == 1, (f.seq, by_stamp.get(f.stamp_ns))

    # The publish happened within [now, published]; a feed's lateness margin
    # is hundreds of ms, so the decision is the planned one.
    assert published_ns - now_ns < 100 * MS, 'publishing took too long for the planned margins'

    callbacks = [e for e in events if e.get('event') == 'callback_start']
    ran_by_record = {int(c['ingress_record_id']): c for c in callbacks}
    node_ran = [int(m.group(1)) for m in re.finditer(r'stamped_in seq=(\d+)', text)]

    admitted_tags = []
    for f in feeds:
        got = by_stamp.get(f.stamp_ns)
        assert got, f'seq {f.seq} ({f.note}): no external_arrival with stamp {f.stamp_ns}'
        a = got[-1]  # the final disposition (seq 4: admitted, then collision)
        assert a['disposition'] == f.disposition, (
            f'seq {f.seq} ({f.note}): disposition {a["disposition"]}, expected '
            f'{f.disposition}; arrival-stamp = {int(a["arrival_physical_ns"]) - f.stamp_ns} ns, '
            f'T = {T_NS} ns')
        if f.disposition == 'late':
            assert int(a['arrival_physical_ns']) > f.stamp_ns + T_NS
            assert int(a['tag_ns']) == -1
            assert int(a['record_id']) not in ran_by_record
            continue
        tag_rel = expected_tag_rel(f.stamp_ns, start_ns)
        assert int(a['tag_ns']) == tag_rel, (
            f'seq {f.seq} ({f.note}): the binding tagged it {int(a["tag_ns"])} ns after '
            f'start, by hand ceil(({f.stamp_ns} - {start_ns}) + {T_NS} + {R_NS}, {G_NS}) = '
            f'{tag_rel} ns')
        if f.disposition == 'admitted':
            assert int(a['insert_ns']) >= int(a['arrival_physical_ns'])
            rid = int(a['record_id'])
            assert rid in ran_by_record, f'seq {f.seq} ({f.note}): admitted, never dispatched'
            c = ran_by_record[rid]
            assert int(c['tag']) == start_ns + tag_rel and int(c['microstep']) == 0, (
                f'seq {f.seq} ({f.note}): the reaction ran at tag {c["tag"]} (microstep '
                f'{c["microstep"]}), expected {start_ns + tag_rel} (start + {tag_rel} ns)')
            admitted_tags.append((tag_rel, f.seq))
            assert f.seq in node_ran, f'seq {f.seq}: the node never logged it'
        else:
            assert int(a['record_id']) not in ran_by_record, \
                f'seq {f.seq} ({f.note}): {f.disposition} but its reaction ran'
            assert f.seq not in node_ran, f'seq {f.seq} ({f.note}): refused but the node ran it'

    # The collided cell: both records reported, same tag, no reaction for either.
    coll = [a for a in arrivals if a['disposition'] == 'collision']
    assert len(coll) == 2 and len({int(a['tag_ns']) for a in coll}) == 1, coll

    # Reactions ran in tag order, which is the stamp order of the admitted
    # messages, not their publish order (seq 2's stamp precedes seq 1's).
    ran_order = [int(c['tag']) for c in callbacks if int(c['ingress_record_id']) > 0]
    assert ran_order == sorted(ran_order), ran_order
    assert [s for _, s in sorted(admitted_tags)] == [2, 1, 6]
    assert node_ran == [2, 1, 6], node_ran

    # The shutdown summary agrees with the per-message lines.
    summaries = [e for e in events if e.get('event') == 'external_summary']
    assert len(summaries) == 1, summaries
    s = summaries[0]
    assert (s['admitted'], s['late'], s['overrun'], s['collision'], s['after_stop'],
            s['refused']) == (3, 1, 0, 2, 1, 0), s
