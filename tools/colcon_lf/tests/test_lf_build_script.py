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

"""docker/lf_build.sh exit status when lf-generate refuses or analysis finds no node."""

import os
from pathlib import Path
import subprocess

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / 'docker' / 'lf_build.sh'

# Stands in for colcon: analyze writes $FAKE_SYSTEM (if set) as the
# pubsub_example/bringup system.json, generate refuses the way the generator
# does (rc 1) and records that it was called, build only records that it was
# called.
FAKE_COLCON = """#!/bin/bash
case "$1" in
  lf-analyze)
    if [ -n "$FAKE_SYSTEM" ]; then
      out="$WORKSPACE/packages/lf-analysis/pubsub_example/bringup"
      mkdir -p "$out" && printf '%s' "$FAKE_SYSTEM" > "$out/system.json"
    fi
    exit 0 ;;
  lf-generate) echo "generate $*" >> "$FAKE_LOG"
    echo "  Error: generation refused, fake refusal"; exit 1 ;;
  build) echo "build $*" >> "$FAKE_LOG"; exit 0 ;;
esac
exit 0
"""

needs_ros = pytest.mark.skipif(
    not Path('/opt/ros/jazzy/setup.bash').is_file(),
    reason='lf_build.sh sources /opt/ros/jazzy/setup.bash (dev image)')


def _run(tmp_path, system):
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    colcon = bin_dir / 'colcon'
    colcon.write_text(FAKE_COLCON)
    colcon.chmod(0o755)
    (tmp_path / 'packages' / 'install').mkdir(parents=True)
    (tmp_path / 'packages' / 'install' / 'setup.bash').write_text('')
    log = tmp_path / 'build.log'
    env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}",
               WORKSPACE=str(tmp_path), FAKE_LOG=str(log), FAKE_SYSTEM=system)
    proc = subprocess.run(['bash', str(SCRIPT), 'pubsub_example'], env=env,
                          capture_output=True, text=True, timeout=120)
    return proc, (log.read_text() if log.exists() else '')


@needs_ros
@pytest.mark.parametrize('system, why', [
    ('{"nodes": {}}', 'launch/bringup.launch.py has 0 nodes'),
    ('', 'no readable'),
])
def test_a_system_without_nodes_stops_before_generate(tmp_path, system, why):
    """A 0-node system would generate a program with no reactions whose smoke passes."""
    proc, called = _run(tmp_path, system)
    assert not called, (
        f'lf_build.sh went on after system.json {system!r} (no node): {called.strip()}')
    assert proc.returncode != 0, f'lf_build.sh exited 0 for system.json {system!r}'
    assert why in proc.stderr, proc.stderr
    assert 'analysis FAILED' in proc.stderr, proc.stderr


@needs_ros
def test_refused_generate_fails_the_script(tmp_path):
    proc, called = _run(tmp_path, '{"nodes": {"/publisher_node": {}}}')
    assert 'generation refused' in proc.stdout, (proc.stdout, proc.stderr)
    built = '\n'.join(line for line in called.splitlines() if line.startswith('build'))
    assert called.startswith('generate'), called
    assert proc.returncode != 0, (
        f'lf_build.sh exited 0 after a refused lf-generate, and went on to: {built.strip()}')
    assert not built, f'lf_build.sh built after a refused lf-generate: {built.strip()}'
