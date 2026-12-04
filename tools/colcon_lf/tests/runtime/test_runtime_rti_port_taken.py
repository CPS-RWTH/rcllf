# Copyright 2026 rcllf Contributors
# SPDX-License-Identifier: Apache-2.0
"""A federated launch whose RTI cannot bind its port.

The test holds a TCP port and starts the ``same_tag_fixture`` federated launch
with ``RTI_PORT`` set to it. The RTI exits 1 at once, and launch sends SIGINT
to the federates while they are still in their startup constructor. Before
the fix, rclcpp's signal handler shut the context down under that startup,
the next node or service creation threw ``rclcpp::exceptions::RCLError``, and
each federate aborted with ``terminate called after throwing`` and exit -6.

Each federate must now exit with a positive code, and its own lines must name
the RTI address it was given. One exception: a SIGINT in the first ~20 ms
after the spawn reaches the federate while the dynamic loader still loads its
shared libraries, before any handler exists, and the default action ends it
with -2 before it prints a line. Such a federate has no output of its own, so
it is the only one allowed to exit -2; once the binding's handler is
installed, every signal is caught.
"""

from __future__ import annotations

import os
import re
import signal
import socket
import subprocess

import pytest

from . import runtime_support as rts
from .test_runtime_same_tag_federated import federated_case

pytestmark = pytest.mark.runtime

DIED_RE = re.compile(r"\[ERROR\] \[(federate__\w+?)-\d+\]: process has died \[pid \d+, exit code (-?\d+)")
STARTED_RE = re.compile(r"\[INFO\] \[(federate__\w+?)-\d+\]: process started")


def test_xfed_federates_exit_with_the_rti_address_when_the_rti_port_is_taken():
    case = federated_case()
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as holder:
        holder.bind(("0.0.0.0", 0))
        holder.listen()
        port = holder.getsockname()[1]
        env = dict(os.environ, RTI_PORT=str(port))
        env.pop("RTI_HOST", None)  # the launch starts its own RTI
        env.setdefault("ROS_DOMAIN_ID", "79")
        proc = subprocess.run(
            ["ros2", "launch", case.gen_pkg, case.launch_file],
            cwd=str(rts._PACKAGES_ROOT), env=env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, timeout=90, start_new_session=True)
    log = proc.stdout
    tail = log[-3000:]
    assert f"Port {port} is not available" in log, f"the RTI did not fail on the taken port:\n{tail}"
    assert proc.returncode != 0, f"the launch exited 0 although its RTI failed:\n{tail}"
    aborts = [ln.strip() for ln in log.splitlines() if "terminate called" in ln or "what():" in ln]
    started = set(STARTED_RE.findall(log))
    exits = dict(DIED_RE.findall(log))
    assert len(started) == 2, f"expected the 2 federates of st_one_2fed to start, got {sorted(started)}"
    own = {fed: [ln for ln in log.splitlines() if ln.startswith(f"[{fed}-")] for fed in started}
    in_loader = {fed for fed, code in exits.items() if int(code) == -signal.SIGINT and not own[fed]}
    assert not aborts and set(exits) == started and all(
        int(code) > 0 or fed in in_loader for fed, code in exits.items()), (
        f"federates with a taken RTI port must exit with a positive code (or -2 before their "
        f"first line), no uncaught exception; exit codes {exits}, uncaught: {aborts}\n{tail}")
    for fed in sorted(started - in_loader):
        assert any(f"localhost:{port}" in ln for ln in own[fed]), (
            f"{fed} exited {exits[fed]} without naming the RTI address localhost:{port}:\n"
            + "\n".join(own[fed][-8:]))
