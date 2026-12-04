# Copyright 2026 rcllf Contributors
# SPDX-License-Identifier: Apache-2.0
"""A federate that reaches another federation's RTI retries at a bounded rate.

reactor-c's ``lf_connect_to_rti`` (``core/federated/federate.c``) opened its
connection to the RTI once, before its retry loop. An RTI of another federation
answers the federation ID with a rejection and closes the connection, so every
retry wrote to the closed socket, failed at once and logged "Writing to socket
... failed. With error: `Broken pipe`" without delay until the connect timeout
(1 minute): one federate wrote 746,451,617 bytes in 20 s. After the timeout the
function went on as if the federate had joined. The fix is the local patch
``third_party/patches/reactor-c/0010-*.patch``: each failed attempt closes the
connection, waits CONNECT_RETRY_INTERVAL and connects again, and a loop that
ends without an acknowledgment exits with the RTI address and the reason.

The test builds a two-federate program with the patched lfc, starts an RTI with
another federation ID on a free port, and runs both federates against it.
"""

from __future__ import annotations

import re
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
PATCH_LFC = REPO / "third_party" / "patches" / "patch_lfc_runtime.py"
SOCKET_COMMON = REPO / "third_party" / "reactor-c" / "network" / "api" / "socket_common.h"

PROGRAM = """\
target C { timeout: 10 msec, logging: warn, coordination: centralized }
reactor Src {
  output out: int
  timer t(0)
  reaction(t) -> out {= lf_set(out, 1); =}
}
reactor Dst {
  input in: int
  reaction(in) {= printf("RECV %d\\n", in->value); =}
}
federated reactor {
  s = new Src()
  d = new Dst()
  s.out -> d.in
}
"""

# A federate prints at most a few lines per attempt; the bug printed about
# 37 MB per second.
MAX_BYTES = 1_000_000


def _seconds(name: str) -> float:
    """CONNECT_TIMEOUT or CONNECT_RETRY_INTERVAL from socket_common.h, in seconds."""
    m = re.search(rf"#define {name} (MINUTES|SEC|MSEC)\((\d+)\)", SOCKET_COMMON.read_text())
    return int(m.group(2)) * {"MINUTES": 60, "SEC": 1, "MSEC": 1e-3}[m.group(1)]


@pytest.fixture(scope="module")
def patched_lfc(tmp_path_factory) -> Path:
    lfc = shutil.which("lfc")
    if lfc is None:
        pytest.skip("lfc not on PATH (run in the dev container)")
    if shutil.which("patch") is None:
        pytest.skip("patch not available")
    lfc_dir = Path(lfc).resolve().parent.parent
    copy = tmp_path_factory.mktemp("lfc") / "lfc"
    shutil.copytree(lfc_dir, copy, symlinks=True)
    subprocess.run([sys.executable, str(PATCH_LFC), str(copy)], check=True, timeout=300)
    return copy / "bin" / "lfc"


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _wait_listening(port: int, deadline: float) -> None:
    while time.monotonic() < deadline:
        with socket.socket() as s:
            if s.connect_ex(("127.0.0.1", port)) == 0:
                return
        time.sleep(0.05)
    raise AssertionError(f"the squatting RTI did not listen on port {port}")


def test_federate_at_a_foreign_rti_retries_paced_and_exits_with_the_reason(patched_lfc, tmp_path):
    src = tmp_path / "src" / "Wrong.lf"
    src.parent.mkdir()
    src.write_text(PROGRAM)
    build = subprocess.run([str(patched_lfc), str(src)], capture_output=True, text=True,
                           timeout=600)
    assert build.returncode == 0, build.stdout + build.stderr
    bindir = tmp_path / "fed-gen" / "Wrong" / "bin"
    port = _free_port()
    connect_timeout = _seconds("CONNECT_TIMEOUT")
    retry_interval = _seconds("CONNECT_RETRY_INTERVAL")
    # Log files, not pipes: the bug's output would fill a pipe at once.
    logs = {name: tmp_path / f"{name}.log" for name in ("squatter", "s", "d")}
    handles = {name: path.open("w") for name, path in logs.items()}
    squatter = subprocess.Popen(
        [str(bindir / "RTI"), "-n", "2", "-p", str(port), "-i", "another_federation"],
        stdout=handles["squatter"], stderr=subprocess.STDOUT)
    feds = {}
    flooded = None
    try:
        _wait_listening(port, time.monotonic() + 10)
        feds = {name: subprocess.Popen(
                    [str(bindir / f"federate__{name}"), "-r", f"localhost:{port}", "-i", "wrong"],
                    stdout=handles[name], stderr=subprocess.STDOUT)
                for name in ("s", "d")}
        deadline = time.monotonic() + connect_timeout + 30
        while time.monotonic() < deadline and any(p.poll() is None for p in feds.values()):
            for name in feds:
                size = logs[name].stat().st_size
                if size > MAX_BYTES:
                    flooded = (name, size)
                    break
            if flooded:
                break
            time.sleep(0.2)
    finally:
        for p in (*feds.values(), squatter):
            if p.poll() is None:
                p.kill()
            p.wait()
        for h in handles.values():
            h.close()

    def head(name: str) -> str:
        return logs[name].read_text(errors="replace")[:3000]

    if flooded:
        name, size = flooded
        broken = logs[name].read_text(errors="replace").count("Broken pipe")
        raise AssertionError(
            f"federate {name} wrote {size} bytes ({broken} 'Broken pipe' lines) at an RTI of "
            f"another federation: it retried on the closed connection without delay\n{head(name)}")
    for name, p in feds.items():
        text = logs[name].read_text(errors="replace")
        assert p.returncode is not None, f"federate {name} still ran past the connect timeout"
        assert p.returncode != 0, f"federate {name} exited 0 without joining\n{head(name)}"
        assert "RECV" not in text, text
        reason = (f"Failed to join the federation through the RTI at localhost:{port} within "
                  f"{int(connect_timeout * 1e9)} ns: the RTI belongs to another federation.")
        assert reason in text, f"federate {name} did not name the RTI and the reason\n{head(name)}"
        # One attempt per retry interval: the warnings show the pacing.
        attempts = text.count("Connected to the wrong RTI. Will try again")
        most = connect_timeout / retry_interval + 2
        assert 2 <= attempts <= most, (
            f"federate {name}: {attempts} wrong-RTI attempts in {connect_timeout} s, expected "
            f"2 to {most:.0f} at one per {retry_interval} s\n{head(name)}")
