# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Helpers of the tests that build and run federated programs with lfc."""

from __future__ import annotations

import shutil
import socket
import subprocess
import sys
from pathlib import Path

import pytest

PATCH_LFC = Path(__file__).resolve().parents[3] / "third_party" / "patches" / "patch_lfc_runtime.py"


def copy_patched_lfc(parent: Path) -> Path:
    """Copy the lfc on PATH into *parent*/lfc and apply the rcllf runtime patches.

    Returns the copy's root; its compiler is ``<root>/bin/lfc``. Skips the test when
    lfc or patch is missing (outside the dev container).
    """
    lfc = shutil.which("lfc")
    if lfc is None:
        pytest.skip("lfc not on PATH (run in the dev container)")
    if shutil.which("patch") is None:
        pytest.skip("patch not available")
    copy = parent / "lfc"
    shutil.copytree(Path(lfc).resolve().parent.parent, copy, symlinks=True)
    subprocess.run([sys.executable, str(PATCH_LFC), str(copy)], check=True, timeout=300)
    return copy


def free_port(host: str = "127.0.0.1") -> int:
    """A TCP port nothing listens on at the moment, for an RTI."""
    with socket.socket() as s:
        s.bind((host, 0))
        return s.getsockname()[1]
