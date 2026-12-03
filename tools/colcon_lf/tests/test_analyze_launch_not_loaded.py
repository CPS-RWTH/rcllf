# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""``colcon lf-analyze`` stops when the analyzed launch file does not load.

``action_example/bringup.launch.py`` includes its client and server launch
files through ``get_package_share_directory``. Before the package is built that
raises, the launch file does not load, and the analysis used to print a WARNING,
write a 0-node system.json and exit 0. lf-build then generated an LF program
with no reactions and printed ``smoke passed``. The launch file here looks up a
package that does not exist, which fails the same way.
"""

from __future__ import annotations

import pytest

pytest.importorskip("colcon_core.verb", reason="colcon_core not available")
pytest.importorskip("launch", reason="ROS launch packages not available")

UNLOADABLE = '''\
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = get_package_share_directory("rcllf_no_such_package_915")
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "x.launch.py")))])
'''


@pytest.fixture
def unloadable_launch(tmp_path):
    from colcon_lf.launch_analysis.parser import clear_parse_launch_cache

    launch = tmp_path / "src" / "pkg915" / "launch" / "bringup.launch.py"
    launch.parent.mkdir(parents=True)
    launch.write_text(UNLOADABLE)
    clear_parse_launch_cache()
    yield launch
    clear_parse_launch_cache()


def test_analyze_refuses_a_launch_file_that_did_not_load(unloadable_launch, tmp_path, capsys):
    from colcon_lf.verb import analyze

    out = tmp_path / "out"
    rc = analyze._analyze_one(
        package="pkg915", launch_file=unloadable_launch.name,
        launch_path=unloadable_launch, workspace=tmp_path, output_dir=str(out),
        output_fmt="json")
    captured = capsys.readouterr()
    written = sorted(p.name for p in out.rglob("*.json")) if out.exists() else []
    assert rc == 1, (
        f"lf-analyze exited {rc} for a launch file that did not load and wrote "
        f"{written} ({captured.out.strip()}): an empty system goes on to generate, "
        f"build and a passing smoke run")
    assert written == [], f"refused analysis still wrote {written}"
    err = captured.err
    assert f"Error: {unloadable_launch}: Could not load launch description" in err, err
    assert "no nodes were analyzed" in err, err
    assert "colcon build --packages-up-to pkg915" in err, err
    assert 'ENTRYPOINT_PACKAGES="pkg915"' in err, err


def test_an_included_file_that_did_not_load_stays_a_warning(capsys):
    """Only the analyzed file's own load failure is fatal (control)."""
    from colcon_lf.launch_analysis.models import LaunchFileInfo
    from colcon_lf.verb import analyze

    refuse = getattr(analyze, "_refuse_unloaded", lambda _root, _pkg: False)
    child = LaunchFileInfo(file_path="child.launch.py", package="pkg",
                           errors=["Could not load launch description from child.launch.py"])
    root = LaunchFileInfo(file_path="root.launch.py", package="pkg", includes=[child])
    assert refuse(root, "pkg") is False, (
        "an included file that did not load stopped lf-analyze; the rest of the "
        "tree was evaluated")
    assert capsys.readouterr().err == ""
