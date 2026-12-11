# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Benchmark tests for XML launch file parsing.

Uses synthetic .launch.xml files in benchmark_launch_pkg/ to test every
ROS2 XML launch pattern in isolation. Each test class corresponds to one
benchmark launch file and asserts exact expected output — mirroring
test_benchmark_launch.py for Python files.

Requires launch_ros (run inside Docker with ROS2 sourced).
"""

from __future__ import annotations

from pathlib import Path

import pytest

launch_ros = pytest.importorskip(
    "launch_ros", reason="launch_ros not available — run inside Docker"
)

_BENCHMARK_PKG = Path(__file__).parent / "benchmark_launch_pkg"
_LAUNCH_DIR = _BENCHMARK_PKG / "launch"


@pytest.fixture(scope="module")
def parse():
    """Return a helper that parses a benchmark XML launch file."""
    from colcon_lf.launch_analysis.parser import parse_launch, clear_parse_launch_cache

    clear_parse_launch_cache()

    def _parse(launch_name: str):
        path = _LAUNCH_DIR / launch_name
        assert path.exists(), f"Benchmark XML launch file not found: {path}"
        return parse_launch(path, workspace_root=_BENCHMARK_PKG)

    return _parse


# ---------------------------------------------------------------------------
# 01: Single Node
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# 05: GroupAction + PushRosNamespace
# ---------------------------------------------------------------------------

class TestXmlGroupNamespace:
    def test_three_nodes(self, parse):
        g = parse("05_group_namespace.launch.xml")
        assert len(g.all_nodes) == 3

    def test_root_no_namespace(self, parse):
        g = parse("05_group_namespace.launch.xml")
        root = [n for n in g.all_nodes if n.name == "root_talker"][0]
        assert root.namespace is None or root.namespace == ""

    def test_namespaced_talker(self, parse):
        g = parse("05_group_namespace.launch.xml")
        ns = [n for n in g.all_nodes if n.name == "namespaced_talker"][0]
        assert ns.namespace is not None
        assert "robot_1" in ns.namespace

    def test_namespaced_listener(self, parse):
        g = parse("05_group_namespace.launch.xml")
        ns = [n for n in g.all_nodes if n.name == "namespaced_listener"][0]
        assert ns.namespace is not None
        assert "robot_1" in ns.namespace


# ---------------------------------------------------------------------------
# 07: SetParameter
# ---------------------------------------------------------------------------

class TestXmlSetParameter:
    def test_node_exists(self, parse):
        g = parse("07_set_parameter.launch.xml")
        assert len(g.all_nodes) == 1

    def test_set_parameters_recorded(self, parse):
        g = parse("07_set_parameter.launch.xml")
        param_names = [name for name, _ in g.root.set_parameters]
        assert "use_sim_time" in param_names
        assert "global_rate" in param_names


# ---------------------------------------------------------------------------
# 08: SetLaunchConfiguration (let)
# ---------------------------------------------------------------------------

class TestXmlSetLaunchConfiguration:
    def test_node_exists(self, parse):
        g = parse("08_set_launch_config.launch.xml")
        assert len(g.all_nodes) == 1

    def test_set_configurations_recorded(self, parse):
        g = parse("08_set_launch_config.launch.xml")
        config_names = [name for name, _ in g.root.set_configurations]
        assert "full_name" in config_names


# ---------------------------------------------------------------------------
# 09: SetEnvironmentVariable
# ---------------------------------------------------------------------------

class TestXmlSetEnvironmentVariable:
    def test_node_exists(self, parse):
        g = parse("09_environment_variable.launch.xml")
        assert len(g.all_nodes) == 1

    def test_env_vars_recorded(self, parse):
        g = parse("09_environment_variable.launch.xml")
        env_names = [name for name, _ in g.root.set_environment]
        assert "MY_ENV_VAR" in env_names
        assert "ROS_LOG_DIR" in env_names


# ---------------------------------------------------------------------------
# 10: Conditions
# ---------------------------------------------------------------------------

class TestXmlConditions:
    def test_false_conditioned_node_is_not_started(self, parse):
        # use_sim defaults to true, so launch skips real_listener.
        g = parse("10_conditions.launch.xml")
        assert sorted(n.name for n in g.all_nodes) == ["always_talker", "sim_talker"]

    def test_if_condition(self, parse):
        g = parse("10_conditions.launch.xml")
        sim = [n for n in g.all_nodes if n.name == "sim_talker"][0]
        assert sim.condition is not None
        assert "IfCondition" in sim.condition

    def test_if_condition_true(self, parse):
        g = parse("10_conditions.launch.xml")
        sim = [n for n in g.all_nodes if n.name == "sim_talker"][0]
        assert sim.condition_result is True

    def test_no_condition(self, parse):
        g = parse("10_conditions.launch.xml")
        always = [n for n in g.all_nodes if n.name == "always_talker"][0]
        assert always.condition is None


# ---------------------------------------------------------------------------
# 11: Remappings
# ---------------------------------------------------------------------------

class TestXmlRemappings:
    def test_three_remappings(self, parse):
        g = parse("11_remappings.launch.xml")
        assert len(g.all_nodes[0].remappings) == 3

    def test_absolute_remap(self, parse):
        g = parse("11_remappings.launch.xml")
        assert ("/chatter", "/renamed_topic") in g.all_nodes[0].remappings

    def test_relative_remap(self, parse):
        g = parse("11_remappings.launch.xml")
        assert ("~/local_topic", "/global_topic") in g.all_nodes[0].remappings


# ---------------------------------------------------------------------------
# 13: ExecuteProcess
# ---------------------------------------------------------------------------

class TestXmlExecuteProcess:
    def test_node_exists(self, parse):
        g = parse("13_execute_process.launch.xml")
        assert len(g.all_nodes) == 1

    def test_process_recorded(self, parse):
        g = parse("13_execute_process.launch.xml")
        assert len(g.root.execute_processes) >= 1


# ---------------------------------------------------------------------------
# 14: TimerAction
# ---------------------------------------------------------------------------

class TestXmlTimerAction:
    def test_both_nodes_found(self, parse):
        """TimerAction sub-entities should be walked — both nodes extracted."""
        g = parse("14_timer_action.launch.xml")
        assert len(g.all_nodes) == 2
        names = [n.name for n in g.all_nodes]
        assert "immediate_talker" in names
        assert "delayed_listener" in names


# ---------------------------------------------------------------------------
# 15: PushRosNamespace standalone
# ---------------------------------------------------------------------------

class TestXmlPushNamespaceStandalone:
    def test_two_nodes(self, parse):
        g = parse("15_push_namespace_standalone.launch.xml")
        assert len(g.all_nodes) == 2

    def test_namespace_applied(self, parse):
        g = parse("15_push_namespace_standalone.launch.xml")
        for node in g.all_nodes:
            assert node.namespace is not None
            assert "standalone_ns" in node.namespace


# ---------------------------------------------------------------------------
# 16: Respawn
# ---------------------------------------------------------------------------

class TestXmlRespawn:
    def test_respawn_true(self, parse):
        g = parse("16_respawn.launch.xml")
        assert g.all_nodes[0].respawn is True

    def test_respawn_delay(self, parse):
        g = parse("16_respawn.launch.xml")
        assert g.all_nodes[0].respawn_delay == 2.0

    def test_output(self, parse):
        g = parse("16_respawn.launch.xml")
        assert g.all_nodes[0].output == "screen"


# ---------------------------------------------------------------------------
# 18: Nested groups
# ---------------------------------------------------------------------------

class TestXmlNestedGroups:
    def test_two_nodes(self, parse):
        g = parse("18_nested_groups.launch.xml")
        assert len(g.all_nodes) == 2

    def test_level1_namespace(self, parse):
        g = parse("18_nested_groups.launch.xml")
        l1 = [n for n in g.all_nodes if n.name == "l1_talker"][0]
        assert l1.namespace is not None
        assert "level_1" in l1.namespace

    def test_level2_namespace(self, parse):
        """Nested group should accumulate namespaces: /level_1/level_2."""
        g = parse("18_nested_groups.launch.xml")
        l2 = [n for n in g.all_nodes if n.name == "l2_listener"][0]
        assert l2.namespace is not None
        assert "level_1" in l2.namespace
        assert "level_2" in l2.namespace


