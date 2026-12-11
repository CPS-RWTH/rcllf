# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Benchmark tests for the launch file parser.

Uses synthetic launch files in benchmark_launch_pkg/ to test every ROS2
launch pattern in isolation. Each test class corresponds to one benchmark
launch file and asserts exact expected output.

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
    """Return a helper that parses a benchmark launch file."""
    from colcon_lf.launch_analysis.parser import parse_launch, clear_parse_launch_cache

    clear_parse_launch_cache()

    def _parse(launch_name: str):
        path = _LAUNCH_DIR / launch_name
        assert path.exists(), f"Benchmark launch file not found: {path}"
        return parse_launch(path, workspace_root=_BENCHMARK_PKG)

    return _parse


# ---------------------------------------------------------------------------
# 01: Single Node
# ---------------------------------------------------------------------------

class TestSingleNode:
    def test_one_node(self, parse):
        g = parse("01_single_node.launch.py")
        assert len(g.all_nodes) == 1

    def test_package(self, parse):
        g = parse("01_single_node.launch.py")
        assert g.all_nodes[0].package == "demo_nodes_cpp"

    def test_executable(self, parse):
        g = parse("01_single_node.launch.py")
        assert g.all_nodes[0].executable == "talker"

    def test_name(self, parse):
        g = parse("01_single_node.launch.py")
        assert g.all_nodes[0].name == "my_talker"

    def test_namespace(self, parse):
        g = parse("01_single_node.launch.py")
        assert g.all_nodes[0].namespace == "/test_ns"

    def test_parameters(self, parse):
        g = parse("01_single_node.launch.py")
        assert g.all_nodes[0].parameters.get("rate") == 2.0

    def test_remappings(self, parse):
        g = parse("01_single_node.launch.py")
        assert ("/chatter", "/my_topic") in g.all_nodes[0].remappings

    def test_output(self, parse):
        g = parse("01_single_node.launch.py")
        assert g.all_nodes[0].output == "screen"

    def test_arguments(self, parse):
        g = parse("01_single_node.launch.py")
        assert "--ros-args" in g.all_nodes[0].arguments


# ---------------------------------------------------------------------------
# 02: ComposableNodeContainer
# ---------------------------------------------------------------------------

class TestComposableContainer:
    def test_two_components(self, parse):
        g = parse("02_composable_container.launch.py")
        components = [n for n in g.all_nodes if n.is_component]
        assert len(components) == 2

    def test_talker_plugin(self, parse):
        g = parse("02_composable_container.launch.py")
        talker = [n for n in g.all_nodes if n.name == "talker_component"][0]
        assert talker.executable == "composition::Talker"
        assert talker.is_component is True

    def test_container_name(self, parse):
        g = parse("02_composable_container.launch.py")
        talker = [n for n in g.all_nodes if n.name == "talker_component"][0]
        assert talker.composable_container == "my_container"

    def test_component_parameters(self, parse):
        """ComposableNode parameters should be extracted."""
        g = parse("02_composable_container.launch.py")
        talker = [n for n in g.all_nodes if n.name == "talker_component"][0]
        assert talker.parameters.get("rate") == 1.0

    def test_component_remappings(self, parse):
        """ComposableNode remappings should be extracted."""
        g = parse("02_composable_container.launch.py")
        talker = [n for n in g.all_nodes if n.name == "talker_component"][0]
        assert ("/chatter", "/comp_topic") in talker.remappings


# ---------------------------------------------------------------------------
# 03: LoadComposableNodes
# ---------------------------------------------------------------------------

class TestLoadComposableNodes:
    def test_two_loaded_nodes(self, parse):
        g = parse("03_load_composable.launch.py")
        components = [n for n in g.all_nodes if n.is_component]
        assert len(components) == 2

    def test_loaded_talker_params(self, parse):
        """LoadComposableNodes should extract parameters from ComposableNode."""
        g = parse("03_load_composable.launch.py")
        talker = [n for n in g.all_nodes if n.name == "loaded_talker"][0]
        assert talker.parameters.get("frequency") == 5.0

    def test_loaded_talker_remappings(self, parse):
        """LoadComposableNodes should extract remappings from ComposableNode."""
        g = parse("03_load_composable.launch.py")
        talker = [n for n in g.all_nodes if n.name == "loaded_talker"][0]
        assert ("/chatter", "/loaded_topic") in talker.remappings


# ---------------------------------------------------------------------------
# 04: Include chain
# ---------------------------------------------------------------------------

class TestIncludeChain:
    def test_two_nodes_total(self, parse):
        g = parse("04_include_chain.launch.py")
        assert len(g.all_nodes) == 2

    def test_main_talker(self, parse):
        g = parse("04_include_chain.launch.py")
        names = [n.name for n in g.all_nodes]
        assert "main_talker" in names

    def test_included_listener(self, parse):
        g = parse("04_include_chain.launch.py")
        names = [n.name for n in g.all_nodes]
        assert "included_listener" in names

    def test_has_include(self, parse):
        g = parse("04_include_chain.launch.py")
        assert len(g.root.includes) == 1


# ---------------------------------------------------------------------------
# 05: GroupAction + PushRosNamespace
# ---------------------------------------------------------------------------

class TestGroupNamespace:
    def test_three_nodes(self, parse):
        g = parse("05_group_namespace.launch.py")
        assert len(g.all_nodes) == 3

    def test_root_no_namespace(self, parse):
        g = parse("05_group_namespace.launch.py")
        root = [n for n in g.all_nodes if n.name == "root_talker"][0]
        assert root.namespace is None or root.namespace == ""

    def test_namespaced_talker(self, parse):
        g = parse("05_group_namespace.launch.py")
        ns = [n for n in g.all_nodes if n.name == "namespaced_talker"][0]
        assert ns.namespace is not None
        assert "robot_1" in ns.namespace

    def test_namespaced_listener(self, parse):
        g = parse("05_group_namespace.launch.py")
        ns = [n for n in g.all_nodes if n.name == "namespaced_listener"][0]
        assert ns.namespace is not None
        assert "robot_1" in ns.namespace


# ---------------------------------------------------------------------------
# 06: OpaqueFunction
# ---------------------------------------------------------------------------

class TestOpaqueFunction:
    def test_one_node(self, parse):
        g = parse("06_opaque_function.launch.py")
        assert len(g.all_nodes) == 1

    def test_node_name_resolved(self, parse):
        g = parse("06_opaque_function.launch.py")
        assert g.all_nodes[0].name == "opaque_talker"

    def test_no_errors(self, parse):
        g = parse("06_opaque_function.launch.py")
        assert g.root.errors == []


# ---------------------------------------------------------------------------
# 07: SetParameter
# ---------------------------------------------------------------------------

class TestSetParameter:
    def test_node_exists(self, parse):
        g = parse("07_set_parameter.launch.py")
        assert len(g.all_nodes) == 1

    def test_set_parameters_recorded(self, parse):
        """SetParameter actions should be recorded in file_info."""
        g = parse("07_set_parameter.launch.py")
        param_names = [name for name, _ in g.root.set_parameters]
        assert "use_sim_time" in param_names
        assert "global_rate" in param_names


# ---------------------------------------------------------------------------
# 08: SetLaunchConfiguration
# ---------------------------------------------------------------------------

class TestSetLaunchConfiguration:
    def test_node_exists(self, parse):
        g = parse("08_set_launch_config.launch.py")
        assert len(g.all_nodes) == 1

    def test_set_configurations_recorded(self, parse):
        """SetLaunchConfiguration should be recorded."""
        g = parse("08_set_launch_config.launch.py")
        config_names = [name for name, _ in g.root.set_configurations]
        assert "full_name" in config_names


# ---------------------------------------------------------------------------
# 09: SetEnvironmentVariable
# ---------------------------------------------------------------------------

class TestSetEnvironmentVariable:
    def test_node_exists(self, parse):
        g = parse("09_environment_variable.launch.py")
        assert len(g.all_nodes) == 1

    def test_env_vars_recorded(self, parse):
        """SetEnvironmentVariable should be recorded."""
        g = parse("09_environment_variable.launch.py")
        env_names = [name for name, _ in g.root.set_environment]
        assert "MY_ENV_VAR" in env_names
        assert "ROS_LOG_DIR" in env_names


# ---------------------------------------------------------------------------
# 10: Conditions
# ---------------------------------------------------------------------------

class TestConditions:
    def test_false_conditioned_node_is_not_started(self, parse):
        # use_sim defaults to true, so launch skips real_listener.
        g = parse("10_conditions.launch.py")
        assert sorted(n.name for n in g.all_nodes) == ["always_talker", "sim_talker"]

    def test_if_condition(self, parse):
        g = parse("10_conditions.launch.py")
        sim = [n for n in g.all_nodes if n.name == "sim_talker"][0]
        assert sim.condition is not None
        assert "IfCondition" in sim.condition

    def test_if_condition_true(self, parse):
        g = parse("10_conditions.launch.py")
        sim = [n for n in g.all_nodes if n.name == "sim_talker"][0]
        assert sim.condition_result is True

    def test_no_condition(self, parse):
        g = parse("10_conditions.launch.py")
        always = [n for n in g.all_nodes if n.name == "always_talker"][0]
        assert always.condition is None


# ---------------------------------------------------------------------------
# 11: Remappings
# ---------------------------------------------------------------------------

class TestRemappings:
    def test_three_remappings(self, parse):
        g = parse("11_remappings.launch.py")
        assert len(g.all_nodes[0].remappings) == 3

    def test_absolute_remap(self, parse):
        g = parse("11_remappings.launch.py")
        assert ("/chatter", "/renamed_topic") in g.all_nodes[0].remappings

    def test_relative_remap(self, parse):
        g = parse("11_remappings.launch.py")
        assert ("~/local_topic", "/global_topic") in g.all_nodes[0].remappings


# ---------------------------------------------------------------------------
# 12: Parameter files
# ---------------------------------------------------------------------------

class TestParameterFiles:
    def test_one_node(self, parse):
        g = parse("12_parameter_files.launch.py")
        assert len(g.all_nodes) == 1

    def test_param_file_resolved(self, parse):
        g = parse("12_parameter_files.launch.py")
        node = g.all_nodes[0]
        assert len(node.parameter_files) >= 1
        assert any("test_params.yaml" in str(pf) for pf in node.parameter_files)

    def test_inline_param_also_present(self, parse):
        g = parse("12_parameter_files.launch.py")
        assert g.all_nodes[0].parameters.get("override_param") == 42


# ---------------------------------------------------------------------------
# 13: ExecuteProcess
# ---------------------------------------------------------------------------

class TestExecuteProcess:
    def test_node_exists(self, parse):
        g = parse("13_execute_process.launch.py")
        assert len(g.all_nodes) == 1

    def test_process_recorded(self, parse):
        """ExecuteProcess should be recorded in file_info."""
        g = parse("13_execute_process.launch.py")
        assert len(g.root.execute_processes) >= 1


# ---------------------------------------------------------------------------
# 14: TimerAction
# ---------------------------------------------------------------------------

class TestTimerAction:
    def test_both_nodes_found(self, parse):
        """TimerAction sub-entities should be walked — both nodes extracted."""
        g = parse("14_timer_action.launch.py")
        assert len(g.all_nodes) == 2
        names = [n.name for n in g.all_nodes]
        assert "immediate_talker" in names
        assert "delayed_listener" in names


# ---------------------------------------------------------------------------
# 15: PushRosNamespace standalone
# ---------------------------------------------------------------------------

class TestPushNamespaceStandalone:
    def test_two_nodes(self, parse):
        g = parse("15_push_namespace_standalone.launch.py")
        assert len(g.all_nodes) == 2

    def test_namespace_applied(self, parse):
        """Standalone PushRosNamespace should apply to subsequent nodes."""
        g = parse("15_push_namespace_standalone.launch.py")
        for node in g.all_nodes:
            assert node.namespace is not None
            assert "standalone_ns" in node.namespace


# ---------------------------------------------------------------------------
# 16: Respawn
# ---------------------------------------------------------------------------

class TestRespawn:
    def test_respawn_true(self, parse):
        g = parse("16_respawn.launch.py")
        assert g.all_nodes[0].respawn is True

    def test_respawn_delay(self, parse):
        g = parse("16_respawn.launch.py")
        assert g.all_nodes[0].respawn_delay == 2.0

    def test_output(self, parse):
        g = parse("16_respawn.launch.py")
        assert g.all_nodes[0].output == "screen"


# ---------------------------------------------------------------------------
# 17: Multi-node
# ---------------------------------------------------------------------------

class TestMultiNode:
    def test_three_nodes(self, parse):
        g = parse("17_multi_node.launch.py")
        assert len(g.all_nodes) == 3

    def test_different_namespaces(self, parse):
        g = parse("17_multi_node.launch.py")
        t1 = [n for n in g.all_nodes if n.name == "talker_1"][0]
        t2 = [n for n in g.all_nodes if n.name == "talker_2"][0]
        assert t1.namespace == "/ns_a"
        assert t2.namespace == "/ns_b"

    def test_different_params(self, parse):
        g = parse("17_multi_node.launch.py")
        t1 = [n for n in g.all_nodes if n.name == "talker_1"][0]
        t2 = [n for n in g.all_nodes if n.name == "talker_2"][0]
        assert t1.parameters.get("rate") == 1.0
        assert t2.parameters.get("rate") == 2.0


# ---------------------------------------------------------------------------
# 18: Nested groups
# ---------------------------------------------------------------------------

class TestNestedGroups:
    def test_two_nodes(self, parse):
        g = parse("18_nested_groups.launch.py")
        assert len(g.all_nodes) == 2

    def test_level1_namespace(self, parse):
        g = parse("18_nested_groups.launch.py")
        l1 = [n for n in g.all_nodes if n.name == "l1_talker"][0]
        assert l1.namespace is not None
        assert "level_1" in l1.namespace

    def test_level2_namespace(self, parse):
        """Nested group should accumulate namespaces: /level_1/level_2."""
        g = parse("18_nested_groups.launch.py")
        l2 = [n for n in g.all_nodes if n.name == "l2_listener"][0]
        assert l2.namespace is not None
        assert "level_1" in l2.namespace
        assert "level_2" in l2.namespace


# ---------------------------------------------------------------------------
# 19: OpaqueFunction with composable nodes
# ---------------------------------------------------------------------------

class TestOpaqueWithComposable:
    def test_node_extracted(self, parse):
        """OpaqueFunction returning LoadComposableNodes should extract nodes."""
        g = parse("19_opaque_with_composable.launch.py")
        components = [n for n in g.all_nodes if n.is_component]
        assert len(components) >= 1

    def test_dynamic_talker_name(self, parse):
        g = parse("19_opaque_with_composable.launch.py")
        names = [n.name for n in g.all_nodes]
        assert "dynamic_talker" in names

    def test_no_errors(self, parse):
        g = parse("19_opaque_with_composable.launch.py")
        assert g.root.errors == []


# ---------------------------------------------------------------------------
# 20: Full system
# ---------------------------------------------------------------------------

class TestFullSystem:
    def test_at_least_five_nodes(self, parse):
        """Full system should find direct node + conditional + group + component + included."""
        g = parse("20_full_system.launch.py")
        assert len(g.all_nodes) >= 5

    def test_system_talker(self, parse):
        g = parse("20_full_system.launch.py")
        names = [n.name for n in g.all_nodes]
        assert "system_talker" in names

    def test_conditional_node(self, parse):
        g = parse("20_full_system.launch.py")
        sim = [n for n in g.all_nodes if n.name == "sim_listener"][0]
        assert sim.condition is not None

    def test_sensor_namespace(self, parse):
        g = parse("20_full_system.launch.py")
        sensor = [n for n in g.all_nodes if n.name == "sensor_publisher"][0]
        assert sensor.namespace is not None
        assert "sensors" in sensor.namespace

    def test_component_in_container(self, parse):
        g = parse("20_full_system.launch.py")
        comp = [n for n in g.all_nodes if n.name == "proc_talker"][0]
        assert comp.is_component is True
        assert comp.composable_container == "processing_container"

    def test_included_node(self, parse):
        g = parse("20_full_system.launch.py")
        names = [n.name for n in g.all_nodes]
        assert "included_listener" in names

    def test_environment_recorded(self, parse):
        g = parse("20_full_system.launch.py")
        env_names = [name for name, _ in g.root.set_environment]
        assert "SYSTEM_MODE" in env_names

    def test_has_arguments(self, parse):
        g = parse("20_full_system.launch.py")
        arg_names = [a.name for a in g.root.arguments]
        assert "use_sim" in arg_names
        assert "namespace" in arg_names

    def test_no_errors(self, parse):
        g = parse("20_full_system.launch.py")
        assert g.root.errors == []
