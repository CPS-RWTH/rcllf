# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: Full system combining multiple patterns.
import os
import launch
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    this_dir = os.path.dirname(os.path.realpath(__file__))

    return launch.LaunchDescription([
        # Arguments
        DeclareLaunchArgument('use_sim', default_value='true'),
        DeclareLaunchArgument('namespace', default_value='system'),

        # Environment
        SetEnvironmentVariable('SYSTEM_MODE', 'test'),

        # Direct node
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='system_talker',
            output='screen',
        ),

        # Conditional node
        Node(
            package='demo_nodes_cpp',
            executable='listener',
            name='sim_listener',
            condition=IfCondition(LaunchConfiguration('use_sim')),
        ),

        # Namespaced group
        GroupAction([
            PushRosNamespace('sensors'),
            Node(
                package='demo_nodes_cpp',
                executable='talker',
                name='sensor_publisher',
                parameters=[{'rate': 10.0}],
            ),
        ]),

        # Container with components
        ComposableNodeContainer(
            name='processing_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='composition',
                    plugin='composition::Talker',
                    name='proc_talker',
                ),
            ],
        ),

        # Include
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(this_dir, 'includes', 'included_node.launch.py')
            ),
        ),
    ])
