# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: SetLaunchConfiguration setting launch-level variables.
import launch
from launch.actions import DeclareLaunchArgument, SetLaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        DeclareLaunchArgument('base_name', default_value='robot'),
        SetLaunchConfiguration('full_name', 'robot_node'),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='config_talker',
        ),
    ])
