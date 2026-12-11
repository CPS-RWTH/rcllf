# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: IfCondition and UnlessCondition on nodes.
import launch
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='sim_talker',
            condition=IfCondition(LaunchConfiguration('use_sim')),
        ),
        Node(
            package='demo_nodes_cpp',
            executable='listener',
            name='real_listener',
            condition=UnlessCondition(LaunchConfiguration('use_sim')),
        ),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='always_talker',
        ),
    ])
