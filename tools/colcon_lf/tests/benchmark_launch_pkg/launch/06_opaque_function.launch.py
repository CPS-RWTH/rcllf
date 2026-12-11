# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: OpaqueFunction that creates nodes dynamically.
import launch
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    node_name = LaunchConfiguration('node_name').perform(context)
    return [
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name=node_name,
            parameters=[{'rate': 1.0}],
        ),
    ]


def generate_launch_description():
    return launch.LaunchDescription([
        DeclareLaunchArgument('node_name', default_value='opaque_talker'),
        OpaqueFunction(function=launch_setup),
    ])
