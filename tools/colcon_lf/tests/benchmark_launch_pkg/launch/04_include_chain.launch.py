# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: IncludeLaunchDescription referencing another launch file.
import os
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    this_dir = os.path.dirname(os.path.realpath(__file__))
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='main_talker',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(this_dir, 'includes', 'included_node.launch.py')
            ),
        ),
    ])
