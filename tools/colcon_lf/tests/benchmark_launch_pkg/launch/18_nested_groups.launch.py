# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: Nested GroupAction with multiple namespace levels.
import launch
from launch.actions import GroupAction
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return launch.LaunchDescription([
        GroupAction([
            PushRosNamespace('level_1'),
            Node(
                package='demo_nodes_cpp',
                executable='talker',
                name='l1_talker',
            ),
            GroupAction([
                PushRosNamespace('level_2'),
                Node(
                    package='demo_nodes_cpp',
                    executable='listener',
                    name='l2_listener',
                ),
            ]),
        ]),
    ])
