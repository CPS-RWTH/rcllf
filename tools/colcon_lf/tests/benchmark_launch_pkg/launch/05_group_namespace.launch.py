# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: GroupAction with PushRosNamespace.
import launch
from launch.actions import GroupAction
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='root_talker',
        ),
        GroupAction([
            PushRosNamespace('robot_1'),
            Node(
                package='demo_nodes_cpp',
                executable='talker',
                name='namespaced_talker',
            ),
            Node(
                package='demo_nodes_cpp',
                executable='listener',
                name='namespaced_listener',
            ),
        ]),
    ])
