# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: PushRosNamespace used outside GroupAction (standalone).
import launch
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return launch.LaunchDescription([
        PushRosNamespace('standalone_ns'),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='ns_talker',
        ),
        Node(
            package='demo_nodes_cpp',
            executable='listener',
            name='ns_listener',
        ),
    ])
