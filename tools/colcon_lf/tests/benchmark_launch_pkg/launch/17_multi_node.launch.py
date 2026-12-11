# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: Multiple nodes with different configurations in one launch file.
import launch
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker_1',
            namespace='/ns_a',
            parameters=[{'rate': 1.0}],
        ),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker_2',
            namespace='/ns_b',
            parameters=[{'rate': 2.0}],
            remappings=[('/chatter', '/topic_b')],
        ),
        Node(
            package='demo_nodes_cpp',
            executable='listener',
            name='listener_1',
            namespace='/ns_a',
        ),
    ])
