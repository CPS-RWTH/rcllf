# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: Basic single Node with all standard fields.
import launch
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='my_talker',
            namespace='/test_ns',
            output='screen',
            parameters=[{'rate': 2.0, 'use_sim_time': False}],
            remappings=[('/chatter', '/my_topic')],
            arguments=['--ros-args', '--log-level', 'debug'],
        ),
    ])
