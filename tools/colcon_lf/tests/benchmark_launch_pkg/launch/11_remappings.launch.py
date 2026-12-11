# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: Comprehensive remapping coverage.
import launch
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='remap_talker',
            remappings=[
                ('/chatter', '/renamed_topic'),
                ('~/local_topic', '/global_topic'),
                ('/input', '/sensor/data'),
            ],
        ),
    ])
