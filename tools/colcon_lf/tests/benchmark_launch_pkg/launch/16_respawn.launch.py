# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: Node with respawn configuration.
import launch
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='respawn_talker',
            respawn=True,
            respawn_delay=2.0,
            output='screen',
        ),
    ])
