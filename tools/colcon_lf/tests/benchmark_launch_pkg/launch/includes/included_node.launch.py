# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Included launch file: provides a single node for include chain tests.
import launch
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='listener',
            name='included_listener',
        ),
    ])
