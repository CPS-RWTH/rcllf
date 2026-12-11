# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: ExecuteProcess for non-ROS processes.
import launch
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        ExecuteProcess(
            cmd=['echo', 'hello'],
            name='echo_process',
            output='screen',
        ),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='process_talker',
        ),
    ])
