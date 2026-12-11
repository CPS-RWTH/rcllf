# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: SetEnvironmentVariable action.
import launch
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        SetEnvironmentVariable('MY_ENV_VAR', 'hello'),
        SetEnvironmentVariable('ROS_LOG_DIR', '/tmp/test_logs'),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='env_talker',
        ),
    ])
