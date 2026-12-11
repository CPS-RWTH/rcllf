# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: SetParameter setting global parameters.
import launch
try:
    from launch.actions import SetParameter
except ImportError:
    from launch_ros.actions import SetParameter
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        SetParameter(name='use_sim_time', value='true'),
        SetParameter(name='global_rate', value='20.0'),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='param_talker',
        ),
    ])
