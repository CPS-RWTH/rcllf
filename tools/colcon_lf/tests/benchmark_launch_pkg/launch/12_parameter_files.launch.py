# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: Node with parameter files from local config directory.
import os
import launch
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
        'config',
    )
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='file_param_talker',
            parameters=[
                os.path.join(config_dir, 'test_params.yaml'),
                {'override_param': 42},
            ],
        ),
    ])
