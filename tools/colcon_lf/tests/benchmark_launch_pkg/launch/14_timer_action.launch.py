# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: TimerAction for delayed node launches.
import launch
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='immediate_talker',
        ),
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='demo_nodes_cpp',
                    executable='listener',
                    name='delayed_listener',
                ),
            ],
        ),
    ])
