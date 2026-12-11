# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: ComposableNodeContainer with inline ComposableNode descriptions.
import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    return launch.LaunchDescription([
        ComposableNodeContainer(
            name='my_container',
            namespace='/container_ns',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='composition',
                    plugin='composition::Talker',
                    name='talker_component',
                    parameters=[{'rate': 1.0}],
                    remappings=[('/chatter', '/comp_topic')],
                ),
                ComposableNode(
                    package='composition',
                    plugin='composition::Listener',
                    name='listener_component',
                ),
            ],
            output='screen',
        ),
    ])
