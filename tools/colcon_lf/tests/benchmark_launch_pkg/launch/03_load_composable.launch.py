# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: LoadComposableNodes loading components into an existing container.
import launch
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    container = ComposableNodeContainer(
        name='shared_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[],
    )

    loader = LoadComposableNodes(
        composable_node_descriptions=[
            ComposableNode(
                package='composition',
                plugin='composition::Talker',
                name='loaded_talker',
                parameters=[{'frequency': 5.0}],
                remappings=[('/chatter', '/loaded_topic')],
            ),
            ComposableNode(
                package='composition',
                plugin='composition::Listener',
                name='loaded_listener',
            ),
        ],
        target_container='shared_container',
    )

    return launch.LaunchDescription([container, loader])
