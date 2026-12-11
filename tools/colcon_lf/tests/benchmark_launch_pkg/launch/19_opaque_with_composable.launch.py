# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# Test: OpaqueFunction that creates ComposableNodeContainer with LoadComposableNodes.
# This mimics the common autoware pattern.
import launch
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode


def launch_setup(context, *args, **kwargs):
    node_name = LaunchConfiguration('container_name').perform(context)

    container = ComposableNodeContainer(
        name=node_name,
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[],
        output='screen',
    )

    loader = LoadComposableNodes(
        composable_node_descriptions=[
            ComposableNode(
                package='composition',
                plugin='composition::Talker',
                name='dynamic_talker',
                parameters=[{'rate': 5.0}],
            ),
        ],
        target_container=node_name,
    )

    return [container, loader]


def generate_launch_description():
    return launch.LaunchDescription([
        DeclareLaunchArgument('container_name', default_value='opaque_container'),
        OpaqueFunction(function=launch_setup),
    ])
