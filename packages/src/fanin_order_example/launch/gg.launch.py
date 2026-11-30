# Copyright 2026 rcllf Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Fan-in: two instances of one publisher class into one subscriber."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Start gg_pub_a and gg_pub_b (one class) and gg_sub on /cmd."""
    return LaunchDescription([
        Node(
            package='fanin_order_example',
            executable='gg_publisher',
            name='gg_pub_a',
            parameters=[{'pub_id': 'a'}],
            output='screen',
        ),
        Node(
            package='fanin_order_example',
            executable='gg_publisher',
            name='gg_pub_b',
            parameters=[{'pub_id': 'b'}],
            output='screen',
        ),
        Node(
            package='fanin_order_example',
            executable='gg_subscriber',
            name='gg_sub',
            output='screen',
        ),
    ])
