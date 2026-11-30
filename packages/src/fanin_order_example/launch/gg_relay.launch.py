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

"""Fan-in at two microsteps of one time: a relay and a timer into gg_sub."""

# gg_pub_a relays /tick onto /cmd from a subscription callback, gg_pub_b
# publishes /cmd from its own timer. Both timers tick at the same tags, so with
# d = 0 on /tick and /cmd the two /cmd samples of a tag t leave at (t, 1) and
# (t, 0).

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Start gg_tick, gg_pub_a (relay), gg_pub_b (timer) and gg_sub."""
    return LaunchDescription([
        Node(
            package='fanin_order_example',
            executable='gg_tick',
            name='gg_tick',
            output='screen',
        ),
        Node(
            package='fanin_order_example',
            executable='gg_relay',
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
