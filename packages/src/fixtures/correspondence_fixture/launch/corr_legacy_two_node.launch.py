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

# Two publisher nodes on /corr/a into one subscriber. Two timers of
# corr_legacy_one_group_publisher and the four of corr_legacy_two_group_publisher
# write the legacy /corr/a edges, up to six writes of two nodes at one tag, and
# corr_sub_2 must take every message of both.

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='correspondence_fixture',
            executable='corr_legacy_one_group_publisher',
            name='corr_legacy_one_group_publisher',
            output='screen',
        ),
        Node(
            package='correspondence_fixture',
            executable='corr_legacy_two_group_publisher',
            name='corr_legacy_two_group_publisher',
            output='screen',
        ),
        Node(
            package='correspondence_fixture',
            executable='corr_subscriber_a',
            name='corr_sub_2',
            output='screen',
        ),
    ])
