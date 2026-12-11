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

# corr_legacy_two_group_publisher and corr_sub_2. Built federated per
# node and run with an LF timeout, the publisher merges two groups' writes to the
# legacy /corr/a edge at one tag and must run to its stop tag.

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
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
