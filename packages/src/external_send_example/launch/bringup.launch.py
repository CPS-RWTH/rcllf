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

# Subscription callbacks on external topics that send a request or a goal.
#
# All nodes stay in the root namespace. The servers' classes take no
# NodeOptions, so under rcllf a launch namespace would not reach them.
#
# Feed it with
#   ros2 topic pub --times 3 /ext_request std_msgs/msg/Float64 "{data: 4.0}"
#   ros2 topic pub --times 2 /ext_goal std_msgs/msg/Int32 "{data: 5}"

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='service_example',
            executable='service_server_node',
            name='service_server',
            output='screen',
        ),
        Node(
            package='external_send_example',
            executable='external_request_node',
            name='external_request',
            output='screen',
        ),
        Node(
            package='action_example',
            executable='action_server_node',
            name='action_server',
            output='screen',
        ),
        Node(
            package='external_send_example',
            executable='external_goal_node',
            name='external_goal',
            output='screen',
        ),
    ])
