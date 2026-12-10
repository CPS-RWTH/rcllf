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

# A lifecycle node with a subscription on an external topic.
# Nothing drives the transitions, so drive them and feed the topic with
#   ros2 lifecycle set /lifecycle_listener configure
#   ros2 topic pub --times 5 /lifecycle_input std_msgs/msg/String "{data: a}"

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='external_send_example',
            executable='lifecycle_listener_node',
            name='lifecycle_listener',
            output='screen',
        ),
    ])
