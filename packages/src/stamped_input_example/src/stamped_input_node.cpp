// Copyright 2026 rcllf Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "stamped_input_example/stamped_input_node.hpp"

#include <cstdint>
#include <functional>
#include <memory>

namespace stamped_input_example
{

StampedInputNode::StampedInputNode(const rclcpp::NodeOptions & options)
: Node("stamped_input_node", options)
{
  subscription_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "stamped_in", 10,
    std::bind(&StampedInputNode::on_stamped_in, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Stamped input node started.");
}

void StampedInputNode::on_stamped_in(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  const int64_t stamp_ns =
    static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL + msg->header.stamp.nanosec;
  // seq is carried in point.x; the test matches these lines to its feed.
  RCLCPP_INFO(
    this->get_logger(), "stamped_in seq=%d stamp_ns=%lld", static_cast<int>(msg->point.x),
    static_cast<long long>(stamp_ns));  // NOLINT(runtime/int)
}

}  // namespace stamped_input_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<stamped_input_example::StampedInputNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
