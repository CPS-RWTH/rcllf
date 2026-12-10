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

#include "actuation_late_example/sink_node.hpp"

#include <functional>
#include <memory>

namespace actuation_late_example
{

SinkNode::SinkNode(const rclcpp::NodeOptions & options)
: Node("sink_node", options)
{
  subscription_ = this->create_subscription<std_msgs::msg::Int64>(
    "actuation", 10, std::bind(&SinkNode::on_actuation, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Sink node started.");
}

void SinkNode::on_actuation(const std_msgs::msg::Int64::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "sink value=%lld",
    static_cast<long long>(msg->data));  // NOLINT(runtime/int)
}

}  // namespace actuation_late_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<actuation_late_example::SinkNode>());
  rclcpp::shutdown();
  return 0;
}
