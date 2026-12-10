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

#include "self_loop_example/self_loop_node.hpp"

#include <chrono>
#include <functional>

using namespace std::chrono_literals;

namespace self_loop_example
{

// Number of values published; the timer keeps firing afterwards but stays
// silent, so stock and rcllf runs receive the same finite sequence.
constexpr int32_t kNumValues = 20;

SelfLoopNode::SelfLoopNode(const rclcpp::NodeOptions & options)
: Node("self_loop_node", options), count_(0)
{
  publisher_ = this->create_publisher<std_msgs::msg::Int32>("self_count", 10);
  subscription_ = this->create_subscription<std_msgs::msg::Int32>(
    "self_count", 10,
    std::bind(&SelfLoopNode::count_callback, this, std::placeholders::_1));
  timer_ = this->create_wall_timer(100ms, std::bind(&SelfLoopNode::timer_callback, this));
  RCLCPP_INFO(this->get_logger(), "Self-loop node started.");
}

void SelfLoopNode::timer_callback()
{
  if (count_ >= kNumValues) {
    return;
  }
  std_msgs::msg::Int32 msg;
  msg.data = count_++;
  publisher_->publish(msg);
}

void SelfLoopNode::count_callback(const std_msgs::msg::Int32::SharedPtr msg)
{
  RCLCPP_INFO(this->get_logger(), "Received: %d", msg->data);
}

}  // namespace self_loop_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<self_loop_example::SelfLoopNode>());
  rclcpp::shutdown();
  return 0;
}
