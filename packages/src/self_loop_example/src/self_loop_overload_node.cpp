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

#include "self_loop_example/self_loop_overload_node.hpp"

#include <chrono>
#include <functional>

using namespace std::chrono_literals;

namespace self_loop_example
{

constexpr int32_t kNumValues = 20;

// The work is longer than the publish period, so the node falls behind. It
// is spent with steady_clock, which neither ROS 2 time nor the rcllf logical
// clock intercepts.
constexpr std::chrono::milliseconds kWorkPerMessage{15};

SelfLoopOverloadNode::SelfLoopOverloadNode(const rclcpp::NodeOptions & options)
: Node("self_loop_overload_node", options), count_(0)
{
  publisher_ = this->create_publisher<std_msgs::msg::Int32>(
    "self_overload", rclcpp::QoS(10).best_effort());
  subscription_ = this->create_subscription<std_msgs::msg::Int32>(
    "self_overload", rclcpp::QoS(2).best_effort(),
    std::bind(&SelfLoopOverloadNode::count_callback, this, std::placeholders::_1));
  timer_ = this->create_wall_timer(10ms, std::bind(&SelfLoopOverloadNode::timer_callback, this));
  RCLCPP_INFO(this->get_logger(), "Self-loop overload node started.");
}

void SelfLoopOverloadNode::timer_callback()
{
  if (count_ >= kNumValues) {
    return;
  }
  std_msgs::msg::Int32 msg;
  msg.data = count_++;
  publisher_->publish(msg);
}

void SelfLoopOverloadNode::count_callback(const std_msgs::msg::Int32::SharedPtr msg)
{
  RCLCPP_INFO(this->get_logger(), "Received: %d", msg->data);
  const auto end = std::chrono::steady_clock::now() + kWorkPerMessage;
  volatile uint64_t sink = 0;
  while (std::chrono::steady_clock::now() < end) {
    sink = sink + 1;
  }
}

}  // namespace self_loop_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<self_loop_example::SelfLoopOverloadNode>());
  rclcpp::shutdown();
  return 0;
}
