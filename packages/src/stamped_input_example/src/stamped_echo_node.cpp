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

#include "stamped_input_example/stamped_echo_node.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>

using namespace std::chrono_literals;

namespace stamped_input_example
{

StampedEchoNode::StampedEchoNode(const rclcpp::NodeOptions & options)
: Node("stamped_echo_node", options)
{
  publisher_ = this->create_publisher<std_msgs::msg::Int64>("stamped_out", 10);
  subscription_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "stamped_in", 10,
    std::bind(&StampedEchoNode::on_stamped_in, this, std::placeholders::_1));
  timer_ = this->create_wall_timer(100ms, std::bind(&StampedEchoNode::on_tick, this));
  RCLCPP_INFO(this->get_logger(), "Stamped echo node started.");
}

void StampedEchoNode::on_stamped_in(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  const auto seq = static_cast<int64_t>(msg->point.x);
  sum_ += seq;
  std_msgs::msg::Int64 out;
  out.data = sum_;
  publisher_->publish(out);
  RCLCPP_INFO(
    this->get_logger(), "stamped_in seq=%lld sum=%lld",
    static_cast<long long>(seq), static_cast<long long>(sum_));  // NOLINT(runtime/int)
}

void StampedEchoNode::on_tick()
{
  ++tick_;
  std_msgs::msg::Int64 out;
  out.data = sum_ * 1000 + tick_;
  publisher_->publish(out);
}

}  // namespace stamped_input_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<stamped_input_example::StampedEchoNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
