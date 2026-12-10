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

#include "actuation_late_example/actuation_node.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>

namespace actuation_late_example
{

using namespace std::chrono_literals;

ActuationNode::ActuationNode(const rclcpp::NodeOptions & options)
: Node("actuation_node", options)
{
  publisher_ = this->create_publisher<std_msgs::msg::Int64>("actuation", 10);
  timer_ = this->create_wall_timer(100ms, std::bind(&ActuationNode::on_tick, this));
  RCLCPP_INFO(this->get_logger(), "Actuation node started.");
}

void ActuationNode::on_tick()
{
  const int64_t tick = tick_++;
  // The slowed ticks and the wait are the test's known delay: 30 ms is above
  // the 20 ms output_deadline_ns of lf/bound.execution.yaml and below the
  // 80 ms left of the 100 ms period, so the next tick starts on time.
  const bool slowed = tick == 3 || tick == 7;
  if (slowed) {
    const auto until = std::chrono::steady_clock::now() + 30ms;
    while (std::chrono::steady_clock::now() < until) {
    }
  }
  std_msgs::msg::Int64 msg;
  msg.data = 1000 + 7 * tick;
  publisher_->publish(msg);
  RCLCPP_INFO(
    this->get_logger(), "actuation tick=%lld value=%lld slowed=%d",
    static_cast<long long>(tick), static_cast<long long>(msg.data),  // NOLINT(runtime/int)
    slowed ? 1 : 0);
}

}  // namespace actuation_late_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<actuation_late_example::ActuationNode>());
  rclcpp::shutdown();
  return 0;
}
