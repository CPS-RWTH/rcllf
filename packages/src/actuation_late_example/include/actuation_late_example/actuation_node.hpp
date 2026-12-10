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

#ifndef ACTUATION_LATE_EXAMPLE__ACTUATION_NODE_HPP_
#define ACTUATION_LATE_EXAMPLE__ACTUATION_NODE_HPP_

#include <cstdint>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"

namespace actuation_late_example
{

/// A 10 Hz actuator command: tick k publishes 1000 + 7 k on
/// /actuation. On ticks 3 and 7 the callback first busy-waits 30 ms, so that
/// publish leaves 30 ms or more after its tag.
class ActuationNode : public rclcpp::Node
{
public:
  explicit ActuationNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_tick();

  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  int64_t tick_ = 0;
};

}  // namespace actuation_late_example

#endif  // ACTUATION_LATE_EXAMPLE__ACTUATION_NODE_HPP_
