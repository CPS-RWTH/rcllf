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

#ifndef STAMPED_INPUT_EXAMPLE__STAMPED_ECHO_NODE_HPP_
#define STAMPED_INPUT_EXAMPLE__STAMPED_ECHO_NODE_HPP_

#include <cstdint>
#include <memory>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"

namespace stamped_input_example
{

/// The stamp-anchored /stamped_in of StampedInputNode plus an output with a
/// deadline, so a replay can be compared with its live run on what the system
/// published, not only on what it received.
///
/// Every /stamped_in message adds its seq (point.x) to a running sum and
/// publishes the sum on /stamped_out; a 100 ms timer publishes
/// sum * 1000 + tick. The timer's values depend on which inputs ran before
/// each of its tags, so a replay that moves an input across a timer tag, drops
/// one or adds one changes the published sequence.
class StampedEchoNode : public rclcpp::Node
{
public:
  explicit StampedEchoNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_stamped_in(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void on_tick();

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  int64_t sum_ = 0;
  int64_t tick_ = 0;
};

}  // namespace stamped_input_example

#endif  // STAMPED_INPUT_EXAMPLE__STAMPED_ECHO_NODE_HPP_
