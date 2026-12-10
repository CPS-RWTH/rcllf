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

#ifndef SELF_LOOP_EXAMPLE__SELF_LOOP_OVERLOAD_NODE_HPP_
#define SELF_LOOP_EXAMPLE__SELF_LOOP_OVERLOAD_NODE_HPP_

#include <cstdint>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

namespace self_loop_example
{

// The self loop under CPU overload: a 10 ms timer
// publishes 0 to 19 on "self_overload", and the node's own subscription
// spends 15 ms of CPU per message on a BEST_EFFORT depth-2 reader.
class SelfLoopOverloadNode : public rclcpp::Node
{
public:
  explicit SelfLoopOverloadNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void timer_callback();
  void count_callback(const std_msgs::msg::Int32::SharedPtr msg);

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_;
  int32_t count_;
};

}  // namespace self_loop_example

#endif  // SELF_LOOP_EXAMPLE__SELF_LOOP_OVERLOAD_NODE_HPP_
