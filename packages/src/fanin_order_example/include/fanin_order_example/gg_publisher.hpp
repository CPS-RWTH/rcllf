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

#ifndef FANIN_ORDER_EXAMPLE__GG_PUBLISHER_HPP_
#define FANIN_ORDER_EXAMPLE__GG_PUBLISHER_HPP_

#include <cstdint>
#include <cstdio>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace fanin_order_example
{

// One class, launched twice (gg_pub_a, gg_pub_b): each instance publishes
// "<pub_id>:<seq>" on /cmd every 20 ms. The period
// is a literal, so the rcllf analyzer reads it; a parameter period is not
// analyzed.
class GgPublisher : public rclcpp::Node
{
public:
  explicit GgPublisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~GgPublisher() override;

private:
  void on_timer();
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string pub_id_;
  uint64_t seq_;
  std::FILE * log_;
};

}  // namespace fanin_order_example

#endif  // FANIN_ORDER_EXAMPLE__GG_PUBLISHER_HPP_
