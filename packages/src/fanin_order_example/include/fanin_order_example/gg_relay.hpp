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

#ifndef FANIN_ORDER_EXAMPLE__GG_RELAY_HPP_
#define FANIN_ORDER_EXAMPLE__GG_RELAY_HPP_

#include <cstdint>
#include <cstdio>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace fanin_order_example
{

/// a fan-in member that publishes on /cmd from a subscription
/// callback, so with d = 0 on /tick its sample leaves at microstep 1 of the
/// tag where a timer member publishes at microstep 0.
class GgRelay : public rclcpp::Node
{
public:
  explicit GgRelay(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~GgRelay() override;

private:
  void on_tick(const std_msgs::msg::String::SharedPtr msg);
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  std::string pub_id_;
  uint64_t seq_;
  std::FILE * log_;
};

}  // namespace fanin_order_example

#endif  // FANIN_ORDER_EXAMPLE__GG_RELAY_HPP_
