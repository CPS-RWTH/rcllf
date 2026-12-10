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

#ifndef MAXWAIT_CHAIN_FIXTURE__CHAIN_B_HPP_
#define MAXWAIT_CHAIN_FIXTURE__CHAIN_B_HPP_

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace maxwait_chain_fixture
{

// Sink of the maxwait chain. Subscribes /chain/a and keeps the
// latest payload; its 10 ms wall timer logs it ("b<tick>:<last a payload>")
// so the log shows, per tick, which upstream samples reached the end of the
// chain and at which tick.
class ChainB : public rclcpp::Node
{
public:
  explicit ChainB(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_a(const std_msgs::msg::Header & msg);
  void on_tick();

  int tick_{0};
  std::string last_a_{"none"};

  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr sub_a_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace maxwait_chain_fixture

#endif  // MAXWAIT_CHAIN_FIXTURE__CHAIN_B_HPP_
