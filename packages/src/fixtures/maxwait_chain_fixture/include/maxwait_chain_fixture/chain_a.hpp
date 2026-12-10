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

#ifndef MAXWAIT_CHAIN_FIXTURE__CHAIN_A_HPP_
#define MAXWAIT_CHAIN_FIXTURE__CHAIN_A_HPP_

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace maxwait_chain_fixture
{

// Middle hop of the maxwait chain. Subscribes /chain/s and keeps
// the latest payload; its own 10 ms wall timer publishes one /chain/a sample
// per tick carrying that payload ("a<tick>:<last s payload>"). The timer is
// the publisher, not the subscription callback, so a held /chain/s join
// delays the timer's activation start. The cutoff counts from the tag, so
// that delay is charged to the /chain/a edge.
class ChainA : public rclcpp::Node
{
public:
  explicit ChainA(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_s(const std_msgs::msg::Header & msg);
  void on_tick();

  int tick_{0};
  std::string last_s_{"none"};

  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_a_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr sub_s_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace maxwait_chain_fixture

#endif  // MAXWAIT_CHAIN_FIXTURE__CHAIN_A_HPP_
