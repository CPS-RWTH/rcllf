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

#ifndef MAXWAIT_CHAIN_FIXTURE__CHAIN_S_HPP_
#define MAXWAIT_CHAIN_FIXTURE__CHAIN_S_HPP_

#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace maxwait_chain_fixture
{

// Maxwait chain micro-system, chain.launch.py:
// chain_s -> /chain/s -> chain_a -> /chain/a -> chain_b.
// Every node runs a 10 ms wall timer; chain_s publishes one /chain/s sample
// per tick (frame_id "s<tick>", stamp = tick). Each publishing callback
// publishes at most once per invocation outside any loop, so the analyzer
// proves k = 1 and the chain needs no max_publishes_per_invocation.
//
// Stall hook: CHAIN_S_STALL_TICK=<n> makes the timer callback of tick n sleep
// CHAIN_S_STALL_MS (default 60) milliseconds before it publishes, once. The
// sleep sits inside the activation, so the publication of tick n misses its
// cutoff t + max(0, d) + T + eps. The next tick's activation starts right
// after the sleep and is late too, counted from its logical tag.
//
// CHAIN_S_TICKS=<n> (default 300, 3 s) stops publishing after n ticks so a
// 30 s smoke run has a bounded, comparable number of expectations.
class ChainS : public rclcpp::Node
{
public:
  explicit ChainS(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_tick();

  int tick_{0};
  int ticks_{300};
  int stall_tick_{-1};
  std::chrono::milliseconds stall_{60};

  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_s_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace maxwait_chain_fixture

#endif  // MAXWAIT_CHAIN_FIXTURE__CHAIN_S_HPP_
