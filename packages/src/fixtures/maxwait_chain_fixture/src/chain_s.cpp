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

#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>

#include "maxwait_chain_fixture/chain_s.hpp"

namespace maxwait_chain_fixture
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

ChainS::ChainS(const rclcpp::NodeOptions & options)
: Node("chain_s", options)
{
  if (const char * v = std::getenv("CHAIN_S_TICKS")) {
    ticks_ = static_cast<int>(std::strtol(v, nullptr, 10));
  }
  if (const char * v = std::getenv("CHAIN_S_STALL_TICK")) {
    stall_tick_ = static_cast<int>(std::strtol(v, nullptr, 10));
  }
  if (const char * v = std::getenv("CHAIN_S_STALL_MS")) {
    stall_ = std::chrono::milliseconds(std::strtoll(v, nullptr, 10));
  }
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  pub_s_ = this->create_publisher<std_msgs::msg::Header>("/chain/s", qos);
  timer_ = this->create_wall_timer(10ms, std::bind(&ChainS::on_tick, this));
  RCLCPP_INFO(
    this->get_logger(), "chain_s: ticks=%d stall_tick=%d stall_ms=%lld", ticks_, stall_tick_,
    static_cast<long long>(stall_.count()));  // NOLINT(runtime/int)
}

void ChainS::on_tick()
{
  const int tick = tick_++;
  if (tick >= ticks_) {
    return;
  }
  if (tick == stall_tick_ && stall_.count() > 0) {
    RCLCPP_INFO(
      this->get_logger(), "chain_s: stall tick=%d ms=%lld", tick,
      static_cast<long long>(stall_.count()));  // NOLINT(runtime/int)
    std::this_thread::sleep_for(stall_);
  }
  std_msgs::msg::Header msg;
  msg.frame_id = "s" + std::to_string(tick);
  msg.stamp = rclcpp::Time(tick, 0);
  pub_s_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "chain_s: tick=%d payload=%s", tick, msg.frame_id.c_str());
}

}  // namespace maxwait_chain_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<maxwait_chain_fixture::ChainS>());
  rclcpp::shutdown();
  return 0;
}
