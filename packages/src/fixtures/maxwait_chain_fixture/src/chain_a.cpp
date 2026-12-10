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
#include <string>

#include "maxwait_chain_fixture/chain_a.hpp"

namespace maxwait_chain_fixture
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

ChainA::ChainA(const rclcpp::NodeOptions & options)
: Node("chain_a", options)
{
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  pub_a_ = this->create_publisher<std_msgs::msg::Header>("/chain/a", qos);
  sub_s_ = this->create_subscription<std_msgs::msg::Header>(
    "/chain/s", qos, std::bind(&ChainA::on_s, this, std::placeholders::_1));
  timer_ = this->create_wall_timer(10ms, std::bind(&ChainA::on_tick, this));
}

void ChainA::on_s(const std_msgs::msg::Header & msg)
{
  last_s_ = msg.frame_id;
  RCLCPP_INFO(this->get_logger(), "chain_a: got payload=%s", msg.frame_id.c_str());
}

void ChainA::on_tick()
{
  const int tick = tick_++;
  std_msgs::msg::Header msg;
  msg.frame_id = "a" + std::to_string(tick) + ":" + last_s_;
  msg.stamp = rclcpp::Time(tick, 0);
  pub_a_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "chain_a: tick=%d payload=%s", tick, msg.frame_id.c_str());
}

}  // namespace maxwait_chain_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<maxwait_chain_fixture::ChainA>());
  rclcpp::shutdown();
  return 0;
}
