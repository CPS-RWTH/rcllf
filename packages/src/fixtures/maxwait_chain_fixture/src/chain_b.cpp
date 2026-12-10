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

#include "maxwait_chain_fixture/chain_b.hpp"

namespace maxwait_chain_fixture
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

ChainB::ChainB(const rclcpp::NodeOptions & options)
: Node("chain_b", options)
{
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  sub_a_ = this->create_subscription<std_msgs::msg::Header>(
    "/chain/a", qos, std::bind(&ChainB::on_a, this, std::placeholders::_1));
  timer_ = this->create_wall_timer(10ms, std::bind(&ChainB::on_tick, this));
}

void ChainB::on_a(const std_msgs::msg::Header & msg)
{
  last_a_ = msg.frame_id;
  RCLCPP_INFO(this->get_logger(), "chain_b: got payload=%s", msg.frame_id.c_str());
}

void ChainB::on_tick()
{
  const int tick = tick_++;
  RCLCPP_INFO(this->get_logger(), "chain_b: tick=%d last=%s", tick, last_a_.c_str());
}

}  // namespace maxwait_chain_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<maxwait_chain_fixture::ChainB>());
  rclcpp::shutdown();
  return 0;
}
