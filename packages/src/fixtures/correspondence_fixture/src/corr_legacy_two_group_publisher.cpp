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

#include "correspondence_fixture/corr_legacy_two_group_publisher.hpp"

namespace correspondence_fixture
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

CorrLegacyTwoGroupPublisher::CorrLegacyTwoGroupPublisher(const rclcpp::NodeOptions & options)
: Node("corr_legacy_two_group_publisher", options)
{
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  pub_a_ = this->create_publisher<std_msgs::msg::Header>("/corr/a", qos);
  group_a_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  group_b_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_a_ = this->create_wall_timer(
    200ms, std::bind(&CorrLegacyTwoGroupPublisher::on_a, this), group_a_);
  timer_b1_ = this->create_wall_timer(
    500ms, [this]() {on_b(1);}, group_b_);
  timer_b2_ = this->create_wall_timer(
    500ms, [this]() {on_b(2);}, group_b_);
  timer_b3_ = this->create_wall_timer(
    500ms, [this]() {on_b(3);}, group_b_);
}

void CorrLegacyTwoGroupPublisher::on_a()
{
  std_msgs::msg::Header msg;
  msg.frame_id = "A" + std::to_string(tick_a_++);
  pub_a_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "corr_pub: topic=/corr/a payload=%s", msg.frame_id.c_str());
}

void CorrLegacyTwoGroupPublisher::on_b(int timer)
{
  std_msgs::msg::Header msg;
  msg.frame_id = "B" + std::to_string(timer) + "_" + std::to_string(tick_b_[timer - 1]++);
  pub_a_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "corr_pub: topic=/corr/a payload=%s", msg.frame_id.c_str());
}

}  // namespace correspondence_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<correspondence_fixture::CorrLegacyTwoGroupPublisher>());
  rclcpp::shutdown();
  return 0;
}
