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

#include "correspondence_fixture/corr_stop_two_group_publisher.hpp"

namespace correspondence_fixture
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

CorrStopTwoGroupPublisher::CorrStopTwoGroupPublisher(const rclcpp::NodeOptions & options)
: Node("corr_stop_two_group_publisher", options)
{
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  pub_a_ = this->create_publisher<std_msgs::msg::Header>("/corr/a", qos);
  pub_q_ = this->create_publisher<std_msgs::msg::Header>("/corr/q", qos);
  group_a_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  group_b_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_a_ = this->create_wall_timer(
    200ms, std::bind(&CorrStopTwoGroupPublisher::on_a, this), group_a_);
  timer_b1_ = this->create_wall_timer(
    500ms, std::bind(&CorrStopTwoGroupPublisher::on_b1, this), group_b_);
  timer_b2_ = this->create_wall_timer(
    500ms, std::bind(&CorrStopTwoGroupPublisher::on_b2, this), group_b_);
  timer_b3_ = this->create_wall_timer(
    500ms, std::bind(&CorrStopTwoGroupPublisher::on_b3, this), group_b_);
  timer_b4_ = this->create_wall_timer(
    500ms, std::bind(&CorrStopTwoGroupPublisher::on_b4, this), group_b_);
}

void CorrStopTwoGroupPublisher::on_a()
{
  std_msgs::msg::Header msg;
  msg.frame_id = "A" + std::to_string(tick_a_++);
  pub_a_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "corr_pub: topic=/corr/a payload=%s", msg.frame_id.c_str());
}

// Each group b callback is a named member, since a lambda timer is not analyzed
// as a timer callback.
void CorrStopTwoGroupPublisher::on_b1()
{
  std_msgs::msg::Header msg;
  msg.frame_id = "B1_" + std::to_string(tick_b_[0]++);
  pub_q_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "corr_pub: topic=/corr/q payload=%s", msg.frame_id.c_str());
}

void CorrStopTwoGroupPublisher::on_b2()
{
  std_msgs::msg::Header msg;
  msg.frame_id = "B2_" + std::to_string(tick_b_[1]++);
  pub_q_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "corr_pub: topic=/corr/q payload=%s", msg.frame_id.c_str());
}

void CorrStopTwoGroupPublisher::on_b3()
{
  std_msgs::msg::Header msg;
  msg.frame_id = "B3_" + std::to_string(tick_b_[2]++);
  pub_q_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "corr_pub: topic=/corr/q payload=%s", msg.frame_id.c_str());
}

void CorrStopTwoGroupPublisher::on_b4()
{
  std_msgs::msg::Header msg;
  msg.frame_id = "B4_" + std::to_string(tick_b_[3]++);
  pub_q_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "corr_pub: topic=/corr/q payload=%s", msg.frame_id.c_str());
}

}  // namespace correspondence_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<correspondence_fixture::CorrStopTwoGroupPublisher>());
  rclcpp::shutdown();
  return 0;
}
