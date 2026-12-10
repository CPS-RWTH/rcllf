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
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

namespace template_base_fixture
{

/// Publishes 1, 2, ... on "tb_in" every 100 ms.
class Feed : public rclcpp::Node
{
public:
  Feed()
  : Node("tb_feed")
  {
    pub_ = this->create_publisher<std_msgs::msg::Int32>("tb_in", 10);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&Feed::on_tick, this));
  }

private:
  void on_tick()
  {
    std_msgs::msg::Int32 msg;
    msg.data = ++count_;
    pub_->publish(msg);
  }

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int32_t count_ = 0;
};

}  // namespace template_base_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<template_base_fixture::Feed>());
  rclcpp::shutdown();
  return 0;
}
