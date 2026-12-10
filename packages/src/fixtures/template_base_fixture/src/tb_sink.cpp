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


#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

namespace template_base_fixture
{

/// Logs every sample of "tb_out" and "tb_beat".
class Sink : public rclcpp::Node
{
public:
  Sink()
  : Node("tb_sink")
  {
    out_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      "tb_out", 10, std::bind(&Sink::on_out, this, std::placeholders::_1));
    beat_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      "tb_beat", 10, std::bind(&Sink::on_beat, this, std::placeholders::_1));
  }

private:
  void on_out(const std_msgs::msg::Int32::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "TB sink out %d", msg->data);
  }

  void on_beat(const std_msgs::msg::Int32::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "TB sink beat %d", msg->data);
  }

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr out_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr beat_sub_;
};

}  // namespace template_base_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<template_base_fixture::Sink>());
  rclcpp::shutdown();
  return 0;
}
