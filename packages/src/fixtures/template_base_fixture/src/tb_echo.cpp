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


#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "template_base_fixture/echo_base.hpp"

namespace template_base_fixture
{

/// Takes every endpoint from EchoBase<Int32>; only the conversion is its own.
class Echo : public EchoBase<std_msgs::msg::Int32>
{
public:
  Echo()
  : EchoBase("tb_echo") {}

protected:
  int32_t convert(int32_t value) const override {return value * 10;}
};

}  // namespace template_base_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<template_base_fixture::Echo>());
  rclcpp::shutdown();
  return 0;
}
