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

#include "fanin_order_example/gg_tick.hpp"

#include <chrono>
#include <memory>
#include <string>

using namespace std::chrono_literals;

namespace fanin_order_example
{

GgTick::GgTick(const rclcpp::NodeOptions & options)
: Node("gg_tick", options), seq_(0)
{
  publisher_ = this->create_publisher<std_msgs::msg::String>("/tick", 10);
  timer_ = this->create_wall_timer(20ms, std::bind(&GgTick::on_timer, this));
}

void GgTick::on_timer()
{
  auto message = std_msgs::msg::String();
  message.data = "tick:" + std::to_string(seq_);
  publisher_->publish(message);
  ++seq_;
}

}  // namespace fanin_order_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fanin_order_example::GgTick>());
  rclcpp::shutdown();
  return 0;
}
