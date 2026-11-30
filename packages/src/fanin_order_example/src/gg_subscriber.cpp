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

#include "fanin_order_example/gg_subscriber.hpp"

#include <memory>
#include <string>

#include "fanin_order_example/gg_log.hpp"

namespace fanin_order_example
{

GgSubscriber::GgSubscriber(const rclcpp::NodeOptions & options)
: Node("gg_subscriber", options), count_(0), log_(nullptr)
{
  log_ = gg_open_jsonl(this->get_name());
  subscription_ = this->create_subscription<std_msgs::msg::String>(
    "/cmd", 10, std::bind(&GgSubscriber::on_cmd, this, std::placeholders::_1));
}

GgSubscriber::~GgSubscriber()
{
  if (log_ != nullptr) {
    std::fclose(log_);
  }
}

void GgSubscriber::on_cmd(const std_msgs::msg::String::SharedPtr msg)
{
  const auto colon = msg->data.find(':');
  const std::string pub = msg->data.substr(0, colon);
  const std::string seq = colon == std::string::npos ? "-1" : msg->data.substr(colon + 1);
  const std::string line = "{\"i\":" + std::to_string(count_) + ",\"pub\":\"" + pub +
    "\",\"seq\":" + seq + ",\"steady_ns\":" + std::to_string(gg_steady_ns()) + "}";
  RCLCPP_INFO(this->get_logger(), "gg_rx %s", line.c_str());
  if (log_ != nullptr) {
    std::fprintf(log_, "%s\n", line.c_str());
  }
  ++count_;
}

}  // namespace fanin_order_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fanin_order_example::GgSubscriber>());
  rclcpp::shutdown();
  return 0;
}
