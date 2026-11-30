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

#include "fanin_order_example/gg_relay.hpp"

#include <memory>
#include <string>

#include "fanin_order_example/gg_log.hpp"

namespace fanin_order_example
{

GgRelay::GgRelay(const rclcpp::NodeOptions & options)
: Node("gg_relay", options), seq_(0), log_(nullptr)
{
  pub_id_ = this->declare_parameter<std::string>("pub_id", "a");
  log_ = gg_open_jsonl(this->get_name());
  publisher_ = this->create_publisher<std_msgs::msg::String>("/cmd", 10);
  subscription_ = this->create_subscription<std_msgs::msg::String>(
    "/tick", 10, std::bind(&GgRelay::on_tick, this, std::placeholders::_1));
}

GgRelay::~GgRelay()
{
  if (log_ != nullptr) {
    std::fclose(log_);
  }
}

void GgRelay::on_tick(const std_msgs::msg::String::SharedPtr /*msg*/)
{
  auto message = std_msgs::msg::String();
  message.data = pub_id_ + ":" + std::to_string(seq_);
  const std::string line = "{\"pub\":\"" + pub_id_ + "\",\"seq\":" + std::to_string(seq_) +
    ",\"steady_ns\":" + std::to_string(gg_steady_ns()) + "}";
  RCLCPP_INFO(this->get_logger(), "gg_tx %s", line.c_str());
  if (log_ != nullptr) {
    std::fprintf(log_, "%s\n", line.c_str());
  }
  publisher_->publish(message);
  ++seq_;
}

}  // namespace fanin_order_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fanin_order_example::GgRelay>());
  rclcpp::shutdown();
  return 0;
}
