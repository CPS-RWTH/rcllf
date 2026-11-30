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

#include "fanin_order_example/gg_publisher.hpp"

#include <chrono>
#include <cinttypes>
#include <memory>
#include <string>
#include <thread>

#include "fanin_order_example/gg_log.hpp"

using namespace std::chrono_literals;

namespace fanin_order_example
{

GgPublisher::GgPublisher(const rclcpp::NodeOptions & options)
: Node("gg_publisher", options), seq_(0), log_(nullptr)
{
  pub_id_ = this->declare_parameter<std::string>("pub_id", "a");
  // Staggers the instances' first tick (README, Start skew). The default is this
  // node's entry in GG_START_DELAY_MS, else 0.
  const int64_t start_delay_ms = this->declare_parameter<int64_t>(
    "start_delay_ms", gg_start_delay_ms_from_env(this->get_name()));
  RCLCPP_INFO(this->get_logger(), "gg_start_delay_ms %" PRId64, start_delay_ms);
  if (start_delay_ms > 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(start_delay_ms));
  }
  log_ = gg_open_jsonl(this->get_name());
  publisher_ = this->create_publisher<std_msgs::msg::String>("/cmd", 10);
  timer_ = this->create_wall_timer(20ms, std::bind(&GgPublisher::on_timer, this));
}

GgPublisher::~GgPublisher()
{
  if (log_ != nullptr) {
    std::fclose(log_);
  }
}

void GgPublisher::on_timer()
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
  rclcpp::spin(std::make_shared<fanin_order_example::GgPublisher>());
  rclcpp::shutdown();
  return 0;
}
