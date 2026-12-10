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
#include <cinttypes>
#include <cstdint>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"

using namespace std::chrono_literals;

namespace transient_local_fixture
{

/// Publishes 42 once, in its constructor, on the transient_local KeepLast(2)
/// topic "tl_latched", and 1, 2, ... every 100 ms on the volatile "tl_live".
class TlLatchPubDeep : public rclcpp::Node
{
public:
  explicit TlLatchPubDeep(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("tl_pub", options)
  {
    latched_pub_ = this->create_publisher<std_msgs::msg::Int64>(
      "tl_latched", rclcpp::QoS(2).reliable().transient_local());
    live_pub_ = this->create_publisher<std_msgs::msg::Int64>("tl_live", 10);
    std_msgs::msg::Int64 msg;
    msg.data = 42;
    latched_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "TL send latched 42");
    timer_ = this->create_wall_timer(100ms, std::bind(&TlLatchPubDeep::on_timer, this));
  }

private:
  void on_timer()
  {
    std_msgs::msg::Int64 msg;
    msg.data = ++ticks_;
    live_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "TL send live %" PRId64, msg.data);
  }

  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr latched_pub_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr live_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int64_t ticks_ = 0;
};

}  // namespace transient_local_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<transient_local_fixture::TlLatchPubDeep>());
  rclcpp::shutdown();
  return 0;
}
