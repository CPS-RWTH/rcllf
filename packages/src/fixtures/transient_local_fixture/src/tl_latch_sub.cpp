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

#include <cinttypes>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"

namespace transient_local_fixture
{

/// Logs every sample of the transient_local "tl_latched" and the volatile "tl_live".
class TlLatchSub : public rclcpp::Node
{
public:
  explicit TlLatchSub(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("tl_sub", options)
  {
    latched_sub_ = this->create_subscription<std_msgs::msg::Int64>(
      "tl_latched", rclcpp::QoS(10).reliable().transient_local(),
      std::bind(&TlLatchSub::on_latched, this, std::placeholders::_1));
    live_sub_ = this->create_subscription<std_msgs::msg::Int64>(
      "tl_live", 10, std::bind(&TlLatchSub::on_live, this, std::placeholders::_1));
  }

private:
  void on_latched(const std_msgs::msg::Int64::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "TL got latched %" PRId64, msg->data);
  }

  void on_live(const std_msgs::msg::Int64::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "TL got live %" PRId64, msg->data);
  }

  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr latched_sub_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr live_sub_;
};

}  // namespace transient_local_fixture

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<transient_local_fixture::TlLatchSub>());
  rclcpp::shutdown();
  return 0;
}
