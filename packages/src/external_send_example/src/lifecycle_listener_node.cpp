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

// A lifecycle node with a subscription on an external topic. The subscription
// exists only between configure and cleanup, so under rcllf its reaction is
// bound late, on the first transition that creates it.

#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/string.hpp"

namespace external_send_example
{

class LifecycleListenerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LifecycleListenerNode(const rclcpp::NodeOptions & options)
  : rclcpp_lifecycle::LifecycleNode("lifecycle_listener", options)
  {
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    subscription_ = this->create_subscription<std_msgs::msg::String>(
      "lifecycle_input", 10,
      std::bind(&LifecycleListenerNode::input_callback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Configured: subscribed to 'lifecycle_input'");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    subscription_.reset();
    RCLCPP_INFO(this->get_logger(), "Cleaned up: subscription dropped");
    return CallbackReturn::SUCCESS;
  }

private:
  void input_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "Received: '%s'", msg->data.c_str());
  }

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

}  // namespace external_send_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  // No transition here: 'ros2 lifecycle set' drives the node.
  auto node = std::make_shared<external_send_example::LifecycleListenerNode>(
    rclcpp::NodeOptions());
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
