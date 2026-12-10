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

#include "external_send_example/external_request_node.hpp"

#include <functional>
#include <memory>

namespace external_send_example
{

ExternalRequestNode::ExternalRequestNode(const rclcpp::NodeOptions & options)
: Node("external_request", options)
{
  client_ = this->create_client<custom_interfaces::srv::ProcessData>("process_data");
  subscription_ = this->create_subscription<std_msgs::msg::Float64>(
    "ext_request", 10,
    std::bind(&ExternalRequestNode::request_callback, this, std::placeholders::_1));
}

void ExternalRequestNode::request_callback(const std_msgs::msg::Float64::SharedPtr msg)
{
  if (!client_->service_is_ready()) {
    RCLCPP_WARN(this->get_logger(), "Service 'process_data' not ready, dropping %.1f", msg->data);
    return;
  }
  auto request = std::make_shared<custom_interfaces::srv::ProcessData::Request>();
  request->values = {msg->data, 1.0, 2.0};
  request->method = "sum";
  RCLCPP_INFO(this->get_logger(), "Sending request: sum of %.1f, 1.0, 2.0", msg->data);
  client_->async_send_request(
    request, [this](rclcpp::Client<custom_interfaces::srv::ProcessData>::SharedFuture future) {
      auto response = future.get();
      RCLCPP_INFO(
        this->get_logger(), "Result: %.2f, success=%s", response->result,
        response->success ? "true" : "false");
    });
}

}  // namespace external_send_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<external_send_example::ExternalRequestNode>());
  rclcpp::shutdown();
  return 0;
}
