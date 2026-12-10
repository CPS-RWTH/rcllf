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

#ifndef EXTERNAL_SEND_EXAMPLE__EXTERNAL_REQUEST_NODE_HPP_
#define EXTERNAL_SEND_EXAMPLE__EXTERNAL_REQUEST_NODE_HPP_

#include "custom_interfaces/srv/process_data.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace external_send_example
{

/// Sends a ProcessData request for every message on the external topic
/// ext_request: a subscription callback that sends a request.
class ExternalRequestNode : public rclcpp::Node
{
public:
  explicit ExternalRequestNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void request_callback(const std_msgs::msg::Float64::SharedPtr msg);

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscription_;
  rclcpp::Client<custom_interfaces::srv::ProcessData>::SharedPtr client_;
};

}  // namespace external_send_example

#endif  // EXTERNAL_SEND_EXAMPLE__EXTERNAL_REQUEST_NODE_HPP_
