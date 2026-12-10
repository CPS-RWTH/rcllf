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

#include "external_send_example/external_goal_node.hpp"

#include <functional>
#include <memory>

namespace external_send_example
{

ExternalGoalNode::ExternalGoalNode(const rclcpp::NodeOptions & options)
: Node("external_goal", options)
{
  action_client_ = rclcpp_action::create_client<Analyze>(this, "analyze");
  subscription_ = this->create_subscription<std_msgs::msg::Int32>(
    "ext_goal", 10, std::bind(&ExternalGoalNode::goal_callback, this, std::placeholders::_1));
}

void ExternalGoalNode::goal_callback(const std_msgs::msg::Int32::SharedPtr msg)
{
  if (!action_client_->action_server_is_ready()) {
    RCLCPP_WARN(this->get_logger(), "Action server 'analyze' not ready, dropping %d", msg->data);
    return;
  }
  auto goal_msg = Analyze::Goal();
  goal_msg.num_samples = msg->data;
  goal_msg.analysis_type = "statistical";
  RCLCPP_INFO(this->get_logger(), "Sending goal: num_samples=%d", goal_msg.num_samples);

  auto options = rclcpp_action::Client<Analyze>::SendGoalOptions();
  options.result_callback =
    std::bind(&ExternalGoalNode::result_callback, this, std::placeholders::_1);
  action_client_->async_send_goal(goal_msg, options);
}

void ExternalGoalNode::result_callback(const GoalHandleAnalyze::WrappedResult & result)
{
  RCLCPP_INFO(
    this->get_logger(), "Goal result: code=%d, success=%s, %zu results",
    static_cast<int>(result.code), result.result->success ? "true" : "false",
    result.result->results.size());
}

}  // namespace external_send_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<external_send_example::ExternalGoalNode>());
  rclcpp::shutdown();
  return 0;
}
