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

#ifndef EXTERNAL_SEND_EXAMPLE__EXTERNAL_GOAL_NODE_HPP_
#define EXTERNAL_SEND_EXAMPLE__EXTERNAL_GOAL_NODE_HPP_

#include "custom_interfaces/action/analyze.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/int32.hpp"

namespace external_send_example
{

/// Sends an Analyze goal for every message on the external topic ext_goal
///: a subscription callback that sends an action goal.
class ExternalGoalNode : public rclcpp::Node
{
public:
  using Analyze = custom_interfaces::action::Analyze;
  using GoalHandleAnalyze = rclcpp_action::ClientGoalHandle<Analyze>;

  explicit ExternalGoalNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void goal_callback(const std_msgs::msg::Int32::SharedPtr msg);
  void result_callback(const GoalHandleAnalyze::WrappedResult & result);

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_;
  rclcpp_action::Client<Analyze>::SharedPtr action_client_;
};

}  // namespace external_send_example

#endif  // EXTERNAL_SEND_EXAMPLE__EXTERNAL_GOAL_NODE_HPP_
