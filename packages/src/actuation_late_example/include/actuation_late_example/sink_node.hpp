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

#ifndef ACTUATION_LATE_EXAMPLE__SINK_NODE_HPP_
#define ACTUATION_LATE_EXAMPLE__SINK_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"

namespace actuation_late_example
{

/// The actuator: logs every /actuation value it receives.
class SinkNode : public rclcpp::Node
{
public:
  explicit SinkNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_actuation(const std_msgs::msg::Int64::SharedPtr msg);

  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr subscription_;
};

}  // namespace actuation_late_example

#endif  // ACTUATION_LATE_EXAMPLE__SINK_NODE_HPP_
