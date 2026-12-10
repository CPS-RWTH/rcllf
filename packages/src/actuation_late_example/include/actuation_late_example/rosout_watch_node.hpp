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

#ifndef ACTUATION_LATE_EXAMPLE__ROSOUT_WATCH_NODE_HPP_
#define ACTUATION_LATE_EXAMPLE__ROSOUT_WATCH_NODE_HPP_

#include "rcl_interfaces/msg/log.hpp"
#include "rclcpp/rclcpp.hpp"

namespace actuation_late_example
{

/// A reaction subscribed to /rosout. If the binding's
/// actuation_late diagnostics were published on /rosout, this reaction would
/// run more often with the bound on than with it off.
class RosoutWatchNode : public rclcpp::Node
{
public:
  explicit RosoutWatchNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_log(const rcl_interfaces::msg::Log::SharedPtr msg);

  rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr subscription_;
};

}  // namespace actuation_late_example

#endif  // ACTUATION_LATE_EXAMPLE__ROSOUT_WATCH_NODE_HPP_
