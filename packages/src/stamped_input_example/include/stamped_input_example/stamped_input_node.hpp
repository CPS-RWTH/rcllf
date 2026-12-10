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

#ifndef STAMPED_INPUT_EXAMPLE__STAMPED_INPUT_NODE_HPP_
#define STAMPED_INPUT_EXAMPLE__STAMPED_INPUT_NODE_HPP_

#include <memory>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace stamped_input_example
{

/// Subscribes to /stamped_in, a topic no node of this launch publishes. Under
/// rcllf the topic is declared external with `anchor: stamp`, so
/// each message's reaction runs at the tag header.stamp + delay_ns (plus the
/// ingress reserve, rounded up to the grid), not at its arrival.
class StampedInputNode : public rclcpp::Node
{
public:
  explicit StampedInputNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_stamped_in(const geometry_msgs::msg::PointStamped::SharedPtr msg);

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr subscription_;
};

}  // namespace stamped_input_example

#endif  // STAMPED_INPUT_EXAMPLE__STAMPED_INPUT_NODE_HPP_
