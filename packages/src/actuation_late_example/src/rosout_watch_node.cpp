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

#include "actuation_late_example/rosout_watch_node.hpp"

#include <functional>
#include <memory>
#include <string>

namespace actuation_late_example
{

RosoutWatchNode::RosoutWatchNode(const rclcpp::NodeOptions & options)
: Node("rosout_watch_node", options)
{
  subscription_ = this->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", rclcpp::QoS(1000),
    std::bind(&RosoutWatchNode::on_log, this, std::placeholders::_1));
}

void RosoutWatchNode::on_log(const rcl_interfaces::msg::Log::SharedPtr msg)
{
  // Its own lines come back on /rosout too; answering them would loop.
  if (msg->name == this->get_logger().get_name()) {
    return;
  }
  // The output-deadline diagnostics of the binding (rcllf actuation_late,
  // output deadline summary, or their JSON trace twins) mark the bug.
  const bool deadline = msg->msg.find("actuation_late") != std::string::npos ||
    msg->msg.find("output deadline summary") != std::string::npos ||
    msg->msg.find("output_deadline_summary") != std::string::npos;
  const bool tick = msg->msg.rfind("actuation tick=", 0) == 0;
  RCLCPP_INFO(
    this->get_logger(), "rosout_watch from=%s deadline_line=%d tick_line=%d",
    msg->name.c_str(), deadline ? 1 : 0, tick ? 1 : 0);
}

}  // namespace actuation_late_example

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<actuation_late_example::RosoutWatchNode>());
  rclcpp::shutdown();
  return 0;
}
