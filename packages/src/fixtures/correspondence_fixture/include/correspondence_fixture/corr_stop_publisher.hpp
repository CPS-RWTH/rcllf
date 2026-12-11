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

#ifndef CORRESPONDENCE_FIXTURE__CORR_STOP_PUBLISHER_HPP_
#define CORRESPONDENCE_FIXTURE__CORR_STOP_PUBLISHER_HPP_

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace correspondence_fixture
{

// Stop-tag fixture, corr_stop.launch.py:
// corr_stop_publisher -> /corr/a -> corr_subscriber_a.
// One /corr/a sample per 200 ms tick for ticks 1..5. Tick 5 publishes and then
// calls rclcpp::shutdown() in the same callback, so the LF stop is requested
// from the reaction that committed the last record and the stop tag lands on
// its tag. A federated publisher still sends that record at the stop tag, and
// its end-of-run count after the run.
class CorrStopPublisher : public rclcpp::Node
{
public:
  explicit CorrStopPublisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_tick();

  int tick_{1};
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_a_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace correspondence_fixture

#endif  // CORRESPONDENCE_FIXTURE__CORR_STOP_PUBLISHER_HPP_
