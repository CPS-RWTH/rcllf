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

#ifndef CORRESPONDENCE_FIXTURE__CORR_STOP_TWO_GROUP_PUBLISHER_HPP_
#define CORRESPONDENCE_FIXTURE__CORR_STOP_TWO_GROUP_PUBLISHER_HPP_

#include <array>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace correspondence_fixture
{

/// Group a has one 200 ms timer publishing /corr/a (an admitted
/// edge). Group a's reactor holds the edge flush, on_a and the close, so the
/// close sits at LF level 3. Group b has four 500 ms timers publishing /corr/q,
/// which nobody subscribes, so its reactor holds no close and on_b4 runs at
/// level 4, after the close. Every tick publishes, also at the stop tag.
class CorrStopTwoGroupPublisher : public rclcpp::Node
{
public:
  explicit CorrStopTwoGroupPublisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_a();
  void on_b1();
  void on_b2();
  void on_b3();
  void on_b4();

  int tick_a_{0};
  std::array<int, 4> tick_b_{};
  rclcpp::CallbackGroup::SharedPtr group_a_;
  rclcpp::CallbackGroup::SharedPtr group_b_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_a_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_q_;
  rclcpp::TimerBase::SharedPtr timer_a_;
  rclcpp::TimerBase::SharedPtr timer_b1_;
  rclcpp::TimerBase::SharedPtr timer_b2_;
  rclcpp::TimerBase::SharedPtr timer_b3_;
  rclcpp::TimerBase::SharedPtr timer_b4_;
};

}  // namespace correspondence_fixture

#endif  // CORRESPONDENCE_FIXTURE__CORR_STOP_TWO_GROUP_PUBLISHER_HPP_
