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

#ifndef CORRESPONDENCE_FIXTURE__CORR_LEGACY_TWO_GROUP_PUBLISHER_HPP_
#define CORRESPONDENCE_FIXTURE__CORR_LEGACY_TWO_GROUP_PUBLISHER_HPP_

#include <array>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace correspondence_fixture
{

/// One /corr/a edge published from two callback groups. Group a has
/// one 200 ms timer, group b three 500 ms lambda timers. A lambda timer is not
/// analyzed as a timer callback, so the edge is legacy and the node merges both
/// groups' writes in one reaction. At tag 0 every timer publishes, so the merge
/// sees more than one write at one tag.
class CorrLegacyTwoGroupPublisher : public rclcpp::Node
{
public:
  explicit CorrLegacyTwoGroupPublisher(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_a();
  void on_b(int timer);

  int tick_a_{0};
  std::array<int, 3> tick_b_{};
  rclcpp::CallbackGroup::SharedPtr group_a_;
  rclcpp::CallbackGroup::SharedPtr group_b_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_a_;
  rclcpp::TimerBase::SharedPtr timer_a_;
  rclcpp::TimerBase::SharedPtr timer_b1_;
  rclcpp::TimerBase::SharedPtr timer_b2_;
  rclcpp::TimerBase::SharedPtr timer_b3_;
};

}  // namespace correspondence_fixture

#endif  // CORRESPONDENCE_FIXTURE__CORR_LEGACY_TWO_GROUP_PUBLISHER_HPP_
