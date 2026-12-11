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

#ifndef CORRESPONDENCE_FIXTURE__CORR_LEGACY_ONE_GROUP_PUBLISHER_HPP_
#define CORRESPONDENCE_FIXTURE__CORR_LEGACY_ONE_GROUP_PUBLISHER_HPP_

#include <array>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace correspondence_fixture
{

/// One legacy /corr/a edge published by two 200 ms lambda timers of
/// one callback group. Both fire at every tag, so the group writes its stub
/// port twice per tag and the subscriber must take two messages per tag.
class CorrLegacyOneGroupPublisher : public rclcpp::Node
{
public:
  explicit CorrLegacyOneGroupPublisher(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_x(int timer);

  std::array<int, 2> tick_{};
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_a_;
  rclcpp::TimerBase::SharedPtr timer_x1_;
  rclcpp::TimerBase::SharedPtr timer_x2_;
};

}  // namespace correspondence_fixture

#endif  // CORRESPONDENCE_FIXTURE__CORR_LEGACY_ONE_GROUP_PUBLISHER_HPP_
