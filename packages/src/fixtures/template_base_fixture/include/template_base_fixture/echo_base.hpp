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


#ifndef TEMPLATE_BASE_FIXTURE__ECHO_BASE_HPP_
#define TEMPLATE_BASE_FIXTURE__ECHO_BASE_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace template_base_fixture
{

/// Every endpoint lives in this template base: a 250 ms timer that publishes
/// 1, 2, ... on "tb_beat", and a subscription on "tb_in" that publishes
/// convert(value) on "tb_out". The derived class picks the message type and
/// the conversion.
template<typename MsgT>
class EchoBase : public rclcpp::Node
{
public:
  explicit EchoBase(const std::string & name)
  : Node(name)
  {
    out_pub_ = this->template create_publisher<MsgT>("tb_out", 10);
    beat_pub_ = this->template create_publisher<MsgT>("tb_beat", 10);
    in_sub_ = this->template create_subscription<MsgT>(
      "tb_in", 10, std::bind(&EchoBase::on_in, this, std::placeholders::_1));
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(250), std::bind(&EchoBase<MsgT>::on_beat, this));
  }

protected:
  virtual int32_t convert(int32_t value) const = 0;

private:
  void on_in(const typename MsgT::ConstSharedPtr msg)
  {
    MsgT out;
    out.data = convert(msg->data);
    RCLCPP_INFO(this->get_logger(), "TB echo in %d out %d", msg->data, out.data);
    out_pub_->publish(out);
  }

  void on_beat()
  {
    MsgT beat;
    beat.data = ++beats_;
    beat_pub_->publish(beat);
  }

  typename rclcpp::Publisher<MsgT>::SharedPtr out_pub_;
  typename rclcpp::Publisher<MsgT>::SharedPtr beat_pub_;
  typename rclcpp::Subscription<MsgT>::SharedPtr in_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int32_t beats_ = 0;
};

/// Refused form (RCLLF-H015): kScale is a value template parameter.
template<typename MsgT, int kScale>
class ScaledBase : public rclcpp::Node
{
public:
  explicit ScaledBase(const std::string & name)
  : Node(name)
  {
    out_pub_ = this->template create_publisher<MsgT>("tb_scaled", 10);
    in_sub_ = this->template create_subscription<MsgT>(
      "tb_in", 10, std::bind(&ScaledBase::on_in, this, std::placeholders::_1));
  }

private:
  void on_in(const typename MsgT::ConstSharedPtr msg)
  {
    MsgT out;
    out.data = msg->data * kScale;
    out_pub_->publish(out);
  }

  typename rclcpp::Publisher<MsgT>::SharedPtr out_pub_;
  typename rclcpp::Subscription<MsgT>::SharedPtr in_sub_;
};

}  // namespace template_base_fixture

#endif  // TEMPLATE_BASE_FIXTURE__ECHO_BASE_HPP_
