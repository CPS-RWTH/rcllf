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

/// @file publication_gate_test_fixture.hpp
/// @brief The CorrRuntime fixture the test_publication_gate*.cpp files share.
///        CorrRuntime::counter is defined once, in test_publication_gate.cpp.

#ifndef PUBLICATION_GATE_TEST_FIXTURE_HPP_
#define PUBLICATION_GATE_TEST_FIXTURE_HPP_

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "corr_runtime.hpp"
#include "handle_table.hpp"
#include "ingress.hpp"
#include "rcl/subscription.h"
#include "rid_table.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_lf_binding/publication_gate_api.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/type_description/type_description__struct.h"
#include "rclcpp/serialization.hpp"
#include "ros2_lf_binding/corr_table_api.h"
#include "ros2_lf_binding/node_registry.h"
#include "ros2_lf_binding/rid_table_api.h"
#include "ros2_lf_binding/ros2_lf_binding.h"
#include "std_msgs/msg/int32.hpp"
#include "thread_role.hpp"
#include "user_callback_gate.hpp"

namespace ros2_lf_binding
{
extern std::vector<HandleEntry> g_handle_table;
}

namespace rt = ros2_lf_binding::corr_rt;
using ros2_lf_binding::corr::Outcome;

constexpr int kPubRid = 0;
constexpr int kSubRid = 1;
// Group column of the RID entries: these tests bind no handles.
constexpr int kAnyGroup = ros2_lf_binding::kGroupUnknown;

/// Drain edge 0 from the wake `w` its arrive returned until none is left, each
/// drain at the tag the generated lf_schedule(drain, w) gives: the next
/// microstep for w = 0, else (t + w, 0). A zero-delay token is due one
/// microstep after its publication. The caller's tag
/// is restored; {-1, 0} is no LF program, so no override was set.
inline void drain_wakes(int64_t w, const std::string & topic)
{
  const auto start = ros2_lf_binding::lf_current_tag();
  auto tag = start;
  while (w >= 0) {
    tag = w == 0 ? std::make_pair(tag.first, tag.second + 1) : std::make_pair(tag.first + w, 0u);
    ros2_lf_binding::set_lf_tag_for_test(tag);
    w = ros2_lf_corr_drain(nullptr, 0, kSubRid, topic.c_str());
  }
  ros2_lf_binding::set_lf_tag_for_test(
    start == std::pair<int64_t, uint32_t>(-1, 0) ?
    std::nullopt : std::make_optional(start));
}

class CorrRuntime : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // T_e comes from the fixture's take_timeout_ms. The compose env sets
    // ROS2_LF_TAKE_TIMEOUT_MS=100, which overrides it and pushes the samples
    // of tests that sleep past their cutoff (LATE).
    unsetenv("ROS2_LF_TAKE_TIMEOUT_MS");
    unsetenv("ROS2_LF_TAKE_MODE");
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    ros2_lf_binding::IngressRole::instance().stop_and_join(false);
    rclcpp::shutdown();
  }

  // Join ingress before the fixture's subscription, sink and table go away.
  void TearDown() override
  {
    rt::reset_for_test();
    unsetenv("RCLLF_ADMITTED_READER_RELIABLE");
  }

  void SetUp() override
  {
    // The fixtures build their subscriptions by hand, outside a
    // construction scope, so startup would refuse the RELIABLE readers. The
    // escape hatch keeps the user's QoS; the tests clear it themselves.
    setenv("RCLLF_ADMITTED_READER_RELIABLE", "1", 1);
    rt::reset_for_test();
    ros2_lf_binding::clear_rid_entries_for_test();
    pub_node = std::make_shared<rclcpp::Node>("corr_pub_" + std::to_string(++counter));
    sub_node = std::make_shared<rclcpp::Node>("corr_sub_" + std::to_string(counter));
    // One topic per process, so concurrent runs in one domain never meet.
    topic = "/corr_test_" + std::to_string(getpid()) + "_" + std::to_string(counter);
    // The edge's subscription is the first the node creates on its topic.
    ros2_lf_binding::register_rid_entry({kSubRid, "Sub", "on_data", "sub", topic, 0, 0, kAnyGroup});
    pub = pub_node->create_publisher<std_msgs::msg::Int32>(topic, rclcpp::QoS(10));
    sub = sub_node->create_subscription<std_msgs::msg::Int32>(
      topic, rclcpp::QoS(10), [this](const std_msgs::msg::Int32 & m) {
        std::lock_guard<std::mutex> lk(mu);
        heard.push_back(m.data);
      });
    ros2_lf_binding::register_corr_edge(
      {0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0});
    ros2_lf_binding::g_handle_table.assign(2, ros2_lf_binding::HandleEntry{});
    auto & e = ros2_lf_binding::g_handle_table[kSubRid];
    e.kind = ros2_lf_binding::HandleKind::SUBSCRIPTION;
    e.subscription = sub;
    e.take_timeout_ms = 1000;
    e.node_class = "Sub";
    e.callback_name = "on_data";
  }

  rt::NodeResolver resolver()
  {
    return [this](const std::string & key) {
             return key == "Pub" ? pub_node->get_node_base_interface() :
                    sub_node->get_node_base_interface();
           };
  }

  /// Edge 0 on `t` whose publisher runs in another federate (the
  /// ingress side, no publishing RID here, d = 5 ms, peer named by node).
  ros2_lf_binding::CorrEdgeSpec cross_federate_spec(const std::string & t)
  {
    ros2_lf_binding::CorrEdgeSpec s{0, "Pub", {}, t, "Sub", kSubRid, t, 5000000};
    s.role = ros2_lf_binding::CorrEdgeRole::kIngress;
    s.peer_node = pub_node->get_fully_qualified_name();
    return s;
  }

  void publish(int v)
  {
    std_msgs::msg::Int32 m;
    m.data = v;
    pub->publish(m);
  }

  /// Emit + arrive + drain all, as the generated reactions do (d = 0).
  std::vector<int> dispatch_all()
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    const uint32_t n = ros2_lf_corr_emit(nullptr, 0);
    if (n > 0) {
      drain_wakes(ros2_lf_corr_arrive(nullptr, 0, n), topic);
    }
    std::lock_guard<std::mutex> lk(mu);
    return heard;
  }

  /// One writer publishes twice at one tag on a depth-1 edge while
  /// ingress takes nothing (preempted in the refsys runs, paused here), then
  /// both records are dispatched. Returns the reader depth DDS gave.
  size_t race_two_publishes_on_a_depth_one_edge()
  {
    rt::reset_for_test();
    topic += "_depth1";
    ros2_lf_binding::register_corr_edge({0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0});
    pub = pub_node->create_publisher<std_msgs::msg::Int32>(topic, rclcpp::QoS(1));
    {
      Ros2LfNodeConstructionScope scope("Sub");  // as the generated node factory does
      sub = sub_node->create_subscription<std_msgs::msg::Int32>(
        topic, rclcpp::QoS(1), [this](const std_msgs::msg::Int32 & m) {
          std::lock_guard<std::mutex> lk(mu);
          heard.push_back(m.data);
        });
    }
    ros2_lf_binding::g_handle_table[kSubRid].subscription = sub;
    if (rt::startup(resolver()).has_value()) {
      return 0;
    }
    if (!publisher_matched(pub)) {
      ADD_FAILURE() << "the publisher never matched the reader, so no publish could race";
      return 0;
    }
    auto & ingress = ros2_lf_binding::IngressRole::instance();
    ingress.pause_corr_takes_for_test(true);  // returns once no take loop is in flight
    {
      ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
      rt::OriginScope o(nullptr, kPubRid);
      publish(1);
      publish(2);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));  // both reach the reader
    ingress.pause_corr_takes_for_test(false);
    dispatch_all();
    return sub->get_actual_qos().depth();
  }

  /// One publish of `v` while ingress takes nothing, as a starved
  /// ingress thread on one loaded CPU, then the dispatch. With `self` one node
  /// publishes and subscribes (a local self edge). T is 1 ms and the dispatch
  /// runs 50 ms after the publish, so past the cutoff tag + d + T.
  void dispatch_while_ingress_is_starved(bool self, int v)
  {
    publish_while_ingress_is_starved(self, v);
    if (::testing::Test::HasFatalFailure()) {
      return;
    }
    dispatch_all();
    ros2_lf_binding::IngressRole::instance().pause_corr_takes_for_test(false);
  }

  /// The publish of dispatch_while_ingress_is_starved, ingress left paused.
  /// `older` samples of a second writer reach the reader (depth `depth`) first.
  void publish_while_ingress_is_starved(bool self, int v, int older = 0, size_t depth = 10)
  {
    rt::reset_for_test();
    topic += self ? "_self" : "_other";
    ros2_lf_binding::register_corr_edge(
      {0, self ? "Sub" : "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0});
    pub = (self ? sub_node : pub_node)->create_publisher<std_msgs::msg::Int32>(
      topic, rclcpp::QoS(depth));
    {
      Ros2LfNodeConstructionScope scope("Sub");  // as the generated node factory does
      sub = sub_node->create_subscription<std_msgs::msg::Int32>(
        topic, rclcpp::QoS(depth), [this](const std_msgs::msg::Int32 & m) {
          std::lock_guard<std::mutex> lk(mu);
          heard.push_back(m.data);
        });
    }
    ros2_lf_binding::g_handle_table[kSubRid].subscription = sub;
    ros2_lf_binding::g_handle_table[kSubRid].take_timeout_ms = 1;
    ASSERT_FALSE(rt::startup(resolver()).has_value());
    ASSERT_TRUE(publisher_matched(pub)) << "no publish could reach the reader";
    auto & ingress = ros2_lf_binding::IngressRole::instance();
    ingress.pause_corr_takes_for_test(true);  // returns once no take loop is in flight
    if (older > 0) {
      // A second writer, kept alive, and every older sample acknowledged
      // before the self sample, so none can arrive after it.
      extra = pub_node->create_publisher<std_msgs::msg::Int32>(topic, rclcpp::QoS(depth));
      ASSERT_TRUE(publisher_matched(extra)) << "the older samples could not reach the reader";
      std_msgs::msg::Int32 m;
      for (int i = 0; i < older; ++i) {
        m.data = 1000 + i;
        extra->publish(m);
      }
      ASSERT_TRUE(extra->wait_for_all_acked(std::chrono::seconds(5))) <<
        "the older samples did not reach the reader";
    }
    {
      ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
      rt::OriginScope o(nullptr, kPubRid);
      publish(v);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  /// Waits up to 5 s for DDS to match the publisher to a reader, so a
  /// publish right after cannot be dropped for want of a reader.
  static bool publisher_matched(const rclcpp::PublisherBase::SharedPtr & p)
  {
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (p->get_subscription_count() < 1) {
      if (std::chrono::steady_clock::now() > until) {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
  }

  /// An admitted edge whose reader really runs with `reader_qos`
  /// (a scenario overlay or a ROS parameter chose it) while the analysis saw
  /// `analyzed`. Returns the startup stderr and whether startup passed.
  std::pair<std::string, bool> start_with_reader_reliability(
    const std::string & suffix, const std::string & analyzed, const rclcpp::QoS & reader_qos,
    int analyzed_depth = -1)
  {
    rt::reset_for_test();
    const std::string t = topic + suffix;
    auto p = pub_node->create_publisher<std_msgs::msg::Int32>(t, rclcpp::QoS(10));
    auto s = sub_node->create_subscription<std_msgs::msg::Int32>(
      t, reader_qos, [](const std_msgs::msg::Int32 &) {});
    ros2_lf_binding::CorrEdgeSpec spec{0, "Pub", {kPubRid}, t, "Sub", kSubRid, t, 0};
    spec.sub_reliability = analyzed;
    spec.sub_depth = analyzed_depth;
    ros2_lf_binding::register_corr_edge(spec);
    ::testing::internal::CaptureStderr();
    const bool ok = !rt::startup(resolver()).has_value();
    return {::testing::internal::GetCapturedStderr(), ok};
  }

  static int counter;
  rclcpp::Node::SharedPtr pub_node, sub_node;
  std::string topic;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr extra;  ///< older samples
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub;
  std::mutex mu;
  std::vector<int> heard;
};

#endif  // PUBLICATION_GATE_TEST_FIXTURE_HPP_
