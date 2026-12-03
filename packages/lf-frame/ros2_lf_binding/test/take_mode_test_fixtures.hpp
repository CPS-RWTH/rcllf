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

/// @file take_mode_test_fixtures.hpp
/// @brief Fixtures the test_take_mode*.cpp files share.

#ifndef TAKE_MODE_TEST_FIXTURES_HPP_
#define TAKE_MODE_TEST_FIXTURES_HPP_

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <iterator>
#include <chrono>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <new>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "../src/corr_runtime.hpp"
#include "../src/handle_table.hpp"
#include "../src/take_mode.hpp"
#ifdef ROS2_LF_TAKE_BY_TAG
#include "../src/tag_log.hpp"
#endif
#include "../src/thread_role.hpp"
#include "ros2_lf_binding/corr_table_api.h"
#include "ros2_lf_binding/ros2_lf_binding.h"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
#include "rosgraph_msgs/msg/clock.hpp"

using ros2_lf_binding::parse_take_mode;
using ros2_lf_binding::parse_take_timeout_ms;
using ros2_lf_binding::take_mode_env;
using ros2_lf_binding::take_stats_log_summary;
using ros2_lf_binding::take_stats_reset;
using ros2_lf_binding::take_stats_snapshot;
using ros2_lf_binding::take_timeout_ms_env;
using ros2_lf_binding::take_with_mode;
using ros2_lf_binding::TakeMode;

class TakeWithModeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    take_stats_reset();
    node_ = rclcpp::Node::make_shared("take_mode_test_node");
  }

  void TearDown() override {node_.reset();}

  // Create a matched pub/sub pair on `topic`; fail the test on match timeout.
  void make_matched_pair(const std::string & topic)
  {
    pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic, 10);
    sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      topic, 10, [](rosgraph_msgs::msg::Clock::SharedPtr) {});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
      if (pub_->get_subscription_count() > 0 && sub_->get_publisher_count() > 0) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    FAIL() << "pub/sub on " << topic << " did not match within 5s";
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_;
};

// ── Probe P17e: skip-mode debt ───────────────────────────────────────────────
//
// A skip-mode miss owes the edge one sample. Without the debt rule the late
// sample is delivered at the next trigger and every later trigger delivers
// the previous tag's sample (P17d permanent slip). These cases also build on
// the binding before the fix (no ROS2_LF_TAKE_DEBT), where they fail at run
// time with the slip; the debt counters they read only exist with the fix.

class TakeDebtTest : public TakeWithModeTest
{
protected:
  void make_pair(
    const std::string & topic, size_t depth, bool best_effort = false,
    const rclcpp::SubscriptionOptions & options = rclcpp::SubscriptionOptions())
  {
    auto qos = rclcpp::QoS(depth);
    if (best_effort) {
      qos.best_effort();
    } else {
      qos.reliable();
    }
    pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic, qos);
    sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      topic, qos, [](rosgraph_msgs::msg::Clock::SharedPtr) {}, options);
    topic_ = topic;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
      if (pub_->get_subscription_count() > 0 && sub_->get_publisher_count() > 0) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    FAIL() << "pub/sub on " << topic << " did not match within 5s";
  }

  void publish(std::initializer_list<int> ids) {send(pub_, ids);}

  void send(
    const rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr & pub,
    std::initializer_list<int> ids)
  {
    for (int id : ids) {
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = id;
      pub->publish(m);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  /// Publish `ids` with nanosec 1: a reader filtering on `clock.nanosec = 0`
  /// never sees them, and the holes they leave in the writer's publication
  /// numbers are by design, not a loss.
  void publish_filtered(std::initializer_list<int> ids)
  {
    for (int id : ids) {
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = id;
      m.clock.nanosec = 1;
      pub_->publish(m);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  /// Publish IDs `from` .. `to` (both included) in one burst, then let them land.
  void publish_range(int from, int to)
  {
    for (int id = from; id <= to; ++id) {
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = id;
      pub_->publish(m);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr second_publisher()
  {
    return node_->create_publisher<rosgraph_msgs::msg::Clock>(topic_, rclcpp::QoS(10).reliable());
  }

  /// Wait until `n` publishers are matched to the subscription and listed in the graph.
  void wait_publishers(size_t n)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while ((sub_->get_publisher_count() != n || node_->count_publishers(topic_) != n) &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(sub_->get_publisher_count(), n);
    ASSERT_EQ(node_->count_publishers(topic_), n);
  }

  /// One take of a trigger that still owes `remaining` writes. Returns the ID
  /// delivered or -1 on a miss, and adds the reported drops to reported_.
  int take(int remaining)
  {
    rclcpp::MessageInfo info;
    rosgraph_msgs::msg::Clock m;
#ifdef ROS2_LF_TAKE_DEBT
    uint64_t reported = 0;
    const bool taken = take_with_mode(
      *sub_, &m, info, TakeMode::Skip, timeout_ms_, topic_, remaining, &reported);
    reported_ += reported;
#else
    (void)remaining;
    const bool taken = take_with_mode(*sub_, &m, info, TakeMode::Skip, 100, topic_);
#endif
    return taken ? m.clock.sec : -1;
  }

  std::string topic_;
  uint64_t reported_ = 0;
  int64_t timeout_ms_ = 100;  // the take timeout of take(); a miss polls this long
};

#ifdef ROS2_LF_TAKE_BY_TAG
namespace tl = ros2_lf_binding::tag_log;
using Pub = rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr;
constexpr int kRid = 7;

inline tl::Gid gid_of(const Pub & p)
{
  tl::Gid g{};
  const rmw_gid_t & r = p->get_gid();
  std::copy_n(r.data, g.size(), g.begin());
  return g;
}

class DropByTagTest : public TakeDebtTest
{
protected:
  /// A write inside a reaction: recorded, then published.
  void write(const Pub & p, int id)
  {
    tl::on_publish(topic_, true, true, gid_of(p), ++seq_[p.get()]);
    send_one(p, id);
  }

  /// ros2_lf_claim_publish inside a reaction.
  void claim() {tl::on_claim(topic_);}

  /// A publish outside any reaction (a claimed sample, or an untagged one).
  void outside(const Pub & p, int id)
  {
    tl::on_publish(topic_, false, true, gid_of(p), ++seq_[p.get()]);
    send_one(p, id);
  }

  void send_one(const Pub & p, int id)
  {
    rosgraph_msgs::msg::Clock m;
    m.clock.sec = id;
    p->publish(m);
  }

  void settle() {std::this_thread::sleep_for(std::chrono::milliseconds(200));}

  void message_lost_schedule(const std::string & topic, int late_ms);

  /// One trigger of `k` writes: k invokes, the IDs they deliver in order.
  std::vector<int> trigger(int k, TakeMode mode = TakeMode::Skip, int64_t timeout_ms = 100)
  {
    std::vector<int> got;
    for (int i = k; i >= 1; --i) {
      auto tt = ros2_lf_binding::take_by_tag(kRid, *sub_, mode, timeout_ms, topic_, i);
      EXPECT_FALSE(tt.count_rule) << "the trigger fell back to the count rule";
      reported_ += tt.lost;
      for (const auto & s : tt.deliver) {
        rosgraph_msgs::msg::Clock m;
        EXPECT_TRUE(ros2_lf_binding::deserialize_taken(*sub_, s, &m));
        got.push_back(m.clock.sec);
      }
    }
    return got;
  }

  /// One trigger of `k` writes as reaction_dispatch.cpp runs it: take by tag,
  /// else the count rule (take_with_mode). `k` 0 is ros2_lf_invoke_sub, whose
  /// write count is unknown: one invoke.
  std::vector<int> dispatch(int k)
  {
    std::vector<int> got;
    for (int i = k; i >= std::min(k, 1); --i) {
      auto tt = ros2_lf_binding::take_by_tag(kRid, *sub_, TakeMode::Skip, timeout_ms_, topic_, i);
      if (tt.count_rule) {
        const int v = take(i);
        if (v >= 0) {
          got.push_back(v);
        }
        continue;
      }
      reported_ += tt.lost;
      for (const auto & s : tt.deliver) {
        rosgraph_msgs::msg::Clock m;
        EXPECT_TRUE(ros2_lf_binding::deserialize_taken(*sub_, s, &m));
        got.push_back(m.clock.sec);
      }
    }
    return got;
  }

  /// kKeep later writes of a writer with no samples, each its own trigger
  /// that is passed: every record older than them is forgotten.
  void forget_all()
  {
    tl::Gid other{};
    other.fill(0xEE);
    for (uint64_t i = 1; i <= tl::kKeep; ++i) {
      tl::on_publish(topic_, true, true, other, i);
      ros2_lf_binding::tag_pass(kRid, 1);
    }
  }

  std::map<const void *, uint64_t> seq_;
};

using Ids = std::vector<int>;
#endif  // ROS2_LF_TAKE_BY_TAG

#endif  // TAKE_MODE_TEST_FIXTURES_HPP_
