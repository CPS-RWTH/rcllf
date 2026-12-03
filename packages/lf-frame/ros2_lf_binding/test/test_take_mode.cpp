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

/// @file test_take_mode.cpp
/// @brief Tests for take-mode parsing, the optional env accessors, and
///        skip/block take behavior.

#include <gtest/gtest.h>
#include <unistd.h>

#include <sys/wait.h>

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
#include "take_mode_test_fixtures.hpp"

// ── Address reuse on demand ─────────────────────────────────────
//
// glibc hands a freed subscription's address to a later allocation only by
// chance (the block is too large for its per-thread cache), which is how a
// full-suite run once gave a new subscription an old one's address. This
// replacement operator new/delete makes that reuse deterministic: it records
// the blocks the test thread allocates while `g_reuse.record` is set, keeps
// the block named by `g_reuse.watch` instead of freeing it, and returns the
// kept block to the next allocation of the same size on the test thread
// while `g_reuse.hand_back` is set.
namespace
{
struct ReuseHook
{
  static constexpr size_t kMax = 4096;
  void * ptr[kMax];
  size_t size[kMax];
  size_t count = 0;
  std::atomic<void *> watch{nullptr};
  std::atomic<void *> kept{nullptr};
  size_t kept_size = 0;
};
ReuseHook g_reuse;
thread_local bool t_record = false;
thread_local bool t_hand_back = false;
}  // namespace

void * operator new(size_t n)
{
  if (t_hand_back && n == g_reuse.kept_size) {
    if (void * p = g_reuse.kept.exchange(nullptr)) {
      return p;
    }
  }
  void * p = std::malloc(n > 0 ? n : 1);
  if (p == nullptr) {
    throw std::bad_alloc();
  }
  if (t_record && g_reuse.count < ReuseHook::kMax) {
    g_reuse.ptr[g_reuse.count] = p;
    g_reuse.size[g_reuse.count] = n;
    ++g_reuse.count;
  }
  return p;
}

void operator delete(void * p) noexcept
{
  void * expected = p;
  if (p != nullptr && g_reuse.watch.compare_exchange_strong(expected, nullptr)) {
    g_reuse.kept.store(p);
    return;
  }
  std::free(p);
}

void operator delete(void * p, size_t) noexcept {operator delete(p);}

// ── Pure parser tests ────────────────────────────────────────────────────────

TEST(TakeModeParse, DefaultsToSkip)
{
  EXPECT_EQ(parse_take_mode(nullptr), TakeMode::Skip);
  EXPECT_EQ(parse_take_mode(""), TakeMode::Skip);
  EXPECT_EQ(parse_take_mode("skip"), TakeMode::Skip);
}

TEST(TakeModeParse, Block)
{
  EXPECT_EQ(parse_take_mode("block"), TakeMode::Block);
}

TEST(TakeModeParse, UnknownFallsBackToSkip)
{
  EXPECT_EQ(parse_take_mode("bogus"), TakeMode::Skip);
  EXPECT_EQ(parse_take_mode("BLOCK"), TakeMode::Skip);
}

TEST(TakeTimeoutParse, DefaultsTo100)
{
  EXPECT_EQ(parse_take_timeout_ms(nullptr), 100);
  EXPECT_EQ(parse_take_timeout_ms(""), 100);
}

TEST(TakeTimeoutParse, ParsesValue)
{
  EXPECT_EQ(parse_take_timeout_ms("0"), 0);
  EXPECT_EQ(parse_take_timeout_ms("250"), 250);
}

TEST(TakeTimeoutParse, RejectsGarbageAndNegative)
{
  EXPECT_EQ(parse_take_timeout_ms("abc"), 100);
  EXPECT_EQ(parse_take_timeout_ms("50x"), 100);
  EXPECT_EQ(parse_take_timeout_ms("-5"), 100);
}

// ── Optional env accessors ───────────────────────────────────────────────────
//
// The accessors must be re-readable across gtest cases (they are not
// permanently cached, unlike the old function-local `static const`), and must
// distinguish "unset" from "set to the built-in default value".

class TakeModeEnvTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // The dev container sets both vars (docker-compose.yml x-common-env), so
    // every case starts from a known state rather than assuming they are unset.
    unsetenv("ROS2_LF_TAKE_MODE");
    unsetenv("ROS2_LF_TAKE_TIMEOUT_MS");
    unsetenv("ROS2_LF_MAXWAIT_MS");
  }

  void TearDown() override
  {
    unsetenv("ROS2_LF_TAKE_MODE");
    unsetenv("ROS2_LF_TAKE_TIMEOUT_MS");
    unsetenv("ROS2_LF_MAXWAIT_MS");
  }
};

TEST_F(TakeModeEnvTest, UnsetIsNullopt)
{
  EXPECT_FALSE(take_mode_env().has_value());
  EXPECT_FALSE(take_timeout_ms_env().has_value());
}

TEST_F(TakeModeEnvTest, EmptyIsNullopt)
{
  setenv("ROS2_LF_TAKE_MODE", "", 1);
  setenv("ROS2_LF_TAKE_TIMEOUT_MS", "", 1);
  EXPECT_FALSE(take_mode_env().has_value());
  EXPECT_FALSE(take_timeout_ms_env().has_value());
}

TEST_F(TakeModeEnvTest, SetToDefaultValueIsStillEngaged)
{
  // "skip"/100 are the built-in defaults; an explicitly-set var must still be
  // reported as set, or a per-key override could never force the default.
  setenv("ROS2_LF_TAKE_MODE", "skip", 1);
  setenv("ROS2_LF_TAKE_TIMEOUT_MS", "100", 1);
  const auto mode = take_mode_env();
  ASSERT_TRUE(mode.has_value());
  EXPECT_EQ(*mode, TakeMode::Skip);
  const auto timeout = take_timeout_ms_env();
  ASSERT_TRUE(timeout.has_value());
  EXPECT_EQ(*timeout, 100);
}

TEST_F(TakeModeEnvTest, RereadableWithinAndAcrossCases)
{
  setenv("ROS2_LF_TAKE_MODE", "block", 1);
  ASSERT_TRUE(take_mode_env().has_value());
  EXPECT_EQ(*take_mode_env(), TakeMode::Block);

  setenv("ROS2_LF_TAKE_MODE", "skip", 1);
  ASSERT_TRUE(take_mode_env().has_value());
  EXPECT_EQ(*take_mode_env(), TakeMode::Skip);

  unsetenv("ROS2_LF_TAKE_MODE");
  EXPECT_FALSE(take_mode_env().has_value());
}

TEST_F(TakeModeEnvTest, KeysAreIndependent)
{
  // Setting only the mode must leave the timeout accessor disengaged, so the
  // per-subscription timeout survives (design §2.2 per-key semantics).
  setenv("ROS2_LF_TAKE_MODE", "block", 1);
  EXPECT_TRUE(take_mode_env().has_value());
  EXPECT_FALSE(take_timeout_ms_env().has_value());

  unsetenv("ROS2_LF_TAKE_MODE");
  setenv("ROS2_LF_TAKE_TIMEOUT_MS", "250", 1);
  EXPECT_FALSE(take_mode_env().has_value());
  ASSERT_TRUE(take_timeout_ms_env().has_value());
  EXPECT_EQ(*take_timeout_ms_env(), 250);
}

TEST_F(TakeModeEnvTest, GarbageFallsBackToDefaultButStaysEngaged)
{
  setenv("ROS2_LF_TAKE_MODE", "bogus", 1);
  setenv("ROS2_LF_TAKE_TIMEOUT_MS", "abc", 1);
  const auto mode = take_mode_env();
  ASSERT_TRUE(mode.has_value());
  EXPECT_EQ(*mode, TakeMode::Skip);
  const auto timeout = take_timeout_ms_env();
  ASSERT_TRUE(timeout.has_value());
  EXPECT_EQ(*timeout, 100);
}

// ROS2_LF_MAXWAIT_MS is the variable, ROS2_LF_TAKE_TIMEOUT_MS its
// alias; two that disagree are refused (nullopt: the resolved value stands).
TEST_F(TakeModeEnvTest, MaxwaitVarIsRead)
{
  setenv("ROS2_LF_MAXWAIT_MS", "250", 1);
  const auto timeout = take_timeout_ms_env();
  ASSERT_TRUE(timeout.has_value()) << "ROS2_LF_MAXWAIT_MS=250 was not read";
  EXPECT_EQ(*timeout, 250);
}

TEST_F(TakeModeEnvTest, TakeTimeoutVarStaysAnAlias)
{
  setenv("ROS2_LF_TAKE_TIMEOUT_MS", "250", 1);
  const auto timeout = take_timeout_ms_env();
  ASSERT_TRUE(timeout.has_value());
  EXPECT_EQ(*timeout, 250);
}

TEST_F(TakeModeEnvTest, MaxwaitAndAliasWithTheSameValueAreRead)
{
  setenv("ROS2_LF_MAXWAIT_MS", "40", 1);
  setenv("ROS2_LF_TAKE_TIMEOUT_MS", "40", 1);
  const auto timeout = take_timeout_ms_env();
  ASSERT_TRUE(timeout.has_value());
  EXPECT_EQ(*timeout, 40);
}

TEST_F(TakeModeEnvTest, MaxwaitAndAliasThatDisagreeAreRefused)
{
  setenv("ROS2_LF_MAXWAIT_MS", "200", 1);
  setenv("ROS2_LF_TAKE_TIMEOUT_MS", "100", 1);
  const auto timeout = take_timeout_ms_env();
  EXPECT_FALSE(timeout.has_value())
    << "ROS2_LF_MAXWAIT_MS=200 and ROS2_LF_TAKE_TIMEOUT_MS=100 gave " << timeout.value_or(-1);
  // An empty variable counts as unset, so the other one alone applies.
  setenv("ROS2_LF_MAXWAIT_MS", "", 1);
  ASSERT_TRUE(take_timeout_ms_env().has_value());
  EXPECT_EQ(*take_timeout_ms_env(), 100);
}

TEST_F(TakeModeEnvTest, GarbageMaxwaitFallsBackToDefaultButStaysEngaged)
{
  setenv("ROS2_LF_MAXWAIT_MS", "abc", 1);
  const auto timeout = take_timeout_ms_env();
  ASSERT_TRUE(timeout.has_value());
  EXPECT_EQ(*timeout, 100);
}

// ── Behavioral tests with a real pub/sub pair ────────────────────────────────

TEST_F(TakeWithModeTest, SkipModeMissCountsSkip)
{
  make_matched_pair("/take_mode_test/skip_miss");
  rclcpp::MessageInfo info;
  auto msg = sub_->create_message();
  const bool taken = take_with_mode(
    *sub_, msg.get(), info, TakeMode::Skip, 100, "/take_mode_test/skip_miss");
  EXPECT_FALSE(taken);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 1u);
  EXPECT_EQ(snap.first_try, 0u);
  EXPECT_EQ(snap.topics.at("/take_mode_test/skip_miss").skipped, 1u);
}

TEST_F(TakeWithModeTest, FirstTrySuccessAfterDelivery)
{
  make_matched_pair("/take_mode_test/first_try");
  pub_->publish(rosgraph_msgs::msg::Clock());
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  rclcpp::MessageInfo info;
  auto msg = sub_->create_message();
  const bool taken = take_with_mode(
    *sub_, msg.get(), info, TakeMode::Skip, 100, "/take_mode_test/first_try");
  EXPECT_TRUE(taken);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.first_try, 1u);
  EXPECT_EQ(snap.skipped, 0u);
}

TEST_F(TakeWithModeTest, BlockModeTimesOutWhenNothingArrives)
{
  make_matched_pair("/take_mode_test/block_timeout");
  rclcpp::MessageInfo info;
  auto msg = sub_->create_message();
  const auto start = std::chrono::steady_clock::now();
  const bool taken = take_with_mode(
    *sub_, msg.get(), info, TakeMode::Block, 50, "/take_mode_test/block_timeout");
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - start);
  EXPECT_FALSE(taken);
  EXPECT_GE(elapsed.count(), 50);
  EXPECT_LT(elapsed.count(), 5000);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.timeouts, 1u);
  EXPECT_EQ(snap.topics.at("/take_mode_test/block_timeout").timeouts, 1u);
}

TEST_F(TakeWithModeTest, BlockModeCatchesLatePublish)
{
  make_matched_pair("/take_mode_test/block_late");
  std::thread publisher([this]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      pub_->publish(rosgraph_msgs::msg::Clock());
    });
  rclcpp::MessageInfo info;
  auto msg = sub_->create_message();
  const bool taken = take_with_mode(
    *sub_, msg.get(), info, TakeMode::Block, 2000, "/take_mode_test/block_late");
  publisher.join();
  EXPECT_TRUE(taken);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.waited, 1u);
  EXPECT_GT(snap.wait_total_ns, 0u);
  EXPECT_EQ(snap.topics.at("/take_mode_test/block_late").waited, 1u);
}

// ── Fast mode: a sample not in the reader yet is on its way ────
//
// Under `-f true` a federate runs its tag as soon as the RTI grants it, so a
// cross-federate DDS sample can arrive after its trigger (in one recorded
// wall-clock pilot run, camera tick 78 was one plant state old).
// The count rule then waits for the trigger's sample instead of declaring the
// P17e miss. Real time waits the same way (the tests under
// "Count link in real time" below); an unknown count never waits.

TEST_F(TakeDebtTest, FastModeWaitsForTheTriggersSample)
{
  make_pair("/take_mode_test/fast_wait", 10);
  ros2_lf_binding::set_lf_fast_for_test(true);
  std::thread late([this] {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = 7;
      pub_->publish(m);
    });
  const int got = take(1);
  late.join();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(got, 7)
    << "fast mode: the trigger's sample arrived 30 ms after the tag and the take skipped the "
    "reaction (P17e miss) instead of waiting for it";
  EXPECT_EQ(snap.skipped, 0u);
  EXPECT_EQ(snap.waited, 1u);
  EXPECT_GT(snap.wait_total_ns, 0u);
  EXPECT_EQ(reported_, 0u);
  // The next trigger delivers its own sample: nothing is one tag late.
  publish({8});
  EXPECT_EQ(take(1), 8);
  EXPECT_EQ(take_stats_snapshot().late_dropped, 0u);
}

TEST_F(TakeDebtTest, FastModeMissAfterTheTimeoutStillOwesTheSample)
{
  make_pair("/take_mode_test/fast_timeout", 10);
  ros2_lf_binding::set_lf_fast_for_test(true);
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(take(1), -1) << "nothing was published, yet a sample was delivered";
  const auto waited_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
    .count();
  EXPECT_GE(waited_ms, 100) << "fast mode: the miss was declared before the take timeout";
  // The owed sample comes late, with the next trigger's own: the debt rule
  // drops the late one as before.
  publish({1, 2});
  EXPECT_EQ(take(1), 2);
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 1u);
  EXPECT_EQ(snap.late_dropped, 1u);
  EXPECT_EQ(reported_, 1u);
}

TEST_F(TakeDebtTest, FastModeUnknownWriteCountDoesNotWait)
{
  make_pair("/take_mode_test/fast_unknown", 10);
  ros2_lf_binding::set_lf_fast_for_test(true);
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(take(0), -1);
  const auto waited_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
    .count();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_LT(waited_ms, 50) << "a stub trigger owes nothing and must not wait";
  EXPECT_EQ(take_stats_snapshot().skipped, 1u);
}

// After a miss, the late owed sample is in the reader
// and the trigger's own arrives 20 ms later. Fast mode must poll for the
// second before it delivers the lone one, then drop the late one.
TEST_F(TakeDebtTest, FastModeDebtPollsForTheOnTimeSample)
{
  make_pair("/take_mode_test/fast_debt_poll", 10);
  ros2_lf_binding::set_lf_fast_for_test(true);
  EXPECT_EQ(take(1), -1);
  rosgraph_msgs::msg::Clock late;
  late.clock.sec = 1;
  pub_->publish(late);
  std::thread on_time([this] {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = 2;
      pub_->publish(m);
    });
  const int got = take(1);
  on_time.join();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_EQ(got, 2)
    << "fast mode delivered the late owed sample alone while the trigger's own was 20 ms away";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.late_dropped, 1u);
  EXPECT_EQ(reported_, 1u);
  EXPECT_EQ(snap.poll_timeouts, 1u) << "only the miss ran to the timeout";
}

// Each fast-mode poll that runs to the take timeout is counted per
// topic with its time. A lone sample whose partner never comes is delivered
// after one timeout, and the next lone sample of the same debt does not wait.
TEST_F(TakeDebtTest, FastModePollTimeoutsAreCountedPerTopic)
{
  make_pair("/take_mode_test/fast_poll_timeouts", 10);
  ros2_lf_binding::set_lf_fast_for_test(true);
  EXPECT_EQ(take(1), -1);
  publish({5});
  EXPECT_EQ(take(1), 5) << "a lone sample must still be delivered after the poll";
  publish({6});
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(take(1), 6);
  const auto third_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0).count();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_LT(third_ms, 50) << "the lone poll ran again for the same debt";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.poll_timeouts, 2u);
  EXPECT_GE(snap.poll_timeout_ns, 200'000'000u);
  const auto & ts = snap.topics.at("/take_mode_test/fast_poll_timeouts");
  EXPECT_EQ(ts.poll_timeouts, 2u);
  EXPECT_EQ(ts.poll_timeout_ns, snap.poll_timeout_ns);
}

TEST_F(TakeDebtTest, MissThenCatchUpDropsTheLateSample)
{
  make_pair("/take_debt_test/catch_up", 10);
  publish({0});
  EXPECT_EQ(take(1), 0);
  EXPECT_EQ(take(1), -1) << "tag 1: the payload is late, the take must miss";
  publish({1, 2});  // 1 arrives late, 2 on time for tag 2
  EXPECT_EQ(take(1), 2) << "tag 2 delivered the late ID 1: permanent slip (P17d)";
  publish({3});
  EXPECT_EQ(take(1), 3) << "tag 3 delivered a stale ID: the slip persists";
  EXPECT_EQ(reported_, 1u) << "late ID 1 was not reported as dropped";
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).skipped, 1u);
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

TEST_F(TakeDebtTest, BurstOfTwoWithOneLatePayload)
{
  make_pair("/take_debt_test/burst", 10);
  publish({0, 1});
  EXPECT_EQ(take(2), 0);
  EXPECT_EQ(take(1), 1);
  publish({2});  // 3 is late
  EXPECT_EQ(take(2), 2);
  EXPECT_EQ(take(1), -1) << "the second write of the burst has no payload yet";
  publish({3, 4, 5});  // 3 late, 4 and 5 on time
  EXPECT_EQ(take(2), 4) << "burst tag delivered the late ID 3: permanent slip (P17d)";
  EXPECT_EQ(take(1), 5) << "second write of the burst tag delivered a stale ID";
  publish({6, 7});
  EXPECT_EQ(take(2), 6) << "the burst after the catch-up is off by one";
  EXPECT_EQ(take(1), 7);
  EXPECT_EQ(reported_, 1u) << "late ID 3 was not reported as dropped";
}

TEST_F(TakeDebtTest, UpstreamOneTagAheadKeepsItsSample)
{
  make_pair("/take_debt_test/ahead", 10);
  publish({0});
  EXPECT_EQ(take(1), 0);
  EXPECT_EQ(take(1), -1);
  publish({1, 2, 3});  // 1 late, 2 on time, 3 already sent for the next tag
  EXPECT_EQ(take(1), 2) << "tag 2 delivered the late ID 1: permanent slip (P17d)";
  EXPECT_EQ(take(1), 3) << "the ahead sample of tag 3 was dropped or replaced";
  EXPECT_EQ(take(1), -1) << "a sample was left over: the edge is still slipped";
  EXPECT_EQ(reported_, 1u) << "only the late ID 1 may be reported";
}

// ── Probe P17f: safe by default ─────────────────────────────────────────────
//
// A trigger whose write count is unknown (remaining 0, the stub port counts
// callback runs, RCLLF_COUNT_PUBLISHES=0) may be an empty tick, so its miss
// must owe nothing. On 698eb8df each such miss added debt, and a later backlog
// lost an on-time sample to it.

TEST_F(TakeDebtTest, UnknownWriteCountMissOwesNothing)
{
  make_pair("/take_debt_test/unknown_count", 10);
  publish({0});
  EXPECT_EQ(take(0), 0);
  EXPECT_EQ(take(0), -1) << "empty tick";
  EXPECT_EQ(take(0), -1) << "empty tick";
  publish({1, 2});  // backlog: 1 on time, 2 already sent for the next tag
  EXPECT_EQ(take(0), 1) << "an empty tick's phantom debt dropped the on-time ID 1";
  EXPECT_EQ(take(0), 2) << "the ahead ID 2 was delivered a tag early or lost";
  EXPECT_EQ(reported_, 0u) << "a sample was reported lost although none was";
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 0u);
  }
#endif
}

// Reader depth 2: the owed ID 1 is evicted before the next take. The count
// rule holds IDs 2 and 3 for a trigger owing one write plus one owed sample and
// drops the oldest, ID 2 (documented count-rule residual; the ideal would
// deliver ID 2).
TEST_F(TakeDebtTest, MissBeforeTheFirstSampleFallsBackToTheCount)
{
  // Reader depth 2: the owed ID 1 is evicted before the writer was ever seen.
  // The first sample seen is the writer's baseline, not a gap (a writer may
  // have published before this subscription matched), so
  // nothing proves ID 1 lost: the count drops the oldest held sample. This is
  // the documented residual, not the ideal (which would deliver ID 2).
  make_pair("/take_debt_test/first_trigger", 2);
  EXPECT_EQ(take(1), -1);
  publish({1, 2, 3});
  EXPECT_EQ(take(1), 3) << "the count rule did not drop the oldest held sample";
  EXPECT_EQ(reported_, 1u) << "the dropped sample was not reported";
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

// A writer that published IDs 1..100 before the
// subscription existed. Its first sample seen carries sequence number 101, which
// must not be read as 100 lost samples: the count rule ignores sequence numbers.
TEST_F(TakeDebtTest, LateJoinedWriterIsNoGap)
{
  const std::string topic = "/take_debt_test/late_join";
  const auto qos = rclcpp::QoS(10).reliable();
  pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic, qos);
  for (int id = 1; id <= 100; ++id) {
    rosgraph_msgs::msg::Clock m;
    m.clock.sec = id;
    pub_->publish(m);
  }
  sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
    topic, qos, [](rosgraph_msgs::msg::Clock::SharedPtr) {});
  topic_ = topic;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub_->get_subscription_count() == 0 || sub_->get_publisher_count() == 0) {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "pub/sub did not match";
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(take(1), -1) << "a sample published before the subscription existed was taken";
  publish({101, 102});  // 101 late for tag 1, 102 on time for tag 2
  EXPECT_EQ(take(1), 102) << "tag 2 delivered the late ID 101: the first sample of a "
    "late-joined writer was read as a 100-sample gap";
  publish({103});
  EXPECT_EQ(take(1), 103) << "tag 3 delivered a stale ID";
  EXPECT_EQ(reported_, 1u) << "only the late ID 101 may be reported";
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

TEST_F(TakeDebtTest, TwoWritersLateDropsAreNotProofOfLoss)
{
  // Writers A (IDs 1..) and B (IDs 101..) on one topic, triggers alternate.
  // B's payload comes late twice. The first late B sample is dropped; on
  // 698eb8df its sequence number was not recorded, so B's next late sample
  // looked like a gap, the debt was written off as lost and the late sample
  // was delivered at A's tag: the slip came back.
  make_pair("/take_debt_test/two_writers", 10);
  auto pub_b = node_->create_publisher<rosgraph_msgs::msg::Clock>(
    topic_, rclcpp::QoS(10).reliable());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (sub_->get_publisher_count() < 2 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sub_->get_publisher_count(), 2u);
  auto send = [&](rclcpp::Publisher<rosgraph_msgs::msg::Clock> & p, int id) {
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = id;
      p.publish(m);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    };
  send(*pub_, 1);
  EXPECT_EQ(take(1), 1);
  send(*pub_b, 101);
  EXPECT_EQ(take(1), 101);
  EXPECT_EQ(take(1), -1) << "B's 102 is late";
  send(*pub_b, 102);
  send(*pub_, 2);
  EXPECT_EQ(take(1), 2) << "A's tag delivered the late 102";
  EXPECT_EQ(take(1), -1) << "B's 103 is late";
  send(*pub_b, 103);
  send(*pub_, 3);
  EXPECT_EQ(take(1), 3) << "A's tag delivered the late 103: debt written off as lost";
  send(*pub_b, 104);
  EXPECT_EQ(take(1), 104) << "B's tag delivered a stale sample: the edge slipped";
  EXPECT_EQ(reported_, 2u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 2u);
  }
#endif
}

// A's miss opens a debt; B joins, and
// at B's next tag (two writes) B's first sample is lost in DDS (reader depth 2
// evicts it) while the second arrives with A's late sample. Two samples held for
// a trigger owing two writes are not extra, so A's late ID 2 is delivered and
// the edge stays a tag behind (documented count-rule residual); no late drop
// is reported. The evicted ID 202 is a reader overflow, and
// that one is reported (B's numbers jump from 201 to 203).
TEST_F(TakeDebtTest, OtherWritersGapDoesNotClearTheDebt)
{
  make_pair("/take_debt_test/other_gap", 2);
  publish({1});
  EXPECT_EQ(take(1), 1);
  EXPECT_EQ(take(1), -1) << "A's ID 2 is late, the take must miss";
  auto pub_b = node_->create_publisher<rosgraph_msgs::msg::Clock>(
    topic_, rclcpp::QoS(2).reliable());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (sub_->get_publisher_count() < 2 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sub_->get_publisher_count(), 2u);
  auto send = [&](rclcpp::Publisher<rosgraph_msgs::msg::Clock> & p, int id) {
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = id;
      p.publish(m);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    };
  send(*pub_b, 201);
  EXPECT_EQ(take(1), 201) << "B's first tag did not get B's ID 201";
  send(*pub_b, 202);  // evicted by the next two: lost in transit
  send(*pub_, 2);     // A's late sample
  send(*pub_b, 203);
  ASSERT_EQ(sub_->get_publisher_count(), 2u);
  EXPECT_EQ(take(2), 2) << "the count rule holds two samples for two writes: none is extra";
  EXPECT_EQ(take(1), 203) << "B's second write did not get the queued sample";
  send(*pub_, 3);
  EXPECT_EQ(take(1), 3) << "A's next tag did not get A's ID 3";
#ifdef ROS2_LF_READER_GAP
  EXPECT_EQ(reported_, 1u) << "the reader replaced B's ID 202: one sample lost";
  EXPECT_EQ(take_stats_snapshot().topics.at(topic_).reader_lost, 1u);
#else
  EXPECT_EQ(reported_, 0u) << "a sample was reported";
#endif
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 0u);
  }
#endif
}

// B matches, its write misses the take
// and B disconnects before a sample of it is ever taken. At the next tags only A
// is matched; its lone on-time samples are delivered (count rule), never dropped
// as the sample B owed.
TEST_F(TakeDebtTest, DebtFromSeveralPublishersIsNotDroppedExactly)
{
  make_pair("/take_debt_test/departed_writer", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  auto pub_b = node_->create_publisher<rosgraph_msgs::msg::Clock>(
    topic_, rclcpp::QoS(10).reliable());
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (sub_->get_publisher_count() < 2 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sub_->get_publisher_count(), 2u);
  EXPECT_EQ(take(1), -1) << "B's write never arrives, the take must miss";
  pub_b.reset();
  deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (sub_->get_publisher_count() > 1 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sub_->get_publisher_count(), 1u);
  publish({2});
  EXPECT_EQ(take(1), 2) << "A's on-time ID 2 was dropped as the sample B owed";
  publish({3});
  EXPECT_EQ(take(1), 3) << "A's on-time ID 3 was dropped: the slip persists";
  EXPECT_EQ(reported_, 0u) << "an on-time sample of A was reported as lost";
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 0u);
  }
#endif
}

// Mode "handover A to B". A miss after A left and
// before any sample of B is taken: the count rule drops B's late sample once B's
// on-time one is held with it.
TEST_F(TakeDebtTest, HandoverMissIsNotOwedByTheDepartedWriter)
{
  make_pair("/take_debt_test/handover", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  pub_.reset();
  auto pub_b = second_publisher();
  wait_publishers(1);
  EXPECT_EQ(take(1), -1) << "B's write is late, the take must miss";
  send(pub_b, {201, 202});  // 201 late, 202 on time
  EXPECT_EQ(take(1), 202) << "B's late ID 201 was delivered a tag late: the miss stayed "
    "charged to the departed writer A, so the count rule never dropped it";
  send(pub_b, {203});
  EXPECT_EQ(take(1), 203) << "the edge stays a tag behind: A's leaked debt keeps B's samples "
    "queued";
  EXPECT_EQ(reported_, 1u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

// Mode "B joins while A is still matched". A owes a
// miss and sends nothing more; B joins while A stays matched and listed.
// d289f20f kept the debt on A, so B's samples queued a tag behind for good. The
// count rule drops the extra one.
TEST_F(TakeDebtTest, QuietOwingWriterDoesNotHoldBackANewWriter)
{
  make_pair("/take_debt_test/quiet_owing", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  EXPECT_EQ(take(1), -1) << "A's write is late, the take must miss";
  auto pub_b = second_publisher();
  wait_publishers(2);
  send(pub_b, {201, 202});  // one of them is extra at this tag
  EXPECT_EQ(take(1), 202) << "the oldest extra was not dropped";
  send(pub_b, {203});
  EXPECT_EQ(take(1), 203) << "B's samples are delivered a tag behind for good: the debt stays "
    "charged to A, which is still matched and listed but sends nothing";
  send(pub_b, {204});
  EXPECT_EQ(take(1), 204);
  EXPECT_EQ(reported_, 1u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

// Mode "A departs owing, its sample in flight". A
// owes a miss, B joins, B's two samples reach the reader before A's late ID 2,
// then A leaves. The count rule drops the extra B sample; A's late ID 2, taken
// alone at the next tag, is delivered a tag late (WARN once) and the edge stays a
// tag behind (documented count-rule residual).
TEST_F(TakeDebtTest, InFlightSampleOfADepartedWriterFallsToTheCountRule)
{
  make_pair("/take_debt_test/in_flight", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  EXPECT_EQ(take(1), -1) << "A's write is late, the take must miss";
  auto pub_b = second_publisher();
  wait_publishers(2);
  send(pub_b, {201, 202});
  publish({2});  // A's late sample, queued behind B's
  pub_.reset();
  wait_publishers(1);
  EXPECT_EQ(take(1), 202) << "the oldest extra was not dropped";
  send(pub_b, {203});
  EXPECT_EQ(take(1), 2) << "the count rule settled the debt, so A's late ID 2 is the oldest "
    "sample and is delivered (count-rule residual)";
  send(pub_b, {204});
  EXPECT_EQ(take(1), 203) << "the edge is a tag behind under the count rule";
  EXPECT_EQ(reported_, 1u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

// A's miss opens a debt, B joins while A stays matched, and B's two samples
// settle it by the count. A then resumes with an on-time sample, which must
// not be dropped as late: the count rule owes nothing once paid.
TEST_F(TakeDebtTest, SettledReattributedDebtDoesNotDropTheOverturnedWritersNextSample)
{
  make_pair("/take_debt_test/settled_moved", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  EXPECT_EQ(take(1), -1) << "A's write is late, the take must miss";
  auto pub_b = second_publisher();
  wait_publishers(2);
  send(pub_b, {201, 202});
  EXPECT_EQ(take(1), 202) << "the count rule did not drop the extra";
  EXPECT_EQ(reported_, 1u);
  publish({3});  // A resumes on time
  EXPECT_EQ(take(1), 3) << "A's on-time ID 3 was dropped as late and its take missed: the "
    "overturned writer kept its link to debt the count rule had already paid";
  EXPECT_EQ(reported_, 1u) << "A's on-time ID 3 was reported as lost";
  // No cascade: one sample per writer at the next tag.
  publish({4});
  send(pub_b, {203});
  EXPECT_EQ(take(1), 4) << "A's on-time ID 4 was dropped: the missed take opened a new debt";
  EXPECT_EQ(take(1), 203) << "the next tag did not take normally";
  EXPECT_EQ(reported_, 1u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).skipped, 1u) << "a take after the settled debt missed";
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

// While the debt is still open (B's lone
// sample could not settle it under the count rule), A's late sample in flight is
// the oldest of the two held at the next take and the count rule drops it.
TEST_F(TakeDebtTest, InFlightSampleIsDroppedWhileTheReattributedDebtIsOpen)
{
  make_pair("/take_debt_test/moved_open", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  EXPECT_EQ(take(1), -1) << "A's write is late, the take must miss";
  auto pub_b = second_publisher();
  wait_publishers(2);
  send(pub_b, {201});
  EXPECT_EQ(take(1), 201) << "a lone sample was dropped on an open debt";
  EXPECT_EQ(reported_, 0u);
  publish({2});  // A's late sample
  send(pub_b, {202});
  EXPECT_EQ(take(1), 202) << "A's late ID 2 was delivered although the debt was open";
  send(pub_b, {203});
  EXPECT_EQ(take(1), 203) << "the edge slipped a tag";
  EXPECT_EQ(reported_, 1u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

// After B's samples paid the debt, A's on-time ID 3 and B's ID 203 for
// the next tag are both queued. Reading one extra sample for the ambiguous ID 3
// would start a cascade of new debt. Under the count rule nothing is owed any
// more: ID 3, then 203, then 4.
TEST_F(TakeDebtTest, PaidOverturnedDebtDropsNoOnTimeSampleWithTheNextTagQueued)
{
  make_pair("/take_debt_test/sol2_cascade", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  EXPECT_EQ(take(1), -1) << "A's write is late, the take must miss";
  auto pub_b = second_publisher();
  wait_publishers(2);
  send(pub_b, {201, 202});
  EXPECT_EQ(take(1), 202) << "the count rule did not drop the extra";
  publish({3});      // A, on time
  send(pub_b, {203});  // B, for the next tag, already queued
  EXPECT_EQ(take(1), 3) << "A's on-time ID 3 was dropped as the ambiguous extra and B's 203 "
    "delivered a tag early";
  EXPECT_EQ(take(1), 203) << "the next take missed and opened new debt (cascade)";
  publish({4});
  EXPECT_EQ(take(1), 4) << "the new debt dropped A's on-time ID 4 (cascade)";
  EXPECT_EQ(reported_, 1u) << "an on-time sample was reported as lost";
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).skipped, 1u) << "a take after the paid debt missed";
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

// A owes two misses; B's 201 and 202 settle one and the count drops 201.
// A's ID 2 is lost (filtered out: a gap in A's sequence) and its late ID 3
// arrives alone: the count rule delivers a lone sample (one tag late, WARN once),
// and the remaining debt unit drops the oldest extra at the next take that holds
// two. The gap writes nothing off.
TEST_F(TakeDebtTest, LostSampleAfterAnOverturnLeavesTheDebtToTheCountRule)
{
  const std::string topic = "/take_debt_test/sol1_gap";
  const auto qos = rclcpp::QoS(10).reliable();
  rclcpp::SubscriptionOptions options;
  options.content_filter_options.filter_expression = "clock.nanosec = 0";
  pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic, qos);
  sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
    topic, qos, [](rosgraph_msgs::msg::Clock::SharedPtr) {}, options);
  ASSERT_TRUE(sub_->is_cft_enabled()) << "the rmw has no content filter to inject a loss";
  topic_ = topic;
  wait_publishers(1);
  publish({1});
  EXPECT_EQ(take(1), 1);
  EXPECT_EQ(take(1), -1) << "A's write is late, the take must miss";
  EXPECT_EQ(take(1), -1) << "A's next write is late too, the take must miss";
  auto pub_b = second_publisher();
  wait_publishers(2);
  send(pub_b, {201, 202});
  EXPECT_EQ(take(1), 202) << "the count rule did not drop the oldest extra";
  {
    rosgraph_msgs::msg::Clock lost;
    lost.clock.sec = 2;
    lost.clock.nanosec = 1;  // filtered out: A's ID 2 never reaches the reader
    pub_->publish(lost);
  }
  publish({3});  // A's late ID 3, alone
  EXPECT_EQ(take(1), 3) << "the count rule delivers a lone sample while debt is open";
  publish({4});
  send(pub_b, {203});
  EXPECT_EQ(take(1), 203) << "the open debt unit did not drop the oldest extra";
  send(pub_b, {204});
  EXPECT_EQ(take(1), 204) << "the next tag did not take normally";
  EXPECT_EQ(reported_, 2u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 2u);
  }
#endif
}

// Mode "A departs owing, its sample lost". A owes a
// miss and leaves without sending; B takes over. The debt is not written off
// (graph absence is no proof): B's lone samples are delivered (WARN once) and the
// first take that holds two drops the extra one, which ends the debt: no
// permanent leak, at the cost of one reported sample that may have been on time
// (documented count-rule residual).
TEST_F(TakeDebtTest, DebtOfADepartedWriterIsSettledByTheCount)
{
  make_pair("/take_debt_test/departed_owing", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  EXPECT_EQ(take(1), -1) << "A's write is late, the take must miss";
  pub_.reset();
  auto pub_b = second_publisher();
  wait_publishers(1);
  send(pub_b, {201});
  EXPECT_EQ(take(1), 201) << "a lone sample was dropped by the open debt";
  EXPECT_EQ(reported_, 0u);
  send(pub_b, {202, 203});
  EXPECT_EQ(take(1), 203) << "the debt A left was never settled by the count rule";
  send(pub_b, {204});
  EXPECT_EQ(take(1), 204) << "debt is still open after the count rule settled it";
  EXPECT_EQ(reported_, 1u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

// A and B were both seen and B left. A's lone late
// sample is delivered a tag late and the count rule drops the next extra
// (documented count-rule residual).
TEST_F(TakeDebtTest, StaleWriterEntryFallsBackToTheCount)
{
  make_pair("/take_debt_test/stale_writer", 10);
  publish({1});
  EXPECT_EQ(take(1), 1);
  auto pub_b = second_publisher();
  wait_publishers(2);
  send(pub_b, {101});
  EXPECT_EQ(take(1), 101);
  pub_b.reset();
  wait_publishers(1);
  EXPECT_EQ(take(1), -1) << "A's write is late, the take must miss";
  publish({2});
  EXPECT_EQ(take(1), 2) << "a lone sample was dropped on an open debt";
  publish({3, 4});
  EXPECT_EQ(take(1), 4) << "the count rule did not drop the extra";
  EXPECT_EQ(reported_, 1u);
#ifdef ROS2_LF_TAKE_DEBT
  {
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  }
#endif
}

#ifdef ROS2_LF_TAKE_DEBT
// ── Differential test against the plain count rule
//
// Seeded schedules of 1 to 3 writers with silent joins, departures, losses
// (filtered out by a content filter, so the writer's sequence shows a gap),
// ahead, on-time and late samples, handovers and in-flight samples of departed
// writers. Each tag's trigger counts one write, and the sample of tag t has ID
// t. A sample reaches the reader before the take of its slot; it is on time by
// construction when its slot is not after its tag. Each schedule is fed to the
// real take_with_mode and to CountRule, a reference model of the plain count
// rule on the same arrival order. The schedule ends with kTail on-time tags of
// one writer and a drain. The take path is the count rule plus reporting, so
// the two must agree on every schedule: the same sample (or miss) at every
// take and in the drain, the same on-time samples dropped, the same lasting
// slip, and one report per dropped sample.

namespace
{
struct FuzzSample
{
  int tag;
  int writer;
  int slot;
  bool lost;
};

struct FuzzWriter
{
  int join = 0;     // slot whose takes it precedes when created
  int depart = -1;  // slot after whose publications it is destroyed; -1 never
};

struct FuzzSchedule
{
  int tags = 0;
  std::vector<FuzzWriter> writers;
  std::vector<FuzzSample> samples;  // publication order
};

constexpr int kTail = 4;

FuzzSchedule make_schedule(uint32_t seed)
{
  std::mt19937 rng(seed);
  auto pick = [&rng](uint32_t n) {return static_cast<int>(rng() % n);};
  FuzzSchedule s;
  const int nw = 1 + pick(3);
  const int main_tags = 6 + pick(7);
  s.tags = main_tags + kTail;
  s.writers.resize(nw);
  std::vector<int> owner(s.tags);
  int cur = 0;
  for (int t = 0; t < s.tags; ++t) {
    if (t > 0 && t < main_tags && pick(3) == 0) {
      cur = pick(nw);
    }
    owner[t] = cur;
  }
  std::vector<int> prev(nw, -1), first(nw, -1), last(nw, -1);
  std::vector<std::vector<std::deque<FuzzSample>>> per(
    s.tags + 3, std::vector<std::deque<FuzzSample>>(nw));
  for (int t = 0; t < s.tags; ++t) {
    const int w = owner[t];
    int slot = t;
    bool lost = false;
    if (t < main_tags) {
      const int r = pick(20);
      if (r < 3) {
        slot = t + 1;
      } else if (r < 5) {
        slot = t + 2;
      } else if (r < 7 && t > 0) {
        slot = t - 1;
      } else if (r < 9) {
        lost = true;
      }
    }
    slot = std::max(slot, prev[w]);  // one writer's samples arrive in order
    prev[w] = slot;
    if (first[w] < 0) {
      first[w] = slot;
    }
    last[w] = slot;
    per[slot][w].push_back({t, w, slot, lost});
  }
  // Within a slot, writers interleave at random, each in its own order.
  for (auto & slot : per) {
    for (;; ) {
      std::vector<int> ready;
      for (int w = 0; w < nw; ++w) {
        if (!slot[w].empty()) {
          ready.push_back(w);
        }
      }
      if (ready.empty()) {
        break;
      }
      const int w = ready[pick(ready.size())];
      s.samples.push_back(slot[w].front());
      slot[w].pop_front();
    }
  }
  for (int w = 0; w < nw; ++w) {
    FuzzWriter & fw = s.writers[w];
    if (first[w] < 0) {
      // A matched publisher that never sends.
      fw.join = pick(s.tags);
      fw.depart = pick(2) ? std::min(s.tags - 1, fw.join + pick(4)) : -1;
    } else {
      fw.join = std::max(0, first[w] - pick(3));
      if (w != owner[s.tags - 1] && pick(2)) {
        fw.depart = last[w] + pick(2);
      }
    }
  }
  return s;
}

/// The plain count rule: take up to remaining + debt samples, drop the oldest
/// extras, deliver a lone one (it may be a tag late), owe a known miss.
struct CountRule
{
  std::deque<int> queue;
  uint64_t debt = 0;
  std::vector<int> dropped;

  int take(bool known)
  {
    std::deque<int> held;
    while (held.size() < 1 + debt && !queue.empty()) {
      held.push_back(queue.front());
      queue.pop_front();
    }
    while (debt > 0 && held.size() > 1) {
      dropped.push_back(held.front());
      held.pop_front();
      --debt;
    }
    if (!held.empty()) {
      return held.front();
    }
    if (known && debt < 50) {
      ++debt;
    }
    return -1;
  }
};

struct FuzzOutcome
{
  int on_time_dropped = 0;
  bool slip = false;
};

FuzzOutcome judge(
  const FuzzSchedule & s, const std::vector<int> & last_take, const std::set<int> & delivered)
{
  FuzzOutcome o;
  for (const auto & x : s.samples) {
    if (!x.lost && x.slot <= x.tag && delivered.count(x.tag) == 0) {
      ++o.on_time_dropped;
    }
  }
  o.slip = last_take.back() != s.tags - 1;
  return o;
}
}  // namespace

TEST_F(TakeDebtTest, DifferentialAgainstTheCountRule)
{
  constexpr uint32_t kSchedules = 1000;
  // Every sample of a slot is settled before its takes, so a miss is final:
  // poll 1 ms instead of 100 ms per miss (thousands of misses per run).
  timeout_ms_ = 1;
  const char * log_path = std::getenv("TAKE_FUZZ_LOG");
  std::ofstream log;
  if (log_path != nullptr) {
    log.open(log_path);
  }
  int fix_a = 0, model_a = 0, fix_b = 0, model_b = 0;
  int drops = 0, losses = 0, writers3 = 0, departures = 0;
  std::vector<std::string> mismatches;
  for (uint32_t seed = 1; seed <= kSchedules; ++seed) {
    take_stats_reset();
    reported_ = 0;
    const FuzzSchedule s = make_schedule(seed);
    topic_ = "/take_debt_fuzz/s" + std::to_string(seed);
    rclcpp::SubscriptionOptions options;
    options.content_filter_options.filter_expression = "clock.nanosec = 0";
    sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      topic_, rclcpp::QoS(50).reliable(), [](rosgraph_msgs::msg::Clock::SharedPtr) {}, options);
    ASSERT_TRUE(sub_->is_cft_enabled()) << "the rmw has no content filter to inject a loss";
    const int nw = static_cast<int>(s.writers.size());
    writers3 += nw == 3;
    std::vector<rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr> pubs(nw);
    auto settle = [&]() {
        size_t live = 0;
        for (const auto & p : pubs) {
          live += p != nullptr;
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        for (;; ) {
          bool ok = sub_->get_publisher_count() == live;
          for (const auto & p : pubs) {
            ok = ok && (p == nullptr || p->get_subscription_count() == 1);
          }
          if (ok) {
            return true;
          }
          if (std::chrono::steady_clock::now() > deadline) {
            return false;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      };
    CountRule model;
    std::vector<int> fix_takes, model_takes;
    std::set<int> fix_delivered, model_delivered;
    int arrived = 0;
    size_t next = 0;
    for (int slot = 0; slot < s.tags; ++slot) {
      bool changed = false;
      for (int w = 0; w < nw; ++w) {
        if (s.writers[w].join == slot) {
          pubs[w] = node_->create_publisher<rosgraph_msgs::msg::Clock>(
            topic_, rclcpp::QoS(50).reliable());
          changed = true;
        }
      }
      if (changed) {
        ASSERT_TRUE(settle()) << "seed " << seed << ": a join did not match";
      }
      for (; next < s.samples.size() && s.samples[next].slot == slot; ++next) {
        const auto & x = s.samples[next];
        ASSERT_NE(pubs[x.writer], nullptr) << "seed " << seed << ": schedule bug";
        rosgraph_msgs::msg::Clock m;
        m.clock.sec = x.tag;
        m.clock.nanosec = x.lost ? 1 : 0;
        pubs[x.writer]->publish(m);
        if (x.lost) {
          ++losses;
        } else {
          ++arrived;
          model.queue.push_back(x.tag);
        }
      }
      changed = false;
      for (int w = 0; w < nw; ++w) {
        if (s.writers[w].depart == slot) {
          pubs[w].reset();
          changed = true;
          ++departures;
        }
      }
      if (changed) {
        ASSERT_TRUE(settle()) << "seed " << seed << ": a departure did not unmatch";
      }
      fix_takes.push_back(take(1));
      model_takes.push_back(model.take(true));
    }
    ASSERT_EQ(next, s.samples.size()) << "seed " << seed << ": a sample arrives after the tail";
    for (int v : fix_takes) {
      fix_delivered.insert(v);
    }
    for (int v : model_takes) {
      model_delivered.insert(v);
    }
    std::vector<int> fix_drain, model_drain;
    for (int i = 0; i < 60; ++i) {
      const int v = take(0);
      if (v < 0) {
        break;
      }
      fix_drain.push_back(v);
      fix_delivered.insert(v);
    }
    for (int i = 0; i < 60; ++i) {
      const int v = model.take(false);
      if (v < 0) {
        break;
      }
      model_drain.push_back(v);
      model_delivered.insert(v);
    }
    fix_delivered.erase(-1);
    model_delivered.erase(-1);
    const auto snap = take_stats_snapshot();
    const auto it = snap.topics.find(topic_);
    const uint64_t late = it == snap.topics.end() ? 0 : it->second.late_dropped;
    drops += static_cast<int>(late);
    const FuzzOutcome f = judge(s, fix_takes, fix_delivered);
    const FuzzOutcome m = judge(s, model_takes, model_delivered);
    fix_a += f.on_time_dropped > 0;
    model_a += m.on_time_dropped > 0;
    fix_b += f.slip;
    model_b += m.slip;
    std::string why;
    for (const auto & x : s.samples) {
      if (!x.lost && x.slot <= x.tag && fix_delivered.count(x.tag) == 0 &&
        model_delivered.count(x.tag) == 1)
      {
        why += " the take path dropped the on-time sample ID " + std::to_string(x.tag) +
          " (writer " + std::to_string(x.writer) + ") that the count rule delivers;";
      }
    }
    for (size_t i = 0; i < fix_takes.size(); ++i) {
      if (fix_takes[i] != model_takes[i]) {
        why += " take " + std::to_string(i) + " delivered " + std::to_string(fix_takes[i]) +
          ", the count rule " + std::to_string(model_takes[i]) + ";";
        break;
      }
    }
    if (why.empty() && fix_drain != model_drain) {
      why += " the drain differs from the count rule;";
    }
    if (f.on_time_dropped != m.on_time_dropped) {
      why += " on-time drops " + std::to_string(f.on_time_dropped) + " vs " +
        std::to_string(m.on_time_dropped) + ";";
    }
    if (f.slip != m.slip) {
      why += std::string(" lasting slip ") + (f.slip ? "only in the take path;" : "only in the "
        "count rule;");
    }
    if (late != model.dropped.size() || reported_ != late) {
      why += " late_dropped=" + std::to_string(late) + " reported=" + std::to_string(reported_) +
        ", the count rule dropped " + std::to_string(model.dropped.size()) + ";";
    }
    size_t fix_count = fix_drain.size();
    for (int v : fix_takes) {
      fix_count += v >= 0;
    }
    if (fix_count != fix_delivered.size() || static_cast<uint64_t>(arrived) != fix_count + late) {
      why += " a sample was delivered twice or dropped without a report;";
    }
    if (!why.empty()) {
      mismatches.push_back("seed " + std::to_string(seed) + ":" + why);
    }
    if (log.is_open()) {
      log << "seed " << seed << " fix";
      for (int v : fix_takes) {
        log << ' ' << v;
      }
      log << " | drain";
      for (int v : fix_drain) {
        log << ' ' << v;
      }
      log << " | model";
      for (int v : model_takes) {
        log << ' ' << v;
      }
      log << " | late_dropped=" << late << " reported=" << reported_ << " on_time_dropped fix=" <<
        f.on_time_dropped << " model=" << m.on_time_dropped << " slip fix=" << f.slip <<
        " model=" << m.slip << " | samples";
      for (const auto & x : s.samples) {
        log << ' ' << x.tag << '/' << x.writer << '@' << x.slot << (x.lost ? "L" : "");
      }
      log << " | writers";
      for (const auto & w : s.writers) {
        log << ' ' << w.join << ':' << w.depart;
      }
      log << '\n';
    }
    sub_.reset();
    pubs.clear();
  }
  std::printf(
    "[differential] schedules=%u (3 writers: %d, departures: %d, lost samples: %d, late drops: "
    "%d)\n"
    "[differential] schedules with an on-time sample dropped: take path %d, count rule %d\n"
    "[differential] schedules ending with a lasting slip: take path %d, count rule %d\n"
    "[differential] schedules that differ from the count rule: %zu\n",
    kSchedules, writers3, departures, losses, drops, fix_a, model_a, fix_b, model_b,
    mismatches.size());
  std::string first;
  for (size_t i = 0; i < mismatches.size() && i < 5; ++i) {
    first += "\n  " + mismatches[i];
  }
  EXPECT_TRUE(mismatches.empty())
    << mismatches.size() << " schedule(s) differ from the count rule; first:" << first;
}
#endif

// The message_lost hook path of the debt rule, through the real
// subscription invoke. A late payload owed to an earlier trigger is dropped
// and handed to the subscription's message_lost handler, so a node that
// registered one sees the loss (report_owed_lost in reaction_dispatch.cpp).
TEST_F(TakeDebtTest, LateDropReachesTheMessageLostHandlerThroughInvokeSub)
{
  const std::string topic = "/take_debt_test/message_lost";
  const auto qos = rclcpp::QoS(10).reliable();
  std::vector<int> delivered;
  std::vector<std::pair<size_t, size_t>> lost;  // (total_count, total_count_change)
  rclcpp::SubscriptionOptions options;
  options.event_callbacks.message_lost_callback = [&lost](rclcpp::QOSMessageLostInfo & info) {
      lost.emplace_back(info.total_count, info.total_count_change);
    };
  pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic, qos);
  sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
    topic, qos, [&delivered](rosgraph_msgs::msg::Clock::SharedPtr m) {
      delivered.push_back(m->clock.sec);
    }, options);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub_->get_subscription_count() == 0 || sub_->get_publisher_count() == 0) {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "pub/sub did not match";
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ros2_lf_binding::g_handle_table.clear();
  ros2_lf_binding::g_handle_table.resize(1);
  auto & e = ros2_lf_binding::g_handle_table[0];
  e.kind = ros2_lf_binding::HandleKind::SUBSCRIPTION;
  e.subscription = sub_;
  e.topic = topic;
  e.node_class = "TakeDebtNode";
  e.callback_name = "on_clock";
  e.take_mode = TakeMode::Skip;
  ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
  // One trigger of a reaction whose stub port counted one write.
  auto invoke = [&]() {
#ifdef ROS2_LF_TAKE_DEBT
      return ros2_lf_invoke_sub_n(nullptr, 0, topic.c_str(), 1);
#else
      return ros2_lf_invoke_sub(nullptr, 0, topic.c_str());
#endif
    };

  publish({0});
  EXPECT_EQ(invoke(), 1);
  EXPECT_EQ(invoke(), 0) << "tag 1: the payload is late, the take must miss";
  publish({1, 2});  // 1 arrives late, 2 on time for tag 2
  EXPECT_EQ(invoke(), 1);
  publish({3});
  EXPECT_EQ(invoke(), 1);
  ros2_lf_binding::g_handle_table.clear();

  EXPECT_EQ(delivered, (std::vector<int>{0, 2, 3}))
    << "the late ID 1 shifted every later payload by one tag (P17d slip)";
  ASSERT_EQ(lost.size(), 1u) << "message_lost handler did not receive the dropped late sample";
  EXPECT_EQ(lost[0], (std::pair<size_t, size_t>{1u, 1u}));
}

// Per-subscription state (the message_lost running total in
// reaction_dispatch.cpp, the take debt in take_mode.cpp) is keyed by the
// subscription's address. A subscription created at the address of a destroyed
// one must start clean: total 0, debt 0. The test destroys a subscription that
// reported one loss and still owes one sample, lets the reuse hook above hand
// its address to a new subscription, and runs the same schedule on it. `other`
// stays alive on the topic, unbound, so its queue never matters.
TEST_F(TakeDebtTest, SubscriptionAtAReusedAddressStartsWithZeroLossTotalAndDebt)
{
  const std::string topic = "/take_debt_test/reused_address";
  const auto qos = rclcpp::QoS(10).reliable();
  std::vector<int> delivered;
  std::vector<std::pair<size_t, size_t>> lost;  // (total_count, total_count_change)
  rclcpp::SubscriptionOptions options;
  options.event_callbacks.message_lost_callback = [&lost](rclcpp::QOSMessageLostInfo & info) {
      lost.emplace_back(info.total_count, info.total_count_change);
    };
  auto make_sub = [&]() {
      return node_->create_subscription<rosgraph_msgs::msg::Clock>(
        topic, qos, [&delivered](rosgraph_msgs::msg::Clock::SharedPtr m) {
          delivered.push_back(m->clock.sec);
        }, options);
    };
  auto wait_match = [&]() {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (pub_->get_subscription_count() == 0 || sub_->get_publisher_count() == 0) {
        ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "pub/sub did not match";
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    };
  auto bind = [&]() {
      ros2_lf_binding::g_handle_table.clear();
      ros2_lf_binding::g_handle_table.resize(1);
      auto & e = ros2_lf_binding::g_handle_table[0];
      e.kind = ros2_lf_binding::HandleKind::SUBSCRIPTION;
      e.subscription = sub_;
      e.topic = topic;
      e.node_class = "TakeDebtNode";
      e.callback_name = "on_clock";
      e.take_mode = TakeMode::Skip;
    };
  ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
  auto invoke = [&]() {
#ifdef ROS2_LF_TAKE_DEBT
      return ros2_lf_invoke_sub_n(nullptr, 0, topic.c_str(), 1);
#else
      return ros2_lf_invoke_sub(nullptr, 0, topic.c_str());
#endif
    };

  // First subscription: one loss reported, then a miss that leaves one owed.
  pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic, qos);
  g_reuse.count = 0;
  t_record = true;
  sub_ = make_sub();
  t_record = false;
  // The block make_shared allocated for the subscription holds its address.
  const char * const at = reinterpret_cast<const char *>(sub_.get());
  for (size_t i = 0; i < g_reuse.count; ++i) {
    const char * const b = static_cast<const char *>(g_reuse.ptr[i]);
    if (b <= at && at < b + g_reuse.size[i] &&
      g_reuse.size[i] > g_reuse.kept_size)
    {
      g_reuse.watch.store(g_reuse.ptr[i]);
      g_reuse.kept_size = g_reuse.size[i];
    }
  }
  ASSERT_NE(g_reuse.watch.load(), nullptr) << "no recorded block holds the subscription";
  wait_match();
  bind();
  publish({0});
  EXPECT_EQ(invoke(), 1);
  EXPECT_EQ(invoke(), 0);
  publish({1, 2});  // 1 is late and lost, 2 on time
  EXPECT_EQ(invoke(), 1);
  EXPECT_EQ(invoke(), 0) << "no sample: the trigger owes one";
  ASSERT_EQ(lost, (std::vector<std::pair<size_t, size_t>>{{1u, 1u}}));

  // Destroy it and get a new subscription at the same address.
  const void * const old_addr = sub_.get();
  std::weak_ptr<rclcpp::SubscriptionBase> old_weak = sub_;
  ros2_lf_binding::g_handle_table.clear();
  sub_.reset();
  ASSERT_TRUE(old_weak.expired()) << "the first subscription is still alive";
  old_weak.reset();
  // Weak references keep the block until their owners prune expired entries:
  // the callback group when the next subscription joins it, the binding's
  // per-subscription state when another subscription first uses it. A second
  // subscription runs the same schedule once, which does both.
  sub_ = make_sub();
  wait_match();
  bind();
  publish({20});
  EXPECT_EQ(invoke(), 1);
  EXPECT_EQ(invoke(), 0);
  publish({21, 22});
  EXPECT_EQ(invoke(), 1);
  const auto other = sub_;
  ros2_lf_binding::g_handle_table.clear();
  sub_.reset();
  ASSERT_NE(g_reuse.kept.load(), nullptr) << "the subscription's block was not freed";
  t_hand_back = true;
  sub_ = make_sub();
  t_hand_back = false;
  g_reuse.kept_size = 0;
  if (void * left = g_reuse.kept.exchange(nullptr)) {
    std::free(left);
  }
  ASSERT_EQ(static_cast<const void *>(sub_.get()), old_addr)
    << "the new subscription did not get the destroyed one's address";
  ASSERT_EQ(lost.size(), 2u) << "the second subscription did not report its loss";
  wait_match();
  bind();
  delivered.clear();
  lost.clear();

  // The new subscription owes nothing: two queued samples serve two triggers.
  // An inherited debt of one would drop 10 as late and leave the second
  // trigger without a sample.
  publish({10, 11});
  EXPECT_EQ(invoke(), 1);
  EXPECT_EQ(invoke(), 1) << "the new subscription inherited the old one's owed sample";
  EXPECT_EQ(delivered, (std::vector<int>{10, 11}))
    << "the new subscription inherited the old one's owed sample";
  // Then the first schedule again: one miss, one late sample lost.
  EXPECT_EQ(invoke(), 0);
  publish({12, 13});
  EXPECT_EQ(invoke(), 1);
  ros2_lf_binding::g_handle_table.clear();
  EXPECT_EQ(delivered, (std::vector<int>{10, 11, 13}));
  ASSERT_FALSE(lost.empty()) << "message_lost did not receive the dropped late sample";
  EXPECT_EQ(lost[0].first, 1u)
    << "the new subscription's message_lost total_count continued the old one's total";
  EXPECT_EQ(lost, (std::vector<std::pair<size_t, size_t>>{{1u, 1u}}));
}

// A decentralized ingress edge reports a tardy record
// through the drain (corr_runtime.cpp), never through this take path. A late
// take-mode sample is still dropped once and reported once, whether or not a
// tardy-drop edge exists in the process, and it carries no lost context.
class TakeLateWithTardyHook : public TakeDebtTest
{
protected:
  void run(TakeMode mode, bool tardy_hook)
  {
    const std::string topic = std::string("/take_debt_test/r3_") +
      (mode == TakeMode::Skip ? "skip" : "block") + (tardy_hook ? "_hook" : "_nohook");
    ros2_lf_binding::corr_rt::reset_for_test();
    // The compose env pins skip mode and 100 ms; the guard runs each mode
    // itself and restores the env for the tests after it.
    const char * env_mode = std::getenv("ROS2_LF_TAKE_MODE");
    const char * env_timeout = std::getenv("ROS2_LF_TAKE_TIMEOUT_MS");
    const std::string saved_mode = env_mode ? env_mode : "";
    const std::string saved_timeout = env_timeout ? env_timeout : "";
    setenv("ROS2_LF_TAKE_MODE", mode == TakeMode::Skip ? "skip" : "block", 1);
    unsetenv("ROS2_LF_TAKE_TIMEOUT_MS");
    if (tardy_hook) {
      ros2_lf_binding::CorrEdgeSpec s{0, "Pub", {}, topic + "_xfed", "Sub", 0, topic + "_xfed",
        5000000};
      s.role = ros2_lf_binding::CorrEdgeRole::kIngress;
      ros2_lf_binding::register_corr_edge(s);
      ros2_lf_binding::set_corr_edge_tardy_drop(0);
    }
    const auto qos = rclcpp::QoS(10).reliable();
    std::vector<int> delivered;
    int lost = 0;
    size_t lost_samples = 0;
    int with_context = 0;
    rclcpp::SubscriptionOptions options;
    options.event_callbacks.message_lost_callback =
      [&lost, &lost_samples, &with_context](rclcpp::QOSMessageLostInfo & info) {
        ++lost;
        lost_samples += info.total_count_change;
        rcllf_lost_ctx_t ctx{};
        with_context += ros2_lf_message_lost_context(&ctx);
      };
    pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic, qos);
    sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      topic, qos, [&delivered](rosgraph_msgs::msg::Clock::SharedPtr m) {
        delivered.push_back(m->clock.sec);
      }, options);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (pub_->get_subscription_count() == 0 || sub_->get_publisher_count() == 0) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "pub/sub did not match";
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    take_stats_reset();
    ros2_lf_binding::g_handle_table.clear();
    ros2_lf_binding::g_handle_table.resize(1);
    auto & e = ros2_lf_binding::g_handle_table[0];
    e.kind = ros2_lf_binding::HandleKind::SUBSCRIPTION;
    e.subscription = sub_;
    e.topic = topic;
    e.node_class = "TakeDebtNode";
    e.callback_name = "on_clock";
    e.take_mode = mode;
    e.take_timeout_ms = 50;
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    auto invoke = [&]() {
#ifdef ROS2_LF_TAKE_DEBT
        return ros2_lf_invoke_sub_n(nullptr, 0, topic.c_str(), 1);
#else
        return ros2_lf_invoke_sub(nullptr, 0, topic.c_str());
#endif
      };

    publish({0});
    EXPECT_EQ(invoke(), 1);
    EXPECT_EQ(invoke(), 0) << "tag 1: the payload is late, the take must miss";
    publish({1, 2});  // 1 arrives late, 2 on time for tag 2
    EXPECT_EQ(invoke(), 1);
    publish({3});
    EXPECT_EQ(invoke(), 1);
    ros2_lf_binding::g_handle_table.clear();

    EXPECT_EQ(delivered, (std::vector<int>{0, 2, 3}));
    EXPECT_EQ(take_stats_snapshot().late_dropped, 1u);
    EXPECT_EQ(lost, 1) << "the late take-mode sample was not reported exactly once";
    EXPECT_EQ(lost_samples, 1u) << "the late take-mode sample was counted more than once";
    EXPECT_EQ(with_context, 0) << "a take-mode loss carried a correspondence lost context";
    ros2_lf_binding::corr_rt::reset_for_test();
    auto restore = [](const char * name, const std::string & v, bool had) {
        if (had) {
          setenv(name, v.c_str(), 1);
        } else {
          unsetenv(name);
        }
      };
    restore("ROS2_LF_TAKE_MODE", saved_mode, env_mode != nullptr);
    restore("ROS2_LF_TAKE_TIMEOUT_MS", saved_timeout, env_timeout != nullptr);
  }
};

TEST_F(TakeLateWithTardyHook, SkipWithoutTardyHook)
{
  run(TakeMode::Skip, false);
}

TEST_F(TakeLateWithTardyHook, SkipWithTardyHook)
{
  run(TakeMode::Skip, true);
}
