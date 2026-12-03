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

/// @file test_take_mode_xtag.cpp
/// @brief Take-mode tests that read the logged lines: take_stats
///        lines, the count link in real time, overflows and the cross-federate tag cases.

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

// ── take_stats log lines ─────────────────────

namespace
{
std::vector<std::string> g_logged;

void capture_log(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  va_list copy;
  va_copy(copy, *args);
  char buf[1024];
  std::vsnprintf(buf, sizeof(buf), format, copy);
  va_end(copy);
  g_logged.emplace_back(buf);
}

/// The take_stats lines take_stats_log_summary logs now.
std::vector<std::string> logged_take_stats()
{
  g_logged.clear();
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(capture_log);
  take_stats_log_summary("test");
  rcutils_logging_set_output_handler(previous);
  std::vector<std::string> lines;
  for (const auto & l : g_logged) {
    if (l.find("ros2_lf_take_stats") != std::string::npos) {
      lines.push_back(l);
    }
  }
  return lines;
}

bool ends_with(const std::string & s, const std::string & tail)
{
  return s.size() >= tail.size() && s.compare(s.size() - tail.size(), tail.size(), tail) == 0;
}
}  // namespace

TEST_F(TakeDebtTest, TakeStatsLinesUnchangedWithoutDebt)
{
  // One plain miss (remaining 0 owes nothing) creates the per-topic line.
  make_pair("/take_debt_test/stats_lines", 10);
  publish({0});
  EXPECT_EQ(take(0), 0);
  EXPECT_EQ(take(0), -1);
  const auto lines = logged_take_stats();
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_TRUE(ends_with(lines[0], " sub_waited=0 wait_total_us=0 wait_max_us=0 wait_timeouts=0"))
    << "the ros2_lf_take_stats line changed for a program without skip debt: " << lines[0];
  EXPECT_EQ(
    lines[1], "ros2_lf_take_stats_topic: topic=/take_debt_test/stats_lines skipped=1 waited=0"
    " wait_total_us=0 wait_max_us=0 timeouts=0")
    << "the ros2_lf_take_stats_topic line changed for a program without skip debt";
}

#ifdef ROS2_LF_TAKE_DEBT
TEST_F(TakeDebtTest, TakeStatsLinesCarryTheDebtCounters)
{
  make_pair("/take_debt_test/stats_debt", 10);
  publish({0});
  EXPECT_EQ(take(1), 0);
  EXPECT_EQ(take(1), -1);
  publish({1, 2});
  EXPECT_EQ(take(1), 2);
  const auto lines = logged_take_stats();
  ASSERT_EQ(lines.size(), 2u);
  // The miss on a known count polled to the take timeout, so
  // the poll counters follow the debt counter.
  EXPECT_NE(lines[0].find(" wait_timeouts=0 late_dropped=1 poll_timeouts=1 poll_timeout_us="),
    std::string::npos) << lines[0];
  EXPECT_NE(lines[1].find(" timeouts=0 late_dropped=1 poll_timeouts=1 poll_timeout_us="),
    std::string::npos) << lines[1];
}
#endif

// The fast-mode poll timeouts follow the existing fields, so the
// rq3.py regexes for `wait_timeouts=` and `timeouts=` still read block timeouts.
TEST_F(TakeDebtTest, TakeStatsLinesCarryThePollTimeouts)
{
  make_pair("/take_debt_test/stats_poll", 10);
  ros2_lf_binding::set_lf_fast_for_test(true);
  EXPECT_EQ(take(1), -1);
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  const auto lines = logged_take_stats();
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_NE(lines[0].find(" wait_timeouts=0 poll_timeouts=1 poll_timeout_us="), std::string::npos)
    << lines[0];
  EXPECT_NE(lines[1].find(" timeouts=0 poll_timeouts=1 poll_timeout_us="), std::string::npos)
    << lines[1];
}

// ── Count link in real time ────────────────────────────────────
//
// On a count link the LF link carries the per-tag count and the data travels
// over DDS. The RTI grants the tag over TCP as soon as the writer's federate
// completes it; the sample itself is still on the UDP loopback, placed by the
// reader's receive thread, and under host load the grant wins the race. In
// real time the take did not wait, so the counted sample was dropped as late
// and reported lost, and the program's input depended on host scheduling
// (seen in a per-node brake_fusion federation). A trigger that knows its
// count waits for it in every mode, bounded by the take timeout.

namespace
{
/// The take warnings logged while `f` runs.
template<typename F>
std::vector<std::string> warnings_while(F && f)
{
  g_logged.clear();
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(capture_log);
  f();
  rcutils_logging_set_output_handler(previous);
  std::vector<std::string> lines;
  for (const auto & l : g_logged) {
    if (l.find("take_with_mode") != std::string::npos) {
      lines.push_back(l);
    }
  }
  return lines;
}
}  // namespace

// The skip debt of a reader is capped at its depth (more late
// samples than it holds cannot come back). A miss past the cap is not owed, so
// its sample, if it comes late, is delivered one tag late. Before the fix
// nothing counted such a miss; now take_stats does and the shutdown summary
// warns.
TEST_F(TakeDebtTest, AMissPastTheDebtCapIsNamedInTheRunSummary)
{
  make_pair("/take_debt_test/debt_cap", 2);
  timeout_ms_ = 10;
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(take(1), -1) << "nothing was published, yet a sample was delivered";
  }
  std::string topic_line;
  for (const auto & l : logged_take_stats()) {
    if (l.find("ros2_lf_take_stats_topic: topic=" + topic_ + " ") != std::string::npos) {
      topic_line = l;
    }
  }
  EXPECT_NE(topic_line.find(" debt_capped=1"), std::string::npos)
    << "3 misses on a depth-2 reader, the third past the debt cap, but the run summary does "
    "not count it: " << topic_line;
  const auto warned = warnings_while([] {take_stats_log_summary("shutdown");});
  bool named = false;
  for (const auto & w : warned) {
    named = named || w.find("1 miss(es) were not owed") != std::string::npos;
  }
  EXPECT_TRUE(named) << "the shutdown summary does not warn that a miss was not owed";
}

TEST_F(TakeDebtTest, RealTimeWaitsForTheCountedSample)
{
  make_pair("/take_debt_test/real_time_wait", 10);
  ros2_lf_binding::set_lf_fast_for_test(false);
  std::thread late([this] {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = 7;
      pub_->publish(m);
    });
  int got = -2;
  const auto warned = warnings_while([&] {got = take(1);});
  late.join();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(got, 7)
    << "real time: the counted sample arrived 30 ms after the tag and the take skipped the "
    "reaction instead of waiting for it"
    << (warned.empty() ? "" : "; logged: " + warned.front());
  EXPECT_TRUE(warned.empty()) << "the take warned on a sample it knew was owed: "
                              << warned.front();
  EXPECT_EQ(snap.skipped, 0u);
  EXPECT_EQ(snap.waited, 1u);
  EXPECT_GT(snap.wait_total_ns, 0u);
  EXPECT_EQ(reported_, 0u);
  // The next trigger delivers its own sample: nothing is one tag late.
  publish({8});
  EXPECT_EQ(take(1), 8);
  const auto after = take_stats_snapshot();
  EXPECT_EQ(after.late_dropped, 0u);
  EXPECT_EQ(after.poll_timeouts, 0u) << "a sample that came in time is no poll timeout";
}

TEST_F(TakeDebtTest, RealTimeMissAfterTheTimeoutStillOwesTheSample)
{
  make_pair("/take_debt_test/real_time_timeout", 10);
  ros2_lf_binding::set_lf_fast_for_test(false);
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(take(1), -1) << "nothing was published, yet a sample was delivered";
  const auto waited_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
    .count();
  EXPECT_GE(waited_ms, 100)
    << "real time: the miss was declared before the take timeout";
  // The owed sample comes late, with the next trigger's own: the debt rule
  // drops the late one as before.
  publish({1, 2});
  EXPECT_EQ(take(1), 2);
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 1u);
  EXPECT_EQ(snap.late_dropped, 1u);
  EXPECT_EQ(snap.poll_timeouts, 1u);
  EXPECT_EQ(reported_, 1u);
}

TEST_F(TakeDebtTest, RealTimeUnknownWriteCountDoesNotWait)
{
  make_pair("/take_debt_test/real_time_unknown", 10);
  ros2_lf_binding::set_lf_fast_for_test(false);
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(take(0), -1);
  const auto waited_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
    .count();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_LT(waited_ms, 50) << "a stub trigger owes nothing and must not wait";
  EXPECT_EQ(take_stats_snapshot().skipped, 1u);
  EXPECT_EQ(take_stats_snapshot().poll_timeouts, 0u);
}

// ── Tag deadline, unknown count, first-sample overflow ─────
//
// Before the fix: (a) the take timeout T ran from the take's own
// start, so a take that ran late accepted a sample later than tag + T with no
// report; (b) a federate's take with an unknown write count did not wait and
// skipped silently; (c) a reader overflow before a writer's first take was
// taken as the baseline and never reported. The owner's rule (2026-11-02): a
// message later than T counts as lost and is reported.

namespace
{
int64_t realtime_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

/// Real time at tag `tag_ns` (CLOCK_REALTIME) while it lives.
struct RealTimeTag
{
  explicit RealTimeTag(int64_t tag_ns)
  {
    ros2_lf_binding::set_lf_fast_for_test(false);
    ros2_lf_binding::set_lf_tag_for_test(std::make_pair(tag_ns, 0u));
  }
  ~RealTimeTag()
  {
    ros2_lf_binding::set_lf_tag_for_test(std::nullopt);
    ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
    ros2_lf_binding::corr_rt::set_federated(false);
  }
};
}  // namespace

TEST_F(TakeDebtTest, TakeTimeoutRunsFromTheTagNotFromTheTake)
{
  make_pair("/take_deadline/from_tag", 10);
  {
    // The take runs 300 ms after its tag, T = 100 ms: the deadline is past.
    RealTimeTag at(realtime_now_ns() - 300'000'000);
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_EQ(take(1), -1);
    const auto waited_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - t0).count();
    EXPECT_LT(waited_ms, 50)
      << "the take waited " << waited_ms << " ms although tag + T had passed 200 ms ago: T ran "
      "from the take's start, not from the tag";
  }
  // The owed sample of that miss: drop it with the next trigger's own.
  publish({1, 2});
  EXPECT_EQ(take(1), 2);
  EXPECT_EQ(take_stats_snapshot().after_deadline, 0u)
    << "outside an LF tag no arrival is judged against a deadline";
}

TEST_F(TakeDebtTest, SampleReceivedAfterTagPlusTimeoutIsDroppedAndReported)
{
  make_pair("/take_deadline/late_arrival", 10);
  publish({5});  // received now
  std::vector<std::string> warned;
  int got = -2;
  {
    // publish() lets it land for 200 ms. Its trigger's tag is 500 ms back,
    // T = 100 ms: it came about 200 ms after tag + T.
    RealTimeTag at(realtime_now_ns() - 500'000'000);
    warned = warnings_while([&] {got = take(1);});
  }
  EXPECT_EQ(got, -1)
    << "a sample received 200 ms after tag + take_timeout_ms was delivered as on time; by the "
    "owner's rule it is lost and reported";
  EXPECT_EQ(reported_, 1u) << "the late sample did not reach the message_lost report";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.after_deadline, 1u);
  EXPECT_EQ(snap.late_dropped, 1u);
  ASSERT_FALSE(warned.empty());
  EXPECT_NE(warned.front().find("after tag + take_timeout_ms"), std::string::npos)
    << warned.front();
  // It settled its own trigger: no debt, so the next trigger keeps its sample.
  publish({6});
  {
    RealTimeTag at(realtime_now_ns());
    EXPECT_EQ(take(1), 6) << "an on-time sample after a late one must be delivered";
  }
  EXPECT_EQ(take_stats_snapshot().late_dropped, 1u);
}

TEST_F(TakeDebtTest, BlockModeDropsASampleReceivedAfterTagPlusTimeout)
{
  make_pair("/take_deadline/block_late", 10);
  publish({9});
  rclcpp::MessageInfo info;
  rosgraph_msgs::msg::Clock m;
  uint64_t reported = 0;
  bool taken = true;
  {
    RealTimeTag at(realtime_now_ns() - 500'000'000);  // received ~200 ms after tag + T
    taken = take_with_mode(*sub_, &m, info, TakeMode::Block, 100, topic_, 1, &reported);
  }
  EXPECT_FALSE(taken) << "block mode delivered a sample received after tag + take_timeout_ms";
  EXPECT_EQ(reported, 1u);
  EXPECT_EQ(take_stats_snapshot().after_deadline, 1u);
}

TEST_F(TakeDebtTest, FederateUnknownWriteCountWaitsForTheTagDeadline)
{
  make_pair("/take_deadline/unknown_fed", 10);
  int got = -2;
  {
    RealTimeTag at(realtime_now_ns());
    ros2_lf_binding::corr_rt::set_federated(true);
    std::thread late([this] {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        rosgraph_msgs::msg::Clock m;
        m.clock.sec = 7;
        pub_->publish(m);
      });
    got = take(0);
    late.join();
  }
  EXPECT_EQ(got, 7)
    << "a federate's unknown-count take skipped a sample that arrived 30 ms after its tag, "
    "within T: the program's input depended on host scheduling";
  EXPECT_EQ(take_stats_snapshot().skipped, 0u);
  // Nothing comes: the miss is counted and warned, never silent.
  std::vector<std::string> warned;
  {
    RealTimeTag at(realtime_now_ns());
    ros2_lf_binding::corr_rt::set_federated(true);
    warned = warnings_while([&] {got = take(0);});
  }
  EXPECT_EQ(got, -1);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.unknown_missed, 1u)
    << "a federate's unknown-count miss was counted only as skipped, with no warning";
  ASSERT_FALSE(warned.empty()) << "a federate's unknown-count miss was silent";
  EXPECT_NE(warned.front().find("unknown write count"), std::string::npos) << warned.front();
  EXPECT_EQ(reported_, 0u) << "an unknown-count miss may be no write: it is not reported lost";
}

TEST_F(TakeDebtTest, OverflowBeforeTheFirstTakeOfAStartWriterIsReported)
{
  make_pair("/take_deadline/first_overflow", 10);
  wait_publishers(1);
  std::vector<std::array<uint8_t, 16>> gids;
  for (const auto & info : node_->get_publishers_info_by_topic(topic_)) {
    std::array<uint8_t, 16> gid{};
    std::copy_n(info.endpoint_gid().begin(), gid.size(), gid.begin());
    gids.push_back(gid);
  }
  ASSERT_EQ(gids.size(), 1u);
  ros2_lf_binding::take_note_start_writers(*sub_, gids);
  // 30 publishes before any take: the KeepLast(10) reader keeps 21 .. 30.
  publish_range(1, 30);
  ASSERT_EQ(take(1), 21);
  EXPECT_EQ(reported_, 20u)
    << "a writer seen before the first tag overflowed the KeepLast(10) reader before its first "
    "take, 20 samples replaced, reported lost = " << reported_
    << ": the first sample was taken as the baseline";
  EXPECT_EQ(take_stats_snapshot().reader_lost, 20u);
}

// ── Reader overflow ────────────────────────────────────────────
//
// A reliable KeepLast reader that is not serviced replaces its oldest sample
// when it is full, and the middleware raises no message_lost for the replaced
// ones (Fast DDS, measured).
// brake_fusion's sensors read /sim/state through a
// KeepLast(10) reader on a legacy edge, and a sensor whose executor stalled
// for more than 10 plant steps silently skipped plant states: no late drop,
// no lost event, and the stop moved (loaded depth-10 stall runs, 10 of 10).
// The binding counts the samples between the last taken publication number of
// a writer and the next one taken, and reports them as lost.

TEST_F(TakeDebtTest, ReaderOverflowIsReportedAsLost)
{
  make_pair("/take_debt/reader_overflow", 10);
  publish({1});
  ASSERT_EQ(take(1), 1);  // the writer's baseline: publication 1 taken
  // 30 more publishes with no take between them: the KeepLast(10) reader
  // keeps publications 22 .. 31 and replaced 2 .. 21.
  publish_range(2, 31);
  reported_ = 0;
  ASSERT_EQ(take(1), 22);
  EXPECT_EQ(reported_, 20u)
    << "31 samples published into a KeepLast(10) reader, 20 replaced before the take, "
    << "reported lost = " << reported_ << ": the loss is silent";
#ifdef ROS2_LF_READER_GAP
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.reader_lost, 20u);
  ASSERT_EQ(snap.topics.count(topic_), 1u);
  EXPECT_EQ(snap.topics.at(topic_).reader_lost, 20u);
  EXPECT_EQ(snap.topics.at(topic_).late_dropped, 0u);
#endif
  // The takes that follow are gap free: 23 .. 31, nothing more reported.
  reported_ = 0;
  for (int id = 23; id <= 31; ++id) {
    ASSERT_EQ(take(1), id);
  }
  EXPECT_EQ(reported_, 0u);
}

TEST_F(TakeDebtTest, ReaderOverflowCountsPerWriter)
{
  // Two writers interleaved: each one's publication numbers are contiguous
  // on their own, so a take order that alternates between them is no gap,
  // and a second writer's first sample sets its own baseline.
  make_pair("/take_debt/reader_overflow_two_writers", 10);
  auto other = second_publisher();
  wait_publishers(2);
  publish({1});
  ASSERT_EQ(take(1), 1);
  send(other, {101});
  ASSERT_EQ(take(1), 101);
  publish({2});
  send(other, {102});
  publish({3});
  ASSERT_EQ(take(1), 2);
  ASSERT_EQ(take(1), 102);
  ASSERT_EQ(take(1), 3);
  EXPECT_EQ(reported_, 0u);
#ifdef ROS2_LF_READER_GAP
  EXPECT_EQ(take_stats_snapshot().reader_lost, 0u);
#endif
}

// Review of the fix (gpt-6-sol): on a best-effort reader a sample lost
// on the wire is also a DDS message_lost event. Could the binding count a
// loss DDS already reported? In rcllf no physical QoS event is ever executed:
// the ingress takes every ready event of an admitted subscription and drops
// it (ingress.cpp take_qos_events), the legacy and tag take paths call
// note_sequence, the corr take paths do not (a corr edge's loss is the MISSING
// ordinal), so a lost sample reaches the user's message_lost handler from one
// source whatever the reliability. Run evidence: one radar datagram dropped on
// the wire of a per-node brake_fusion federation, one report.
// In-process the test shows the other half: for both reliabilities the
// replacement in a full KeepLast reader is silent in DDS (the event's count,
// taken the way the ingress takes it, stays 0 and its callback never ran) and
// the binding declares the replaced samples exactly once.
TEST_F(TakeDebtTest, ReaderOverflowIsDeclaredOnceForEitherReliability)
{
  for (const bool best_effort : {true, false}) {
    SCOPED_TRACE(best_effort ? "best effort reader" : "reliable reader");
    uint64_t dds_executed = 0;
    rclcpp::SubscriptionOptions options;
    options.event_callbacks.message_lost_callback =
      [&dds_executed](rclcpp::QOSMessageLostInfo &) {++dds_executed;};
    make_pair(
      std::string("/take_debt/overflow_once_") + (best_effort ? "be" : "rel"), 10, best_effort,
      options);
    reported_ = 0;
    publish({1});
    ASSERT_EQ(take(1), 1);
    publish_range(2, 31);  // the KeepLast(10) reader keeps 22 .. 31
    // DDS's own account of the same reader, taken as the ingress takes it:
    // a replacement in the history is no SAMPLE_LOST. On the
    // best-effort pair a datagram lost on the local wire would be one, and
    // the gap would then be partly wire loss: that run proves nothing here.
    const auto & handlers = sub_->get_event_handlers();
    const auto it = handlers.find(RCL_SUBSCRIPTION_MESSAGE_LOST);
    ASSERT_NE(it, handlers.end()) << "no message_lost handler on the subscription";
    const auto data = it->second->take_data();
    ASSERT_TRUE(data) << "the message_lost event could not be taken";
    const auto & dds = *std::static_pointer_cast<rclcpp::QOSMessageLostInfo>(data);
    if (best_effort && dds.total_count != 0) {
      GTEST_SKIP() << "the best-effort pair lost " << dds.total_count
                   << " sample(s) on the local wire; the replacement case is inconclusive";
    }
    EXPECT_EQ(dds.total_count, 0)
      << "DDS reported " << dds.total_count << " lost sample(s) for the replacement: the "
      << "binding's count would be a second report if the event were ever executed";
    ASSERT_EQ(take(1), 22);
    EXPECT_EQ(reported_, 20u) << "the 20 replaced samples were not declared exactly once";
    for (int id = 23; id <= 31; ++id) {
      ASSERT_EQ(take(1), id);
    }
    EXPECT_EQ(reported_, 20u);
    EXPECT_EQ(dds_executed, 0u) << "a DDS message_lost event ran the user's handler";
  }
}

// The content filter can change after the first take (set_content_filter is
// public; a reaction may call it), so the filtered state is read at every
// take: while a filter is on, the holes it leaves in a writer's numbers are
// by design and nothing is counted; when it changes, the recorded numbers
// mean nothing any more and the next sample of each writer is a new baseline.
// rmw_fastrtps clears a filter created with the
// subscription on an empty expression; an rmw that cannot skips the case.
TEST_F(TakeDebtTest, ContentFilterChangeResetsTheGapBaseline)
{
  rclcpp::SubscriptionOptions options;
  options.content_filter_options.filter_expression = "clock.nanosec = 0";
  make_pair("/take_debt/cft_change", 10, false, options);
  ASSERT_TRUE(sub_->is_cft_enabled()) << "the rmw has no content filter";
  try {
    sub_->set_content_filter("");
  } catch (const std::exception & e) {
    GTEST_SKIP() << "this rmw cannot clear a content filter: " << e.what();
  }
  if (sub_->is_cft_enabled()) {
    GTEST_SKIP() << "this rmw keeps the content filter enabled after clearing it";
  }
  // Unfiltered: replaced samples are declared.
  publish({1});
  ASSERT_EQ(take(1), 1);
  publish_range(2, 31);
  ASSERT_EQ(take(1), 22);
  EXPECT_EQ(reported_, 20u);
  for (int id = 23; id <= 31; ++id) {
    ASSERT_EQ(take(1), id);
  }
  // Filter on after the first take: its holes are not losses.
  sub_->set_content_filter("clock.nanosec = 0");
  ASSERT_TRUE(sub_->is_cft_enabled());
  publish_filtered({32, 33});
  publish({34});
  ASSERT_EQ(take(1), 34);
  EXPECT_EQ(reported_, 20u) << "the holes of a filter set after the first take were declared lost";
  // Filter off again: the first sample is a baseline, not a gap after 31.
  sub_->set_content_filter("");
  ASSERT_FALSE(sub_->is_cft_enabled());
  publish({35});
  ASSERT_EQ(take(1), 35);
  publish({36});
  ASSERT_EQ(take(1), 36);
  EXPECT_EQ(reported_, 20u)
    << "the samples a filter rejected were declared lost after it was cleared";
#ifdef ROS2_LF_READER_GAP
  EXPECT_EQ(take_stats_snapshot().topics.at(topic_).reader_lost, 20u);
#endif
}

#ifdef ROS2_LF_TAKE_BY_TAG
// A burst above the reader depth at one tag. The reader keeps
// the newest 10 of 15 writes; the gap at the first take declares the 5
// replaced ones lost, and the takes of their records end at once
// instead of each polling to the take timeout (fast mode: 5 x 100 ms).
TEST_F(DropByTagTest, ReplacedSamplesOfOneTriggerCostNoPollEach)
{
  make_pair("/drop_by_tag/burst_overflow", 10);
  ros2_lf_binding::take_note_start_writers(*sub_, {gid_of(pub_)});
  for (int id = 1; id <= 15; ++id) {
    write(pub_, id);
  }
  settle();
  ros2_lf_binding::set_lf_fast_for_test(true);
  const auto t0 = std::chrono::steady_clock::now();
  Ids got;
  const auto warned = warnings_while([&] {got = trigger(15);});
  const auto ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
    .count();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_EQ(got, Ids({6, 7, 8, 9, 10, 11, 12, 13, 14, 15}));
  EXPECT_EQ(reported_, 5u) << "the 5 replaced samples were not reported as lost at their tag";
  EXPECT_LT(ms, 100)
    << "the 5 replaced samples cost a poll to the take timeout each (" << ms
    << " ms for one trigger)";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 5u);
  EXPECT_EQ(snap.poll_timeouts, 0u) << "a replaced sample was polled for";
  EXPECT_EQ(snap.late_dropped, 0u);
  EXPECT_EQ(snap.topics.at(topic_).reader_lost, 5u);
  for (const auto & w : warned) {
    EXPECT_EQ(w.find("no sample for a trigger"), std::string::npos)
      << "a replaced sample was declared a miss: " << w;
  }
  EXPECT_EQ(warned.size(), 1u) << "the gap WARN alone declares the loss";
  // The next trigger delivers its own sample at once.
  tl::on_publish(topic_, true, true, gid_of(pub_), ++seq_[pub_.get()]);
  send_one(pub_, 16);
  settle();
  EXPECT_EQ(trigger(1), Ids{16});
  EXPECT_EQ(reported_, 5u);
}

// On the count rule (take_with_mode): the same burst, the same
// outcome, and no debt is owed for the replaced samples, so the next
// trigger's sample is neither waited for nor dropped as late.
TEST_F(TakeDebtTest, FastModeReplacedSamplesOweNoDebtAndNoPoll)
{
  make_pair("/take_mode_test/burst_overflow", 10);
  ros2_lf_binding::take_note_start_writers(*sub_, {gid_of(pub_)});
  publish_range(1, 15);
  ros2_lf_binding::set_lf_fast_for_test(true);
  const auto t0 = std::chrono::steady_clock::now();
  Ids got;
  const auto warned = warnings_while(
    [&] {
      for (int i = 15; i >= 1; --i) {
        got.push_back(take(i));
      }
    });
  const auto ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
    .count();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_EQ(got, Ids({6, 7, 8, 9, 10, 11, 12, 13, 14, 15, -1, -1, -1, -1, -1}));
  EXPECT_EQ(reported_, 5u) << "the 5 replaced samples were not reported as lost at their tag";
  EXPECT_LT(ms, 100)
    << "the 5 replaced samples cost a poll to the take timeout each (" << ms
    << " ms for one trigger)";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 5u);
  EXPECT_EQ(snap.poll_timeouts, 0u) << "a replaced sample was polled for";
  for (const auto & w : warned) {
    EXPECT_EQ(w.find("no sample for a trigger"), std::string::npos)
      << "a replaced sample was declared a miss: " << w;
  }
  EXPECT_EQ(warned.size(), 1u) << "the gap WARN alone declares the loss";
  publish({16});
  EXPECT_EQ(take(1), 16) << "the replaced samples left a debt";
  EXPECT_EQ(take_stats_snapshot().late_dropped, 0u);
  EXPECT_EQ(reported_, 5u);
}

// The tag link: the record of a cross-federate write arrives
// over the LF link ahead of its DDS sample, so in real time too a recorded
// write's empty reader is a sample on its way, not a miss (k3assigned per-node
// brake_fusion, controller on /fused/range at tag 490 ms once the fusion
// federate waited for its own count-link samples).
TEST_F(DropByTagTest, RealTimeWaitsForTheRecordedWritesSample)
{
  make_pair("/drop_by_tag/real_time_wait", 10);
  ros2_lf_binding::set_lf_fast_for_test(false);
  tl::on_publish(topic_, true, true, gid_of(pub_), ++seq_[pub_.get()]);
  std::thread late([this] {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      send_one(pub_, 5);
    });
  Ids got;
  const auto warned = warnings_while([&] {got = trigger(1);});
  late.join();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_EQ(got, Ids{5})
    << "real time: the recorded write's sample arrived 30 ms after the tag and the take "
    "skipped the reaction instead of waiting for it"
    << (warned.empty() ? "" : "; logged: " + warned.front());
  EXPECT_TRUE(warned.empty()) << "the take warned on a sample it knew was owed: "
                              << warned.front();
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 0u);
  EXPECT_EQ(snap.waited, 1u);
  EXPECT_EQ(snap.poll_timeouts, 0u);
  EXPECT_EQ(reported_, 0u);
}

class XfedTagTest : public DropByTagTest
{
protected:
  void make_link(const std::string & topic)
  {
    make_pair(topic, 10);
    wlog_ = topic + "#writer_process";
    rwriter(pub_);
  }

  /// A publisher of the writer federate: the gate registered it at its
  /// creation, and every link message announces it.
  void rwriter(const Pub & p)
  {
#ifdef RCLLF_XTAG_WRITERS
    tl::on_writer(wlog_, gid_of(p));
#else
    (void)p;
#endif
  }

  void rwrite(const Pub & p, int id)
  {
    tl::on_publish(wlog_, true, true, gid_of(p), ++seq_[p.get()]);
    send_one(p, id);
  }

  void rclaim() {tl::on_claim(wlog_);}

  void routside(const Pub & p, int id)
  {
    tl::on_publish(wlog_, false, true, gid_of(p), ++seq_[p.get()]);
    send_one(p, id);
  }

#ifdef RCLLF_XTAG_MAGIC
  /// The writer federate's pack on `link` at a trigger of `k` writes.
  rcllf_xtag_t pack(int k, const char * link = "data")
  {
    rcllf_xtag_t x;
    ros2_lf_xtag_pack(wlog_.c_str(), link, k, &x);
    return x;
  }

  /// The reader federate's import, then the trigger as reaction_dispatch.cpp runs it.
  Ids arrive(const rcllf_xtag_t & x)
  {
    const int k = ros2_lf_xtag_import(topic_.c_str(), "w.out -> r.in", &x);
    return dispatch(k);
  }

  Ids link(int k) {return arrive(pack(k));}
#else
  Ids link(int k) {return dispatch(k);}
#endif

  std::string wlog_;
};

// The cross-federate lone_late case: on the count rule the lone late ID 1 is
// delivered one tag late; with the link it is dropped and reported once.
TEST_F(XfedTagTest, CrossFederateLoneLateSampleIsDroppedNotDeliveredLate)
{
  make_link("/xfed_tag/lone_late");
  rwrite(pub_, 0);
  settle();
  EXPECT_EQ(link(1), Ids{0});
  rclaim();  // 1 is late
  settle();
  EXPECT_EQ(link(1), Ids{});
  routside(pub_, 1);
  rclaim();  // 2 is late too: 1 is alone at tag 2
  settle();
  EXPECT_EQ(link(1), Ids{}) << "the lone late ID 1 was delivered one tag late";
  routside(pub_, 2);
  rwrite(pub_, 3);
  settle();
  EXPECT_EQ(link(1), Ids{3}) << "tag 3 did not deliver only its own ID 3";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.late_dropped, 2u) << "late samples dropped";
  EXPECT_EQ(reported_, 2u) << "late samples reported to message_lost";
  EXPECT_EQ(snap.untagged, 0u);
}

// late_next_on_time across federates: the late 1 arrives with the on-time 2.
TEST_F(XfedTagTest, CrossFederateLateSampleBeforeAnOnTimeOneIsDropped)
{
  make_link("/xfed_tag/late_next");
  rwrite(pub_, 0);
  settle();
  EXPECT_EQ(link(1), Ids{0});
  rclaim();
  settle();
  EXPECT_EQ(link(1), Ids{});
  routside(pub_, 1);
  rwrite(pub_, 2);
  settle();
  EXPECT_EQ(link(1), Ids{2}) << "tag 2 delivered the late ID 1";
  EXPECT_EQ(reported_, 1u) << "late samples reported to message_lost";
  EXPECT_EQ(take_stats_snapshot().late_dropped, 1u);
}

#ifdef RCLLF_XTAG_MAGIC
// A sample of the next trigger can be taken before that trigger's events
// arrive: it is held, not delivered early as untagged.
TEST_F(XfedTagTest, SampleAheadOfItsEventsIsHeldForItsTrigger)
{
  make_link("/xfed_tag/ahead");
  rwrite(pub_, 0);
  const auto x0 = pack(1);
  rwrite(pub_, 1);
  const auto x1 = pack(1);
  settle();
  EXPECT_EQ(arrive(x0), Ids{0}) << "ID 1 of the next trigger was delivered early";
  EXPECT_EQ(arrive(x1), Ids{1});
  EXPECT_EQ(take_stats_snapshot().untagged, 0u);
  EXPECT_EQ(reported_, 0u);
}

// An unclaimed publish outside any reaction is untagged: delivered at the
// first take after its writer's events cover it, in addition.
TEST_F(XfedTagTest, UntaggedRemoteSampleIsDeliveredInAddition)
{
  make_link("/xfed_tag/untagged");
  rwrite(pub_, 0);
  settle();
  EXPECT_EQ(link(1), Ids{0});
  routside(pub_, 50);
  routside(pub_, 51);  // merged with 50 in the journal: both untagged
  rwrite(pub_, 1);
  settle();
  EXPECT_EQ(link(1), (Ids{50, 51, 1}));
  EXPECT_EQ(take_stats_snapshot().untagged, 2u);
  EXPECT_EQ(reported_, 0u);
}

// Two boundary ports of one link apply the same events once.
TEST_F(XfedTagTest, SameEventsImportedTwiceApplyOnce)
{
  make_link("/xfed_tag/twice");
  rwrite(pub_, 0);
  const auto x = pack(1);
  settle();
  EXPECT_EQ(ros2_lf_xtag_import(topic_.c_str(), "w.out -> r2.in", &x), 1);
  EXPECT_EQ(arrive(x), Ids{0});
  rwrite(pub_, 1);
  settle();
  EXPECT_EQ(link(1), Ids{1});
}

// The link's message carries at most RCLLF_XTAG_MAX events and
// RCLLF_XTAG_WRITERS writers (fixed sizes of an LF port struct). When the
// reader cannot apply the writer's events (more events than one message
// carries, a lost message, more writers than the message names, a restarted
// writer), tag-faithful delivery is no longer possible. Before the fix the
// reader warned once and fell back to the count rule, which may deliver a
// sample one tag late; now the run ends with exit code 3 and says why.
TEST_F(XfedTagTest, AnOverflowedLinkEndsTheRun)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
  {
    make_link("/xfed_tag/overflow");
    tl::Gid other{};
    other.fill(0xEE);
    for (int i = 0; i < RCLLF_XTAG_MAX + 1; ++i) {
      rclaim();
      tl::on_publish(wlog_, false, true, other, static_cast<uint64_t>(i + 1));  // fills it
    }
    rwrite(pub_, 0);
    const auto x = pack(RCLLF_XTAG_MAX + 2);
    if (x.overflow != 1u) {
      std::fprintf(stderr, "the message did not overflow\n");
      std::_Exit(4);
    }
    ros2_lf_xtag_import(topic_.c_str(), "w.out -> r.in", &x);
    std::fprintf(stderr, "the reader went on with the count rule\n");
    std::_Exit(0);
  }, ::testing::ExitedWithCode(3),
    "tag fidelity lost.*more than " + std::to_string(RCLLF_XTAG_MAX) + " since the link's last");
}

TEST_F(XfedTagTest, ALostLinkMessageEndsTheRun)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
  {
    make_link("/xfed_tag/gap");
    const std::string gap_topic = "/xfed_tag/gap#reader";
    tl::on_publish(wlog_ + "2", true, true, gid_of(pub_), 1);
    rcllf_xtag_t y1;
    ros2_lf_xtag_pack((wlog_ + "2").c_str(), "data", 1, &y1);  // never arrives
    tl::on_publish(wlog_ + "2", true, true, gid_of(pub_), 2);
    rcllf_xtag_t y2;
    ros2_lf_xtag_pack((wlog_ + "2").c_str(), "data", 1, &y2);
    ros2_lf_xtag_import(gap_topic.c_str(), "w.out -> r.in", &y2);
    std::fprintf(stderr, "a gap in the events was not fatal\n");
    std::_Exit(0);
  }, ::testing::ExitedWithCode(3), "tag fidelity lost.*did not all arrive");
}

// The fatal end flushed only stderr before std::_Exit,
// so the lines a node had written to a redirected stdout (a file or a launch
// pipe: fully buffered) were lost, also the last deliveries before the fatal
// message. The child here sends stdout to a fully buffered file, prints a
// delivery line, then imports a link message after a lost one.
TEST_F(XfedTagTest, AFatalLinkEndKeepsTheBufferedStdoutLines)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  // One file per test process: the parent names it after its
  // pid and hands the name to the re-executed threadsafe child through the
  // environment, so concurrent runs of this binary never share it.
  const char * kPathVar = "RCLLF_TEST_XTAG_FATAL_STDOUT";
  if (std::getenv(kPathVar) == nullptr) {
    const std::string own = ::testing::TempDir() + "rcllf_xtag_fatal_stdout_" +
      std::to_string(::getpid()) + ".txt";
    ::setenv(kPathVar, own.c_str(), 0);
  }
  const std::string path = std::getenv(kPathVar);
  const std::string line = "TSR delivered v=41 before the fatal link end";
  std::remove(path.c_str());
  EXPECT_EXIT(
  {
    make_link("/xfed_tag/fatal_stdout");
    if (std::freopen(path.c_str(), "w", stdout) == nullptr) {
      std::fprintf(stderr, "cannot redirect stdout\n");
      std::_Exit(4);
    }
    std::setvbuf(stdout, nullptr, _IOFBF, 1 << 16);
    std::printf("%s\n", line.c_str());
    const std::string gap_topic = "/xfed_tag/fatal_stdout#reader";
    tl::on_publish(wlog_ + "2", true, true, gid_of(pub_), 1);
    rcllf_xtag_t y1;
    ros2_lf_xtag_pack((wlog_ + "2").c_str(), "data", 1, &y1);  // never arrives
    tl::on_publish(wlog_ + "2", true, true, gid_of(pub_), 2);
    rcllf_xtag_t y2;
    ros2_lf_xtag_pack((wlog_ + "2").c_str(), "data", 1, &y2);
    ros2_lf_xtag_import(gap_topic.c_str(), "w.out -> r.in", &y2);
    std::fprintf(stderr, "a gap in the events was not fatal\n");
    std::_Exit(0);
  }, ::testing::ExitedWithCode(3), "tag fidelity lost.*did not all arrive");
  std::ifstream in(path);
  const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
  EXPECT_NE(text.find(line), std::string::npos) <<
    "the line written to the redirected stdout before the fatal link end is missing (the "
    "exit dropped the buffered stdout); the file holds '" << text << "'";
  std::remove(path.c_str());
}

TEST_F(XfedTagTest, MoreWritersThanTheLinkNamesEndTheRun)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
  {
    make_link("/xfed_tag/writers");
    for (int i = 0; i <= RCLLF_XTAG_WRITERS; ++i) {
      tl::Gid w{};
      w.fill(static_cast<uint8_t>(0x10 + i));
      tl::on_writer(wlog_, w);  // one more publisher than writer[] holds
    }
    const auto x = pack(RCLLF_XTAG_WRITERS + 1);
    if (x.writers_more != 1u) {
      std::fprintf(stderr, "the message named every writer\n");
      std::_Exit(4);
    }
    ros2_lf_xtag_import(topic_.c_str(), "w.out -> r.in", &x);
    std::fprintf(stderr, "the reader went on with the count rule\n");
    std::_Exit(0);
  }, ::testing::ExitedWithCode(3),
    "tag fidelity lost.*more than " + std::to_string(RCLLF_XTAG_WRITERS) + " publishers");
}
// Regression: two publisher nodes of one federate leave on two
// links of one topic. Each link carries the events since its own last
// message, so the reader has them all whichever link it imports first, also
// after one link was silent for more events than one message carries.
TEST_F(XfedTagTest, TwoLinksOfOneTopicCarryTheirEventsInEitherOrder)
{
  make_link("/xfed_tag/two_links");
  auto b = second_publisher();
  wait_publishers(2);
  const auto sorted = [](Ids ids) {std::sort(ids.begin(), ids.end()); return ids;};
  rwrite(pub_, 0);
  rwrite(b, 1);
  const auto xa = pack(1, "data");
  const auto xb = pack(1, "pb_data");
  settle();
  ros2_lf_xtag_import(topic_.c_str(), "pb.data -> sub.data", &xb);
  ros2_lf_xtag_import(topic_.c_str(), "pa.data -> sub.data", &xa);
  EXPECT_FALSE(tl::broken(topic_)) << "the second link's message broke the reader's log";
  EXPECT_EQ(sorted(dispatch(2)), (Ids{0, 1}));
  for (int i = 2; i < RCLLF_XTAG_MAX + 4; ++i) {
    rwrite(pub_, i);
    settle();
    EXPECT_EQ(link(1), Ids{i});
  }
  rwrite(b, 100);
  const auto late = pack(1, "pb_data");
  EXPECT_EQ(late.overflow, 1u);
  settle();
  EXPECT_EQ(arrive(late), Ids{100});
  EXPECT_FALSE(tl::broken(topic_)) << "the silent link's message broke the reader's log";
  EXPECT_EQ(reported_, 0u);
  EXPECT_EQ(take_stats_snapshot().untagged, 0u);
}
// Review: the first sample of a remote writer can be taken before
// any event of that writer arrives. It is held for its trigger, not delivered
// as untagged at the take before.
TEST_F(XfedTagTest, FirstSampleOfAnUnseenRemoteWriterIsHeldForItsTrigger)
{
  make_link("/xfed_tag/unseen_first");
  rclaim();  // tag 1's write is late (a claim, no GID yet)
  const auto x1 = pack(1);
  rwrite(pub_, 1);  // the writer's first sample, of tag 2
  const auto x2 = pack(1);
  settle();
  EXPECT_EQ(arrive(x1), Ids{})
    << "the first remote sample (ID 1 of tag 2) was delivered at tag 1 as untagged";
  EXPECT_EQ(arrive(x2), Ids{1}) << "tag 2 did not deliver its own ID 1";
  EXPECT_EQ(take_stats_snapshot().untagged, 0u) << "the first remote sample counted as untagged";
}

// The same for a second publisher node of the writer federate: its first
// sample comes before the link brings its first event.
TEST_F(XfedTagTest, FirstSampleOfASecondRemotePublisherIsHeldForItsTrigger)
{
  make_link("/xfed_tag/unseen_second");
  auto b = second_publisher();
  rwriter(b);
  wait_publishers(2);
  rwrite(pub_, 0);
  const auto x0 = pack(1);
  rwrite(b, 1);  // b's first sample, of tag 2
  const auto x1 = pack(1);
  settle();
  EXPECT_EQ(arrive(x0), Ids{0})
    << "the second publisher's first sample (ID 1 of tag 2) was delivered at tag 1 as untagged";
  EXPECT_EQ(arrive(x1), Ids{1}) << "tag 2 did not deliver its own ID 1";
  EXPECT_EQ(take_stats_snapshot().untagged, 0u);
}

// Second review: a gated writer is told by its announced GID, not
// by how many triggers passed. The reader runs three triggers behind the
// writer, whose second publisher node's first sample (ID 100, of tag 4) is
// on the wire long before its events: it is held for tag 4, not delivered
// as untagged at the third trigger.
TEST_F(XfedTagTest, GatedWriterWhoseEventsComeAfterThreeTriggersIsPlacedByTag)
{
  make_link("/xfed_tag/gated_slow");
  auto b = second_publisher();
  rwriter(b);
  wait_publishers(2);
  const auto sorted = [](Ids ids) {std::sort(ids.begin(), ids.end()); return ids;};
  std::vector<rcllf_xtag_t> x;
  for (int i = 0; i < 3; ++i) {
    rwrite(pub_, i);
    x.push_back(pack(1));
  }
  rwrite(b, 100);
  rwrite(pub_, 3);
  x.push_back(pack(2));
  settle();
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(arrive(x[i]), Ids{i})
      << "trigger " << i + 1 << " did not deliver only its own ID " << i
      << " (the gated ID 100 of tag 4 delivered early as untagged)";
  }
  EXPECT_EQ(sorted(arrive(x[3])), (Ids{3, 100})) << "tag 4 did not deliver its own IDs 3, 100";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.untagged, 0u) << "the gated ID 100 counted as untagged";
  EXPECT_EQ(snap.unsettled, 0u);
  EXPECT_EQ(reported_, 0u);
}

// A writer outside the publish gate (a plain ROS node) is in no announced
// set: once the writer federate announced, its sample goes out untagged at
// the first take, with no further trigger.
TEST_F(XfedTagTest, PlainWriterSampleIsDeliveredAtTheFirstTakeAfterTheAnnouncement)
{
  make_link("/xfed_tag/plain_after");
  auto b = second_publisher();  // never announced
  wait_publishers(2);
  rwrite(pub_, 0);
  settle();
  EXPECT_EQ(link(1), Ids{0});
  send_one(b, 7);  // no tag log event
  rwrite(pub_, 1);
  settle();
  EXPECT_EQ(link(1), (Ids{7, 1})) << "the plain writer's ID 7 was not delivered at the first take";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.untagged, 1u);
  EXPECT_EQ(snap.unsettled, 0u);
  EXPECT_EQ(reported_, 0u);
}

// A plain sample that lands before the writer federate's announcement is
// held only until the announcement: the take of the announcing trigger
// delivers it.
TEST_F(XfedTagTest, PlainSampleBeforeTheAnnouncementIsDeliveredWhenItLands)
{
  make_link("/xfed_tag/plain_before");
  auto b = second_publisher();  // never announced
  wait_publishers(2);
#ifdef RCLLF_XTAG_WRITERS
  ros2_lf_xtag_expect(topic_.c_str(), 1);  // the receiving federate's startup
  EXPECT_EQ(tl::writer(topic_, gid_of(b)), tl::Writer::kUnknown)
    << "a writer was classified before any announcement arrived";
#endif
  send_one(b, 7);  // no tag log event
  rwrite(pub_, 0);
  settle();
  EXPECT_EQ(link(1), (Ids{7, 0}))
    << "the plain writer's ID 7 was not delivered with the announcing trigger";
#ifdef RCLLF_XTAG_WRITERS
  EXPECT_EQ(tl::writer(topic_, gid_of(b)), tl::Writer::kPlain);
  EXPECT_EQ(tl::writer(topic_, gid_of(pub_)), tl::Writer::kGated);
#endif
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.untagged, 1u);
  EXPECT_EQ(snap.unsettled, 0u);
}

#ifdef RCLLF_XTAG_WRITERS
// A publisher the writer federate created after its earlier messages: the
// reader took its sample for a plain writer's. The later announcement makes
// that visible (one WARN at the import), and its samples are gated from then on.
TEST_F(XfedTagTest, PublisherAnnouncedAfterItsSampleWentOutPlainIsReported)
{
  make_link("/xfed_tag/late_writer");
  auto b = second_publisher();
  wait_publishers(2);
  rwrite(pub_, 0);
  settle();
  EXPECT_EQ(link(1), Ids{0});
  send_one(b, 7);  // b's write before the writer federate announced it
  ++seq_[b.get()];  // its DDS sequence number, as the gate would count it
  rwrite(pub_, 1);
  settle();
  EXPECT_EQ(link(1), (Ids{7, 1}));
  rwriter(b);
  rwrite(b, 2);
  const auto x = pack(1);
  EXPECT_EQ(x.nw, 2u);
  const std::vector<tl::Gid> writers = {gid_of(pub_), gid_of(b)};
  tl::import(topic_, x.session, x.first, nullptr, 0, writers.data(), writers.size());
  EXPECT_TRUE(tl::late_writer(topic_)) << "the late announcement of a plain writer was not seen";
  EXPECT_FALSE(tl::late_writer(topic_)) << "reported twice";
  EXPECT_EQ(tl::writer(topic_, gid_of(b)), tl::Writer::kGated);
  settle();
  EXPECT_EQ(arrive(x), Ids{2});
}

// Third review, item 1: one writer federate per crossing topic, so
// the expectation counts gated publishers, not writer federates. Two
// announced publishers, a third writer outside rcllf: its sample goes out
// untagged at the first take.
TEST_F(XfedTagTest, PlainWriterIsToldOnceEveryExpectedPublisherIsAnnounced)
{
  make_link("/xfed_tag/two_expected");
  auto b = second_publisher();
  auto c = second_publisher();  // never announced: a plain ROS writer
  rwriter(b);
  wait_publishers(3);
  ros2_lf_xtag_expect(topic_.c_str(), 2);  // the generator counted pub_ and b
  send_one(c, 7);
  rwrite(pub_, 0);
  settle();
  EXPECT_EQ(link(1), (Ids{7, 0}))
    << "the plain writer's ID 7 was not delivered at the first take once both expected "
    "publishers were announced";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.untagged, 1u);
  EXPECT_EQ(snap.unsettled, 0u) << "the plain sample still waits for another writer federate";
}

// Third review, item 3: a gated publisher created after the
// writer federate's earlier messages (a lifecycle publisher made at
// configure) is in none of them. The generator counts it, so its first
// sample, taken by the earlier trigger, is held for its own tag instead of
// going out untagged a tag early.
// The generator's expectation for two publisher nodes of one federate
// (test_xtag_link.py, test_two_publishers_of_one_federate_pack_per_link).
constexpr int kLatePublisherExpect = 2;

TEST_F(XfedTagTest, PublisherCreatedAfterEarlierMessagesIsHeldNotTakenPlain)
{
  make_link("/xfed_tag/late_publisher");
  auto b = second_publisher();
  wait_publishers(2);
  ros2_lf_xtag_expect(topic_.c_str(), kLatePublisherExpect);
  rwrite(pub_, 0);
  const auto x1 = pack(1);  // announces pub_ only
  rwriter(b);  // b's publisher is created at tag 2
  rwrite(b, 100);
  const auto x2 = pack(1);
  settle();
  EXPECT_EQ(arrive(x1), Ids{0})
    << "the late publisher's ID 100 of tag 2 was delivered at tag 1 as untagged";
  EXPECT_EQ(arrive(x2), Ids{100}) << "tag 2 did not deliver its own ID 100";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.untagged, 0u) << "the late gated publisher's sample counted as untagged";
  EXPECT_EQ(snap.unsettled, 0u);
  EXPECT_EQ(reported_, 0u);
}
#endif

// Third review, item 2: a take on a crossing topic before its
// link's first import (not generated: the import reaction triggers the take)
// holds its samples and warns once naming the topic. It does not put the
// topic on the count rule for good: once imported, the next trigger delivers
// its own sample by tag, and the early triggers' samples are dropped as late.
TEST_F(XfedTagTest, TakeBeforeTheFirstImportHoldsItsSamplesAndWarnsOnce)
{
  make_link("/xfed_tag/before_import");
  ros2_lf_xtag_expect(topic_.c_str(), 1);
  std::vector<rcllf_xtag_t> x;
  for (int i = 0; i < 3; ++i) {
    rwrite(pub_, i);
    x.push_back(pack(1));
  }
  settle();
  g_logged.clear();
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(capture_log);
  const Ids early1 = dispatch(1);  // the takes of tags 1 and 2, before any import
  const Ids early2 = dispatch(1);
  rcutils_logging_set_output_handler(previous);
  EXPECT_EQ(early1, Ids{}) << "a take before the first import delivered by the count rule";
  EXPECT_EQ(early2, Ids{}) << "a take before the first import delivered by the count rule";
  size_t warns = 0;
  for (const auto & l : g_logged) {
    if (l.find("before the cross-federate take link's first message") != std::string::npos &&
      l.find(topic_) != std::string::npos)
    {
      ++warns;
    }
  }
  EXPECT_EQ(warns, 1u) << "no single WARN named the topic taken before its first import";
  ros2_lf_xtag_import(topic_.c_str(), "w.out -> r.in", &x[0]);
  ros2_lf_xtag_import(topic_.c_str(), "w.out -> r.in", &x[1]);
  EXPECT_FALSE(tl::broken(topic_));
  EXPECT_EQ(arrive(x[2]), Ids{2})
    << "tag 3 did not deliver its own ID 2 by tag (the reader stayed on the count rule)";
  EXPECT_EQ(reported_, 2u) << "the early triggers' IDs 0 and 1 were not dropped as late";
  EXPECT_EQ(take_stats_snapshot().unsettled, 0u);
}

// Review: a restarted writer numbers its journal from 0 under a
// new session. Read as the old session its events would be skipped as
// applied already. The tag log breaks the topic, and the
// link import ends the run instead of going on with the count rule.
TEST_F(XfedTagTest, ChangedWriterSessionEndsTheRun)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
  {
    make_link("/xfed_tag/session");
    rwrite(pub_, 0);
    settle();
    if (link(1) != Ids{0}) {
      std::fprintf(stderr, "the first sample was not delivered\n");
      std::_Exit(4);
    }
    rwrite(pub_, 1);
    auto x = pack(1);
    x.session += 1;  // the writer process restarted
    x.first = 0;
    settle();
    ros2_lf_xtag_import(topic_.c_str(), "w.out -> r.in", &x);
    std::fprintf(stderr, "a changed writer session was read as duplicate events\n");
    std::_Exit(0);
  }, ::testing::ExitedWithCode(3), "tag fidelity lost.*session changed");
}
#endif  // RCLLF_XTAG_MAGIC

// Review round 2, item 3: a sample held for a later trigger is delivered when
// that trigger falls to the count rule, not stranded and later dropped.
TEST_F(DropByTagTest, HeldSampleIsDeliveredWhenItsTriggerFallsToTheCountRule)
{
  make_pair("/drop_by_tag/held_count_rule", 10);
  auto b = second_publisher();
  wait_publishers(2);
  write(pub_, 0);
  write(pub_, 1);  // one tag ahead: held by the take of 0
  settle();
  EXPECT_EQ(dispatch(1), Ids{0});
  tl::on_publish(topic_, true, false, {}, 0);  // tag 1's second write: no GID
  send_one(b, 100);
  settle();
  EXPECT_EQ(dispatch(2), (Ids{1, 100})) << "the held on-time ID 1 was not delivered";
  write(pub_, 2);
  settle();
  EXPECT_EQ(dispatch(1), Ids{2});
  EXPECT_EQ(reported_, 0u);
  EXPECT_EQ(take_stats_snapshot().late_dropped, 0u);
}

// A trigger whose writes are not all recorded (here a write
// without a GID) is served by the count rule, which may deliver a late sample
// one tag late. Before the fix the reader warned once and the run summary
// said nothing, so a run could change rules silently; now take_stats counts
// each such take per topic and the shutdown summary names them.
TEST_F(DropByTagTest, ACountRuleTakeIsNamedInTheRunSummary)
{
  make_pair("/drop_by_tag/count_rule_summary", 10);
  auto b = second_publisher();
  wait_publishers(2);
  write(pub_, 0);
  settle();
  EXPECT_EQ(dispatch(1), Ids{0});
  tl::on_publish(topic_, true, false, {}, 0);  // tag 1's second write: no GID
  write(pub_, 1);
  send_one(b, 100);
  settle();
  EXPECT_EQ(dispatch(2).size(), 2u);
  std::string topic_line;
  for (const auto & l : logged_take_stats()) {
    if (l.find("ros2_lf_take_stats_topic: topic=" + topic_ + " ") != std::string::npos) {
      topic_line = l;
    }
  }
  EXPECT_NE(topic_line.find(" count_rule=2"), std::string::npos)
    << "the run summary does not count the 2 takes the count rule served: " << topic_line;
  const auto warned = warnings_while([] {take_stats_log_summary("shutdown");});
  bool named = false;
  for (const auto & w : warned) {
    named = named || w.find("2 take(s) were served by the count rule") != std::string::npos;
  }
  EXPECT_TRUE(named) << "the shutdown summary does not warn that the run changed rules";
}

// Review round 2, item 4: a trigger of unknown write count (ros2_lf_invoke_sub)
// owns records the reader cannot count, so the reader stays on the count rule
// instead of reading a record of an earlier trigger as its own.
TEST_F(DropByTagTest, UnknownCountTriggerKeepsTheReaderOnTheCountRule)
{
  make_pair("/drop_by_tag/unknown_count", 10);
  write(pub_, 0);
  settle();
  EXPECT_EQ(dispatch(1), Ids{0});
  write(pub_, 1);
  settle();
  EXPECT_EQ(dispatch(0), Ids{1});
  for (int id = 2; id <= 3; ++id) {
    write(pub_, id);
    settle();
    EXPECT_EQ(dispatch(1), Ids{id}) << "tag " << id << " read the record of an earlier trigger";
  }
  EXPECT_EQ(reported_, 0u);
  EXPECT_EQ(take_stats_snapshot().late_dropped, 0u);
}

// Review round 2, items 3 and 4: the unknown-count trigger first gets the
// sample an earlier take held, as the count rule would.
TEST_F(DropByTagTest, UnknownCountTriggerTakesTheHeldSampleFirst)
{
  make_pair("/drop_by_tag/unknown_count_held", 10);
  write(pub_, 0);
  write(pub_, 1);  // one tag ahead: held by the take of 0
  settle();
  EXPECT_EQ(dispatch(1), Ids{0});
  EXPECT_EQ(dispatch(0), Ids{1}) << "the held ID 1 was not delivered at its own tag";
  write(pub_, 2);
  settle();
  EXPECT_EQ(dispatch(1), Ids{2});
  EXPECT_EQ(reported_, 0u);
  EXPECT_EQ(take_stats_snapshot().late_dropped, 0u);
}

// The message_lost schedule of the two tests below. `late_ms` delays the
// transport delivery of the late ID 1: its record is made at once (the claimed
// publish), its send waits `late_ms` on another thread.
void DropByTagTest::message_lost_schedule(const std::string & topic, int late_ms)
{
  topic_ = topic;
  const auto qos = rclcpp::QoS(10).reliable();
  std::vector<int> delivered;
  std::vector<std::pair<size_t, size_t>> lost;
  rclcpp::SubscriptionOptions options;
  options.event_callbacks.message_lost_callback = [&lost](rclcpp::QOSMessageLostInfo & info) {
      lost.emplace_back(info.total_count, info.total_count_change);
    };
  pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic_, qos);
  sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
    topic_, qos, [&delivered](rosgraph_msgs::msg::Clock::SharedPtr m) {
      delivered.push_back(m->clock.sec);
    }, options);
  wait_publishers(1);
  ros2_lf_binding::g_handle_table.clear();
  ros2_lf_binding::g_handle_table.resize(1);
  auto & e = ros2_lf_binding::g_handle_table[0];
  e.kind = ros2_lf_binding::HandleKind::SUBSCRIPTION;
  e.subscription = sub_;
  e.topic = topic_;
  e.node_class = "TakeDebtNode";
  e.callback_name = "on_clock";
  e.take_mode = TakeMode::Skip;
  ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
  auto invoke = [&]() {return ros2_lf_invoke_sub_n(nullptr, 0, topic_.c_str(), 1);};
  // Wait until the reader holds a sample instead of sleeping 200 ms. A
  // late sample still in flight at the take of step 3 is not dropped there,
  // so the handler saw both drops in one report. Every take empties the
  // reader, so ready means this step's first sample has landed; the writer's
  // later one is ordered after it (reliable, one writer). The bound only ends
  // a hung test: a tenth of the binary's ctest TIMEOUT of 300 s.
  rclcpp::WaitSet landed;
  landed.add_subscription(sub_);
  auto arrived = [&landed]() {
      return landed.wait(std::chrono::seconds(30)).kind() == rclcpp::WaitResultKind::Ready;
    };

  write(pub_, 0);
  ASSERT_TRUE(arrived()) << "ID 0 did not reach the reader within 30 s";
  EXPECT_EQ(invoke(), 1);
  claim();
  EXPECT_EQ(invoke(), 0);
  std::thread late_send;
  if (late_ms > 0) {
    tl::on_publish(topic_, false, true, gid_of(pub_), ++seq_[pub_.get()]);
    late_send = std::thread([this, late_ms]() {
          std::this_thread::sleep_for(std::chrono::milliseconds(late_ms));
          send_one(pub_, 1);
        });
  } else {
    outside(pub_, 1);
  }
  claim();
  const bool late_landed = arrived();
  // Joined before the assertion: a failed ASSERT returns, and a joinable
  // std::thread destroyed then would terminate the whole binary.
  if (late_send.joinable()) {
    late_send.join();
  }
  ASSERT_TRUE(late_landed) << "the late ID 1 did not reach the reader within 30 s";
  EXPECT_EQ(invoke(), 0) << "the lone late ID 1 ran the reaction one tag late";
  outside(pub_, 2);
  write(pub_, 3);
  ASSERT_TRUE(arrived()) << "ID 2 did not reach the reader within 30 s";
  // Ready proves ID 2 landed, not ID 3: the take waits for the counted ID 3
  // up to the reader's take timeout (100 ms by default), so give it the same
  // 30 s bound; it returns as soon as ID 3 is taken.
  e.take_timeout_ms = 30000;
  EXPECT_EQ(invoke(), 1);
  landed.remove_subscription(sub_);
  ros2_lf_binding::g_handle_table.clear();

  EXPECT_EQ(delivered, (Ids{0, 3}));
  ASSERT_EQ(lost.size(), 2u) << "message_lost did not receive both dropped late samples";
  EXPECT_EQ(lost[0], (std::pair<size_t, size_t>{1u, 1u}));
  EXPECT_EQ(lost[1], (std::pair<size_t, size_t>{2u, 1u}));
}
TEST_F(DropByTagTest, LateDropReachesTheMessageLostHandlerThroughInvokeSub)
{
  message_lost_schedule("/drop_by_tag/message_lost", 0);
}

// The falsification of the wait. The late ID 1 lands 500 ms
// after its claimed publish, past the old fixed 200 ms sleep and the 100 ms
// take that followed it. With the sleep, the take of step 2 found nothing, ID 1
// landed afterwards, and step 3 dropped IDs 1 and 2 in one report: the handler
// saw one call (2, 2), "message_lost did not receive both dropped late
// samples". The wait for the reader holds step 2 until ID 1 has landed.
TEST_F(DropByTagTest, LateDropReachesTheMessageLostHandlerWhenDeliveryIsDelayed)
{
  message_lost_schedule("/drop_by_tag/message_lost_delayed", 500);
}
#endif  // ROS2_LF_TAKE_BY_TAG
