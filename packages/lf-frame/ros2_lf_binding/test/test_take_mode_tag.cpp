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

/// @file test_take_mode_tag.cpp
/// @brief Take-mode tests: drop by tag and its tardy hook, the
///        tag-ordered fuzz test and the stall backstop.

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

// ── Drop by tag ────────────────────────────────────────────────
//
// A sample that misses its take is never delivered later: the take finds its
// write's record (publisher GID, sequence number) in the topic's tag log and
// drops it as soon as it arrives at a later trigger, reported as lost. The
// tests feed the log directly, as the publication gate does for a write made
// inside a reaction (test_take_mode links no gate): a record per write, a
// claim per ros2_lf_claim_publish, and an off-reaction publish that fills the
// newest open claim. A DDS sequence number counts from 1 per publisher.

#ifdef ROS2_LF_TAKE_BY_TAG

TEST_F(DropByTagTest, FastModeWaitsForTheRecordedWritesSample)
{
  // The by-tag path: the write is recorded, its sample arrives
  // 30 ms after the trigger.
  make_pair("/drop_by_tag/fast_wait", 10);
  ros2_lf_binding::set_lf_fast_for_test(true);
  tl::on_publish(topic_, true, true, gid_of(pub_), ++seq_[pub_.get()]);
  std::thread late([this] {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      send_one(pub_, 5);
    });
  const Ids got = trigger(1);
  late.join();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_EQ(got, Ids{5})
    << "fast mode: the recorded write's sample arrived 30 ms after the tag and the take "
    "skipped the reaction instead of waiting for it";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 0u);
  EXPECT_EQ(snap.waited, 1u);
  EXPECT_EQ(reported_, 0u);
}

// A hole found at this tag may be an earlier
// tag's owed sample, never a credit for a sample of this tag still on its
// way. One miss owes a sample; the writer then bursts 11 into depth 10, so
// publication 1 is replaced: that hole settles the debt, and the trigger's
// 11th sample, published while its take polls, is delivered, not skipped.
TEST_F(TakeDebtTest, FastModeHoleSettlesDebtBeforeItCreditsTheTag)
{
  make_pair("/take_mode_test/hole_settles_debt", 10);
  ros2_lf_binding::take_note_start_writers(*sub_, {gid_of(pub_)});
  ros2_lf_binding::set_lf_fast_for_test(true);
  EXPECT_EQ(take(1), -1) << "an earlier trigger's sample never came";
  EXPECT_EQ(take_stats_snapshot().poll_timeouts, 1u);
  publish_range(1, 11);
  Ids got;
  for (int i = 11; i >= 2; --i) {
    got.push_back(take(i));
  }
  EXPECT_EQ(got, Ids({2, 3, 4, 5, 6, 7, 8, 9, 10, 11}));
  EXPECT_EQ(reported_, 1u) << "the replaced publication 1 is the hole";
  std::thread late(
    [&] {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      rosgraph_msgs::msg::Clock m;
      m.clock.sec = 12;
      pub_->publish(m);
    });
  const auto t0 = std::chrono::steady_clock::now();
  const int last = take(1);
  const auto ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
    .count();
  late.join();
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  EXPECT_EQ(last, 12)
    << "an earlier tag's loss was credited to this tag and a sample on its "
    "way was skipped";
  EXPECT_LT(ms, 100) << "the take polled to the timeout instead of taking the sample";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.poll_timeouts, 1u) << "only the first miss polled to the timeout";
  EXPECT_EQ(snap.late_dropped, 0u) << "the hole settled the debt; nothing is dropped as late";
  EXPECT_EQ(reported_, 1u);
}

TEST_F(DropByTagTest, RealTimeMissAfterTheTimeoutStillDropsTheLateSample)
{
  make_pair("/drop_by_tag/real_time_timeout", 10);
  ros2_lf_binding::set_lf_fast_for_test(false);
  tl::on_publish(topic_, true, true, gid_of(pub_), ++seq_[pub_.get()]);
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(trigger(1), Ids{});
  const auto waited_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
    .count();
  EXPECT_GE(waited_ms, 100)
    << "real time: the miss was declared before the take timeout";
  send_one(pub_, 0);  // the recorded write's sample, late
  write(pub_, 1);
  settle();
  EXPECT_EQ(trigger(1), Ids{1}) << "the late sample was delivered one tag late";
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 1u);
  EXPECT_EQ(snap.late_dropped, 1u);
  EXPECT_EQ(snap.poll_timeouts, 1u);
  EXPECT_EQ(reported_, 1u);
}

TEST_F(DropByTagTest, LoneLateSampleIsDroppedNotDeliveredLate)
{
  make_pair("/drop_by_tag/lone_late", 10);
  write(pub_, 0);
  settle();
  EXPECT_EQ(trigger(1), Ids{0});
  claim();  // 1 is late
  settle();
  EXPECT_EQ(trigger(1), Ids{});
  outside(pub_, 1);
  claim();  // 2 is late too: 1 is alone at tag 2
  settle();
  EXPECT_EQ(trigger(1), Ids{}) << "the lone late ID 1 was delivered one tag late";
  outside(pub_, 2);
  write(pub_, 3);
  settle();
  EXPECT_EQ(trigger(1), Ids{3});
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 2u);
  EXPECT_EQ(snap.late_dropped, 2u);
  EXPECT_EQ(reported_, 2u);
  EXPECT_EQ(snap.untagged, 0u);
}

TEST_F(DropByTagTest, LateSampleBeforeAnOnTimeOneIsDropped)
{
  make_pair("/drop_by_tag/late_next", 10);
  write(pub_, 0);
  settle();
  EXPECT_EQ(trigger(1), Ids{0});
  claim();
  settle();
  EXPECT_EQ(trigger(1), Ids{});
  outside(pub_, 1);
  write(pub_, 2);
  settle();
  EXPECT_EQ(trigger(1), Ids{2});
  EXPECT_EQ(reported_, 1u);
  EXPECT_EQ(take_stats_snapshot().late_dropped, 1u);
}

TEST_F(DropByTagTest, LostClaimCostsNoOnTimeSample)
{
  make_pair("/drop_by_tag/lost", 10);
  write(pub_, 0);
  settle();
  EXPECT_EQ(trigger(1), Ids{0});
  claim();  // never published
  settle();
  EXPECT_EQ(trigger(1), Ids{});
  for (int id = 2; id <= 4; ++id) {
    write(pub_, id);
    settle();
    EXPECT_EQ(trigger(1), Ids{id}) << "tag " << id << " slipped behind the lost sample";
  }
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 1u);
  EXPECT_EQ(snap.late_dropped, 0u);
}

TEST_F(DropByTagTest, ClaimFilledBeforeTheTakeIsOnTime)
{
  make_pair("/drop_by_tag/claim_on_time", 10);
  claim();
  outside(pub_, 0);
  settle();
  EXPECT_EQ(trigger(1), Ids{0});
  EXPECT_EQ(take_stats_snapshot().first_try, 1u);
}

TEST_F(DropByTagTest, UntaggedSampleIsDeliveredInAdditionToTheTagsOwn)
{
  make_pair("/drop_by_tag/untagged", 10);
  write(pub_, 0);
  settle();
  EXPECT_EQ(trigger(1), Ids{0});
  outside(pub_, 100);  // no open claim: no record
  write(pub_, 1);
  settle();
  EXPECT_EQ(trigger(1), (Ids{100, 1}));
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.untagged, 1u);
  EXPECT_EQ(snap.topics.at(topic_).untagged, 1u);
  EXPECT_EQ(snap.late_dropped, 0u);
}

TEST_F(DropByTagTest, FanInLateWriterIsDroppedAndTheOthersDelivered)
{
  make_pair("/drop_by_tag/fan", 10);
  auto b = second_publisher();
  wait_publishers(2);
  write(pub_, 0);
  write(b, 1000);
  settle();
  EXPECT_EQ(trigger(2), (Ids{0, 1000}));
  write(pub_, 1);
  claim();  // 1001 is late
  settle();
  EXPECT_EQ(trigger(2), Ids{1});
  outside(b, 1001);
  write(pub_, 2);
  write(b, 1002);
  settle();
  EXPECT_EQ(trigger(2), (Ids{2, 1002}));
  EXPECT_EQ(reported_, 1u);
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.skipped, 1u);
  EXPECT_EQ(snap.late_dropped, 1u);
}

TEST_F(DropByTagTest, BlockModeWaitsForAClaimedSample)
{
  make_pair("/drop_by_tag/block_wait", 10);
  claim();
  std::thread late([this]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      outside(pub_, 0);
    });
  EXPECT_EQ(trigger(1, TakeMode::Block, 2000), Ids{0});
  late.join();
  EXPECT_EQ(take_stats_snapshot().waited, 1u);
}

TEST_F(DropByTagTest, BlockTimeoutThenLateSampleIsDropped)
{
  make_pair("/drop_by_tag/block_timeout", 10);
  claim();
  EXPECT_EQ(trigger(1, TakeMode::Block, 50), Ids{});
  outside(pub_, 0);
  write(pub_, 1);
  settle();
  EXPECT_EQ(trigger(1, TakeMode::Block, 50), Ids{1})
    << "block mode delivered the sample that missed its timeout";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.timeouts, 1u);
  EXPECT_EQ(snap.late_dropped, 1u);
  EXPECT_EQ(reported_, 1u);
}

// Block mode: past take_timeout_ms the late sample is dropped
// and reported once by tag, with or without a tardy-drop edge in the process.
class DropByTagWithTardyHook : public DropByTagTest
{
protected:
  void run(bool tardy_hook)
  {
    ros2_lf_binding::corr_rt::reset_for_test();
    if (tardy_hook) {
      ros2_lf_binding::CorrEdgeSpec s{0, "Pub", {}, "/drop_by_tag/r3_xfed", "Sub", 0,
        "/drop_by_tag/r3_xfed", 5000000};
      s.role = ros2_lf_binding::CorrEdgeRole::kIngress;
      ros2_lf_binding::register_corr_edge(s);
      ros2_lf_binding::set_corr_edge_tardy_drop(0);
    }
    make_pair(tardy_hook ? "/drop_by_tag/r3_block_hook" : "/drop_by_tag/r3_block", 10);
    claim();
    EXPECT_EQ(trigger(1, TakeMode::Block, 50), Ids{});
    outside(pub_, 0);
    write(pub_, 1);
    settle();
    EXPECT_EQ(trigger(1, TakeMode::Block, 50), Ids{1});
    const auto snap = take_stats_snapshot();
    EXPECT_EQ(snap.timeouts, 1u);
    EXPECT_EQ(snap.late_dropped, 1u);
    EXPECT_EQ(reported_, 1u) << "the late block-mode sample was not reported exactly once";
    ros2_lf_binding::corr_rt::reset_for_test();
  }
};

TEST_F(DropByTagWithTardyHook, BlockWithoutTardyHook)
{
  run(false);
}

TEST_F(DropByTagWithTardyHook, BlockWithTardyHook)
{
  run(true);
}

TEST_F(DropByTagTest, UntakenTriggerStillUsesUpItsWrites)
{
  // An unbound or inactive subscription reaction takes nothing (tag_pass).
  make_pair("/drop_by_tag/pass", 10);
  write(pub_, 0);
  ros2_lf_binding::tag_pass(kRid, 1);
  write(pub_, 1);
  settle();
  EXPECT_EQ(trigger(1), Ids{1}) << "the untaken trigger's sample slipped into the next tag";
  EXPECT_EQ(reported_, 1u);
}

TEST_F(DropByTagTest, UnrecordedWritesKeepTheReaderOnTheCountRule)
{
  make_pair("/drop_by_tag/fallback", 10);
  publish({0});  // no record: a cross-federate write
  const auto tt = ros2_lf_binding::take_by_tag(kRid, *sub_, TakeMode::Skip, 100, topic_, 1);
  EXPECT_TRUE(tt.count_rule);
  EXPECT_TRUE(tt.deliver.empty());
  EXPECT_EQ(take(1), 0);
  // A local write on the same topic later does not line up with this
  // reader's triggers any more: it stays on the count rule.
  write(pub_, 1);
  settle();
  EXPECT_TRUE(
    ros2_lf_binding::take_by_tag(kRid, *sub_, TakeMode::Skip, 100, topic_, 1).count_rule);
  EXPECT_EQ(take(1), 1);
}

TEST_F(DropByTagTest, AnonymousWriteFallsBackForItsTriggerOnly)
{
  make_pair("/drop_by_tag/anonymous", 10);
  tl::on_publish(topic_, true, false, {}, 0);  // the gate read no GID
  publish({0});
  EXPECT_TRUE(
    ros2_lf_binding::take_by_tag(kRid, *sub_, TakeMode::Skip, 100, topic_, 1).count_rule);
  EXPECT_EQ(take(1), 0);
  write(pub_, 1);
  settle();
  EXPECT_EQ(trigger(1), Ids{1}) << "the anonymous record was not used up";
}

TEST_F(DropByTagTest, PassedTriggerDropsAndReportsItsHeldSample)
{
  make_pair("/drop_by_tag/pass_held", 10);
  write(pub_, 0);
  write(pub_, 1);  // the writer is one tag ahead: 1 is held by the take of 0
  settle();
  EXPECT_EQ(trigger(1), Ids{0});
  EXPECT_EQ(ros2_lf_binding::tag_pass(kRid, 1), 1u) << "the held sample of the passed trigger";
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.late_dropped, 1u);
  EXPECT_EQ(snap.topics.at(topic_).late_dropped, 1u);
  write(pub_, 2);
  settle();
  EXPECT_EQ(trigger(1), Ids{2});
}

// Review round 2, item 1: a late sample whose record the log already forgot
// (kKeep later records) is still known to be old, by its writer's highest
// forgotten sequence number, and is dropped, not delivered as untagged.
TEST_F(DropByTagTest, LateSampleOfAForgottenRecordIsDropped)
{
  make_pair("/drop_by_tag/forgotten_record", 10);
  write(pub_, 0);
  settle();
  EXPECT_EQ(trigger(1), Ids{0});
  claim();
  settle();
  EXPECT_EQ(trigger(1), Ids{});
  outside(pub_, 1);  // fills the claim: a late sample with a record
  forget_all();
  write(pub_, 2);
  settle();
  EXPECT_EQ(trigger(1), Ids{2}) << "the late ID 1 was delivered after its record was forgotten";
  // A later unclaimed publish of the same writer is still untagged.
  outside(pub_, 100);
  write(pub_, 3);
  settle();
  EXPECT_EQ(trigger(1), (Ids{100, 3}));
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.late_dropped, 1u);
  EXPECT_EQ(reported_, 1u);
  EXPECT_EQ(snap.untagged, 1u);
}

// Review round 2, item 1: a claim forgotten before its sample came. The
// publish that fills it finds no open claim; it fills the forgotten one and
// is old, not untagged.
TEST_F(DropByTagTest, LateSampleOfAForgottenClaimIsDropped)
{
  make_pair("/drop_by_tag/forgotten_claim", 10);
  write(pub_, 0);
  settle();
  EXPECT_EQ(trigger(1), Ids{0});
  claim();
  settle();
  EXPECT_EQ(trigger(1), Ids{});
  forget_all();
  outside(pub_, 1);
  write(pub_, 2);
  settle();
  EXPECT_EQ(trigger(1), Ids{2}) << "the late ID 1 of a forgotten claim was delivered";
  outside(pub_, 100);  // the forgotten claim is filled: this one is untagged
  write(pub_, 3);
  settle();
  EXPECT_EQ(trigger(1), (Ids{100, 3}));
  const auto snap = take_stats_snapshot();
  EXPECT_EQ(snap.late_dropped, 1u);
  EXPECT_EQ(reported_, 1u);
  EXPECT_EQ(snap.untagged, 1u);
}

// Review round 2, item 2, kept as a guard: a cross-federate reader. A fan-in
// with writers in two federates never pairs a remote writer with a local one
// here: the generator refuses it as legacy (P17h, fan_in_tag_errors;
// test_one_writer_local_one_remote_is_refused), and a fan-in group is admitted only
// when its writers are all local or all remote, never mixed. So the topic of
// a legacy reader carries no write of this process: no trigger is served by
// tag and no sample counts as untagged.
TEST_F(DropByTagTest, CrossFederateReaderStaysOnTheCountRule)
{
  make_pair("/drop_by_tag/remote_only", 10);
  for (int id = 0; id < 3; ++id) {
    publish({id});  // published in another process: no record
    EXPECT_TRUE(
      ros2_lf_binding::take_by_tag(kRid, *sub_, TakeMode::Skip, 100, topic_, 1).count_rule);
    EXPECT_EQ(take(1), id);
  }
  EXPECT_EQ(take_stats_snapshot().untagged, 0u);
}

// A cross-federate take link. The writer is in another
// federate: its writes are recorded in the writer process's tag log (here a
// log of its own, `wlog_`), and each trigger carries the events packed since
// the last one, applied to the reader's log before its take. On a binding
// without the link (no RCLLF_XTAG_MAGIC) the trigger carries only the count,
// as on main before this change, and the reader keeps the count rule.
#endif  // ROS2_LF_TAKE_BY_TAG

// ── Differential test against a reference model of drop by tag
//
// Seeded schedules of 1 to 3 writers. At each tag every writer makes 0 to 2
// writes (one each in the tail): on time (recorded and published in the
// reaction), claimed and published outside the reaction before the take
// (on time), claimed and published 1 to 3 tags late, or claimed and lost.
// Now and then a writer publishes outside any reaction with no claim of its
// own. A publish outside a reaction fills the newest open claim, so a sample's
// tag is the tag of the claim it fills, or none (untagged). The reference
// model below states the rule per tag, not per take: a trigger delivers every
// arrived sample of its own tag and every untagged one, and drops and reports
// every arrived sample of an earlier tag. The take path must match it at every
// trigger and hold the three properties: no sample of an earlier tag
// delivered, no on-time sample dropped, every sample not delivered reported.
// Built without ROS2_LF_TAKE_BY_TAG the same schedules run through the count
// rule (take_with_mode, one take per write).

namespace
{
struct TagFuzzSample
{
  int id;
  int writer;
  int tag;     // tag of its write (its claim, or of the in-reaction publish)
  int bound;   // tag of the claim it fills, -1 untagged
  int due;     // tag before whose take it is published
};

enum class WriteKind {OnTime, ClaimOnTime, Late, Lost};
}  // namespace

TEST_F(TakeDebtTest, DifferentialAgainstADropByTagModel)
{
  constexpr uint32_t kSchedules = 1000;
  // Every sample of a slot is settled before its takes, so a miss is final:
  // poll 1 ms instead of 100 ms per miss (thousands of misses per run).
  timeout_ms_ = 1;
  constexpr int kTagTail = 4;
  const char * log_path = std::getenv("TAKE_TAG_FUZZ_LOG");
  std::ofstream log;
  if (log_path != nullptr) {
    log.open(log_path);
  }
  int writers3 = 0, lates = 0, losses = 0, extras = 0, claimed_on_time = 0, drops = 0;
  int earlier_tag = 0, on_time_dropped = 0, unreported = 0;
  std::vector<std::string> mismatches;
  for (uint32_t seed = 1; seed <= kSchedules; ++seed) {
    take_stats_reset();
    reported_ = 0;
    std::mt19937 rng(seed);
    auto pick = [&rng](uint32_t n) {return static_cast<int>(rng() % n);};
    const int nw = 1 + pick(3);
    const int main_tags = 8 + pick(7);
    const int tags = main_tags + kTagTail;
    writers3 += nw == 3;
    topic_ = "/drop_by_tag_fuzz/s" + std::to_string(seed);
    const auto qos = rclcpp::QoS(100).reliable();
    sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      topic_, qos, [](rosgraph_msgs::msg::Clock::SharedPtr) {});
    auto mirror = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      topic_, qos, [](rosgraph_msgs::msg::Clock::SharedPtr) {});
    std::vector<rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr> pubs(nw);
    for (auto & p : pubs) {
      p = node_->create_publisher<rosgraph_msgs::msg::Clock>(topic_, qos);
    }
    {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      bool ok = false;
      while (!ok && std::chrono::steady_clock::now() < deadline) {
        ok = sub_->get_publisher_count() == static_cast<size_t>(nw) &&
          mirror->get_publisher_count() == static_cast<size_t>(nw);
        for (const auto & p : pubs) {
          ok = ok && p->get_subscription_count() == 2;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      ASSERT_TRUE(ok) << "seed " << seed << ": pub/sub did not match";
    }
#ifdef ROS2_LF_TAKE_BY_TAG
    std::vector<uint64_t> seq(nw, 0);
#endif
    std::vector<TagFuzzSample> samples;
    std::vector<int> open_claims;  // tags of unfilled claims, oldest first
    std::vector<std::vector<int>> late_at(tags);  // ids published before the take of tag t
    std::vector<int> pending;  // published since the last trigger
    size_t published = 0, mirrored = 0;
    int next_id = 0;
    auto put = [&](int w, int id, bool in_reaction) {
        rosgraph_msgs::msg::Clock m;
        m.clock.sec = id;
#ifdef ROS2_LF_TAKE_BY_TAG
        ros2_lf_binding::tag_log::Gid g{};
        std::copy_n(pubs[w]->get_gid().data, g.size(), g.begin());
        ros2_lf_binding::tag_log::on_publish(topic_, in_reaction, true, g, ++seq[w]);
#endif
        if (!in_reaction) {
          int bound = -1;
          if (!open_claims.empty()) {
            bound = open_claims.back();
            open_claims.pop_back();
          }
          samples[id].bound = bound;
        }
        pubs[w]->publish(m);
        pending.push_back(id);
        ++published;
      };
    auto add = [&](int w, int tag, int bound, int due) {
        samples.push_back({next_id, w, tag, bound, due});
        return next_id++;
      };
    std::vector<int> got_all;
    std::string why;
    for (int t = 0; t < tags; ++t) {
      // Before the reactions: late samples now due, and an untagged extra.
      for (int id : late_at[t]) {
        put(samples[id].writer, id, false);
      }
      if (t < main_tags && pick(8) == 0) {
        const int w = pick(nw);
        put(w, add(w, -1, -1, t), false);
        ++extras;
      }
      // The reactions at tag t.
      int k = 0;
      std::vector<int> claimed_now;
      for (int w = 0; w < nw; ++w) {
        const int n = t < main_tags ? pick(3) : 1;
        for (int i = 0; i < n; ++i) {
          WriteKind kind = WriteKind::OnTime;
          if (t < main_tags) {
            const int r = pick(20);
            kind = r < 4 ? WriteKind::Late : r < 6 ? WriteKind::Lost :
              r < 8 ? WriteKind::ClaimOnTime : WriteKind::OnTime;
          }
          ++k;
          if (kind == WriteKind::OnTime) {
            put(w, add(w, t, t, t), true);
            continue;
          }
#ifdef ROS2_LF_TAKE_BY_TAG
          ros2_lf_binding::tag_log::on_claim(topic_);
#endif
          open_claims.push_back(t);
          if (kind == WriteKind::Lost) {
            ++losses;
          } else if (kind == WriteKind::Late) {
            const int due = t + 1 + pick(3);
            late_at[due].push_back(add(w, t, -1, due));
            ++lates;
          } else {
            claimed_now.push_back(add(w, t, -1, t));
            ++claimed_on_time;
          }
        }
      }
      for (int id : claimed_now) {
        put(samples[id].writer, id, false);
      }
      // Wait until the samples arrived (the mirror reads the same writers).
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (mirrored < published && std::chrono::steady_clock::now() < deadline) {
        rosgraph_msgs::msg::Clock m;
        rclcpp::MessageInfo info;
        if (mirror->take_type_erased(&m, info)) {
          ++mirrored;
        } else {
          std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
      }
      ASSERT_EQ(mirrored, published) << "seed " << seed << ": a sample did not arrive";
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      if (k == 0) {
        continue;  // no write, no trigger
      }
      // The take path: one trigger of k writes.
      std::vector<int> got;
      for (int i = k; i >= 1; --i) {
#ifdef ROS2_LF_TAKE_BY_TAG
        auto tt = ros2_lf_binding::take_by_tag(kRid, *sub_, TakeMode::Skip, timeout_ms_, topic_, i);
        if (tt.count_rule) {
          why += " tag " + std::to_string(t) + " fell back to the count rule;";
        }
        reported_ += tt.lost;
        for (const auto & s : tt.deliver) {
          rosgraph_msgs::msg::Clock m;
          if (ros2_lf_binding::deserialize_taken(*sub_, s, &m)) {
            got.push_back(m.clock.sec);
          }
        }
#else
        const int v = take(i);
        if (v >= 0) {
          got.push_back(v);
        }
#endif
      }
      // The reference model.
      std::vector<int> want;
      for (int id : pending) {
        if (samples[id].bound == t || samples[id].bound < 0) {
          want.push_back(id);
        }
      }
      for (int id : got) {
        const auto & x = samples.at(id);
        if (x.bound >= 0 && x.bound < t) {
          ++earlier_tag;
          why += " tag " + std::to_string(t) + " delivered ID " + std::to_string(id) +
            " of the earlier tag " + std::to_string(x.bound) + ";";
        }
      }
      for (int id : pending) {
        if (samples[id].bound == t && std::find(got.begin(), got.end(), id) == got.end()) {
          ++on_time_dropped;
          why += " tag " + std::to_string(t) + " did not deliver its on-time ID " +
            std::to_string(id) + ";";
        }
      }
      std::sort(got.begin(), got.end());
      std::sort(want.begin(), want.end());
      if (got != want && why.find("model") == std::string::npos) {
        std::string g, m;
        for (int id : got) {
          g += " " + std::to_string(id);
        }
        for (int id : want) {
          m += " " + std::to_string(id);
        }
        why += " model first differs at tag " + std::to_string(t) + ": got [" + g + " ], want [" +
          m + " ];";
      }
      got_all.insert(got_all.end(), got.begin(), got.end());
      if (log.is_open()) {
        log << "seed " << seed << " tag " << t << " k " << k << " got";
        for (int id : got) {
          log << ' ' << id;
        }
        log << " want";
        for (int id : want) {
          log << ' ' << id;
        }
        log << '\n';
      }
      pending.clear();
    }
    ASSERT_TRUE(pending.empty()) << "seed " << seed << ": a sample arrived after the last tag";
    const auto snap = take_stats_snapshot();
    const auto it = snap.topics.find(topic_);
    const uint64_t late = it == snap.topics.end() ? 0 : it->second.late_dropped;
    drops += static_cast<int>(late);
    std::set<int> unique(got_all.begin(), got_all.end());
    if (unique.size() != got_all.size()) {
      why += " a sample was delivered twice;";
    }
    if (reported_ != late || published != got_all.size() + late) {
      ++unreported;
      why += " published " + std::to_string(published) + ", delivered " +
        std::to_string(got_all.size()) + ", late_dropped " + std::to_string(late) +
        ", reported " + std::to_string(reported_) + ": a sample was dropped without a report;";
    }
    if (!why.empty()) {
      mismatches.push_back("seed " + std::to_string(seed) + ":" + why);
    }
    sub_.reset();
    mirror.reset();
    pubs.clear();
  }
  std::printf(
    "[tag differential] schedules=%u (3 writers: %d; late: %d, lost: %d, claimed on time: %d, "
    "untagged extras: %d; late drops: %d)\n"
    "[tag differential] earlier-tag deliveries: %d, on-time samples dropped: %d, schedules "
    "with an unreported drop: %d, schedules that differ from the model: %zu\n",
    kSchedules, writers3, lates, losses, claimed_on_time, extras, drops, earlier_tag,
    on_time_dropped, unreported, mismatches.size());
  std::string first;
  for (size_t i = 0; i < mismatches.size() && i < 3; ++i) {
    first += "\n  " + mismatches[i];
  }
  EXPECT_TRUE(mismatches.empty())
    << mismatches.size() << " schedule(s) break drop by tag; first:" << first;
}

// A fast federate's table judges
// cutoffs on its logical tag. The clock the runtime installs reads the tag in a
// fast federate only, from the peer check on; real time and the one program
// keep the physical clock.
TEST(FastFederateClock, InstalledClockReadsTheLogicalTagInAFastFederate)
{
  namespace rt = ros2_lf_binding::corr_rt;
  constexpr int64_t kTag = 1793241232682377065;  // start + 5 ms, far from now
  rt::reset_for_test();
  ros2_lf_binding::set_lf_tag_for_test(std::make_pair(kTag, 0u));
  ros2_lf_binding::set_lf_fast_for_test(true);
  EXPECT_FALSE(rt::fast_federate()) << "the one program in fast mode is not a federate";
  EXPECT_NE(rt::table_clock(), kTag) << "the one program keeps the physical clock";
  rt::set_federated(true);
  EXPECT_TRUE(rt::fast_federate());
  EXPECT_EQ(rt::table_clock(), kTag)
    << "a fast federate's table clock must be its logical tag, not lf_time_physical";
  ros2_lf_binding::set_lf_tag_for_test(std::make_pair(int64_t{-1}, 0u));
  EXPECT_EQ(rt::table_clock(), 0) << "outside LF (tag -1) the logical clock reads 0";
  ros2_lf_binding::set_lf_tag_for_test(std::make_pair(kTag, 0u));
  ros2_lf_binding::set_lf_fast_for_test(false);
  EXPECT_FALSE(rt::fast_federate());
  EXPECT_NE(rt::table_clock(), kTag) << "a real-time federate keeps the physical clock";
  ros2_lf_binding::set_lf_fast_for_test(true);
  rt::reset_for_test();
  EXPECT_FALSE(rt::fast_federate()) << "reset_for_test clears the federate flag";
  ros2_lf_binding::set_lf_fast_for_test(std::nullopt);
  ros2_lf_binding::set_lf_tag_for_test(std::nullopt);
}

// The arming of the stalled
// sender watch (corr_runtime.cpp, stall_watch_start_impl) had no test that
// fails when it breaks. Each scenario runs in its own process (threadsafe death
// test style), because the watch is a once-only process singleton. The
// receiver has one ingress edge (d = 0, T = 2 ms, lag 2 T) and a 5 ms timer, so
// W = 5 + 0 + 2 + 4 = 11 ms; nothing dispatches after the start, so a healthy
// watch reports one stall about 11 ms after the start time.
extern "C" int64_t lf_time_physical(void);

namespace
{

enum class TimerBound {BeforeStart, AfterStart};

[[noreturn]] void stall_arming_scenario(TimerBound when)
{
  namespace rt = ros2_lf_binding::corr_rt;
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("stall_arming_test_node");
  auto timer = node->create_wall_timer(std::chrono::milliseconds(5), [] {});
  rt::reset_for_test();
  rt::set_federated(true);
  rt::table().add_edge(
    0, 0, 0, 2000000, -1, 0, 0, 0, ros2_lf_binding::corr::Role::INGRESS);
  auto bind_timer = [&] {
      ros2_lf_binding::g_handle_table.clear();
      ros2_lf_binding::g_handle_table.resize(1);
      auto & e = ros2_lf_binding::g_handle_table[0];
      e.kind = ros2_lf_binding::HandleKind::TIMER;
      e.timer = timer;
    };
  const int64_t start = lf_time_physical();
  if (when == TimerBound::BeforeStart) {
    bind_timer();  // a plain node binds its timers at loading, before the start
    rt::stall_watch_start(start);
  } else {
    // A lifecycle node binds its timers on activation, after the RTI start;
    // its first dispatch at (start, 0) arms the watch.
    rt::stall_watch_start(start);
    bind_timer();
    rt::stall_progress(start, 0);
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  while (std::chrono::steady_clock::now() < deadline) {
    if (rt::table().stalls() > 0) {
      std::_Exit(0);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  std::fprintf(
    stderr, "%s\n", when == TimerBound::BeforeStart ?
    "no stall reported 500 ms after the start time: stall_watch_start did not arm the "
    "watch of a federate whose timer was bound before the start" :
    "no stall reported 500 ms after the start time: a timer bound after stall_watch_start "
    "never armed the watch, the start used up the once-only arming without a timer "
    "(lifecycle guard)");
  std::_Exit(1);
}

}  // namespace

TEST(StallArming, WatchArmsFromTheStartTimeWithATimerBoundBeforeIt)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  EXPECT_EXIT(stall_arming_scenario(TimerBound::BeforeStart), ::testing::ExitedWithCode(0), "");
}

TEST(StallArming, LifecycleTimerBoundAfterTheStartStillArmsTheWatch)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  EXPECT_EXIT(stall_arming_scenario(TimerBound::AfterStart), ::testing::ExitedWithCode(0), "");
}

// The stop-due backstop of a
// timer-free federate (corr_runtime.cpp, stall_backstop) had only a runtime
// matrix as evidence. A federate without a timer has no stall bound, so only
// the backstop can report it, once physical time passes stop + W with LF still
// short of its stop tag. The receiver has one ingress edge (d = 0, T = 2 ms,
// L = 100 ms), so W = 2 + 100 = 102 ms; the stop tag is 100 ms after the start.
// The backstop polls every 10 ms, so a report can come late, never early.
extern "C" {
#include "core/environment.h"
}
extern environment_t * g_lf_environments_stub;  // lf_environments_stub.cpp

namespace
{

enum class StopReached {No, Yes};

[[noreturn]] void stall_backstop_scenario(StopReached reached)
{
  namespace rt = ros2_lf_binding::corr_rt;
  constexpr int64_t kStopAfterNs = 100000000;  // 100 ms
  constexpr int64_t kWindowNs = 102000000;  // T + L
  rt::reset_for_test();
  rt::set_federated(true);
  rt::table().add_edge(
    0, 0, 0, 2000000, 100000000, 0, 0, 0, ros2_lf_binding::corr::Role::INGRESS);
  if (rt::table().stall_window_ns() != kWindowNs) {
    std::fprintf(
      stderr, "stall window %lld ns, expected %lld\n",
      static_cast<long long>(rt::table().stall_window_ns()),  // NOLINT(runtime/int)
      static_cast<long long>(kWindowNs));  // NOLINT(runtime/int)
    std::_Exit(4);
  }
  const int64_t start = lf_time_physical();
  static environment_t env{};
  env.start_tag.time = start;
  env.stop_tag.time = start + kStopAfterNs;
  // LF stands at its start tag (an upstream federate stopped granting), or
  // has reached its stop tag and is shutting down.
  env.current_tag.time = reached == StopReached::Yes ? env.stop_tag.time : start;
  g_lf_environments_stub = &env;
  rt::stall_watch_start(start);  // no timer bound: only the backstop can report
  const int64_t stop = env.stop_tag.time;
  // The stall came after the last poll that saw none (last_clean, read before
  // that poll's stalls(), ns past the stop tag) and before the time read after
  // the poll that sees it: a late poll alone cannot tell an early report from a
  // due one.
  int64_t last_clean = start - stop;
  while (lf_time_physical() <= stop) {
    const int64_t polled = lf_time_physical() - stop;
    if (rt::table().stalls() > 0) {
      std::fprintf(
        stderr, "a stall was reported before the stop tag: the backstop does not wait for "
        "stop + W\n");
      std::_Exit(2);
    }
    last_clean = polled;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  while (std::chrono::steady_clock::now() < deadline) {
    const int64_t polled = lf_time_physical() - stop;
    if (rt::table().stalls() > 0) {
      const int64_t past = lf_time_physical() - stop;  // after the read: an upper bound
      if (reached == StopReached::No && past <= kWindowNs) {
        std::fprintf(
          stderr, "a stall was reported %lld ns past the stop tag, inside the %lld ns "
          "window: the backstop does not wait for stop + W\n",
          static_cast<long long>(past), static_cast<long long>(kWindowNs));  // NOLINT(runtime/int)
        std::_Exit(2);
      }
      if (reached == StopReached::Yes) {
        std::fprintf(
          stderr, "a stall was reported after LF reached its stop tag: the backstop "
          "judged a federate that is shutting down\n");
        std::_Exit(3);
      }
      constexpr int64_t kPollGapNs = 20000000;  // 20 ms
      if (last_clean <= kWindowNs && past - last_clean > kPollGapNs) {
        std::fprintf(
          stderr, "inconclusive: no poll between %lld and %lld ns past the stop tag, "
          "across the %lld ns window: the stall may have come inside it (test thread "
          "descheduled)\n",
          static_cast<long long>(last_clean), static_cast<long long>(past),  // NOLINT(runtime/int)
          static_cast<long long>(kWindowNs));  // NOLINT(runtime/int)
        std::_Exit(5);
      }
      std::_Exit(0);
    }
    last_clean = polled;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (reached == StopReached::Yes) {
    std::_Exit(0);
  }
  std::fprintf(
    stderr, "no stall reported 500 ms past the stop tag of a timer-free federate with a "
    "102 ms window: the stop-due backstop did not run\n");
  std::_Exit(1);
}

// Exit 5 says the run could not judge the backstop: the test thread missed its
// polls for more than 20 ms across stop + W, so the stall may have come inside
// the window. A loaded runner causes that while the backstop is correct (the
// flake class), so only that outcome reruns, each time in a
// fresh child (threadsafe style re-executes the binary per EXPECT_EXIT). Every
// other exit code decides on the first try. Three tries: the tries are
// independent processes, so a per-try inconclusive rate p fails the test with
// p^3; 20 runs next to stress-ng --cpu 8 on 24 cores saw no inconclusive try,
// so even p = 0.1 would fail 1 run in 1000, while a backstop
// that always fires inside the window still fails every try with exit 2.
constexpr int kBackstopTries = 3;

void expect_backstop_outcome(StopReached reached)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  for (int attempt = 1; attempt <= kBackstopTries; ++attempt) {
    const bool last = attempt == kBackstopTries;
    int status = -1;
    auto decided_or_retry = [&status, last](int exit_status) {
        status = exit_status;
        if (!WIFEXITED(exit_status)) {
          return false;
        }
        const int code = WEXITSTATUS(exit_status);
        return code == 0 || (code == 5 && !last);
      };
    EXPECT_EXIT(stall_backstop_scenario(reached), decided_or_retry, "");
    if (status == -1) {
      // No child status: in a death-test child this try belongs to another
      // child and was skipped; in the parent gtest already reported the
      // failed spawn. Either way the next try runs.
      continue;
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 5) {
      return;  // decided: 0 passed, anything else already failed above
    }
    if (last) {
      ADD_FAILURE() << "all " << kBackstopTries << " tries were inconclusive (exit 5): the "
        "test thread was descheduled across stop + W in every fresh child, so the backstop "
        "was never judged";
      return;
    }
    std::printf(
      "[ RETRY    ] StallBackstop try %d of %d inconclusive (exit 5, test thread "
      "descheduled across stop + W); rerunning in a fresh child\n", attempt, kBackstopTries);
    std::fflush(stdout);
  }
}

}  // namespace

TEST(StallBackstop, TimerFreeFederatePastItsStopTagIsAStall)
{
  expect_backstop_outcome(StopReached::No);
}

TEST(StallBackstop, FederateThatReachedItsStopTagIsNoStall)
{
  expect_backstop_outcome(StopReached::Yes);
}
