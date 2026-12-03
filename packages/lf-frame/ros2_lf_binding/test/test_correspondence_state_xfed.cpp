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

/// @file test_correspondence_state_xfed.cpp
/// @brief Correspondence state machine (T2): cross-federate
///        egress and ingress tables, stall watch, zero-link edges.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "correspondence.hpp"
#include "correspondence_state_test_helpers.hpp"
#include "rcutils/logging.h"

// --- Cross-federate edges (egress and ingress tables) -------------------------

struct XFixture : ::testing::Test
{
  static constexpr int64_t kD = 5000000;
  static constexpr int64_t kT = 100000000;
  static constexpr int64_t kTag = 1000000000;
  static constexpr int64_t kCut = kTag + kD + kT;
  Table pub{50};
  Table sub{51};
  int64_t pclock = kTag;
  int64_t sclock = kTag;
  const Gid g = gid(9);
  uint64_t next = 0;
  void SetUp() override
  {
    pub.set_clock([this] {return pclock;});
    sub.set_clock([this] {return sclock;});
    pub.add_edge(0, 0, kD, kT, -1, 0, 0, 0, Role::EGRESS);
    sub.add_edge(0, 7, kD, kT, -1, 0, 0, 0, Role::INGRESS);
    pub.register_gid(g);
  }
  uint64_t publish(int64_t tag = kTag)
  {
    pclock = std::max(pclock, tag);  // a non-fast federate publishes at or after its tag
    pub.predict(g, ++next, Origin::ADMITTED, {0}, true, tag);
    pub.commit(g, next, true);
    return next;
  }
  std::vector<XRecord> emit(
    int64_t time = kTag, uint32_t micro = 0, EmitStatus * status = nullptr,
    uint32_t * fresh = nullptr)
  {
    std::vector<XRecord> out;
    uint32_t f = 0;
    const EmitStatus s = pub.emit_remote(0, time, micro, 8, &out, &f);
    if (status != nullptr) {
      *status = s;
    }
    if (fresh != nullptr) {
      *fresh = f;
    }
    return out;
  }
  /// The send at the publishing tag (send_xcorr, d = 0 and d > 0): the
  /// records of one message and its completion number, 0 for no message.
  std::vector<XRecord> send(int64_t time, uint32_t micro, uint64_t * seq)
  {
    std::vector<XRecord> out;
    uint32_t f = 0;
    EXPECT_EQ(pub.emit_remote(0, time, micro, 8, &out, &f, true, seq), EmitStatus::OK);
    EXPECT_EQ(out.empty(), *seq == 0) << "a message without a number, or a number without one";
    return out;
  }
  std::vector<Token> deliver(const std::vector<XRecord> & recs, int64_t pub_time = kTag)
  {
    sub.arrive_remote(0, recs, pub_time, pub_time + kD, 0);
    std::vector<Token> out;
    while (auto tok = sub.pop_released(0, pub_time + kD)) {
      out.push_back(*tok);
      sub.next_wake(0, pub_time + kD);
    }
    return out;
  }
  std::string problems(const Table & t)
  {
    std::string all;
    for (const auto & p : t.reconcile().problems) {
      all += p + "\n";
    }
    return all;
  }
};

// B1: one message per publishing time, cumulative within one microstep, and
// a second microstep of the same time is the D2 collapse.
TEST_F(XFixture, EgressEmitIsCumulativeAndRefusesASecondMicrostep)
{
  publish();
  uint32_t fresh = 0;
  auto first = emit(kTag, 0, nullptr, &fresh);
  ASSERT_EQ(first.size(), 1u);
  EXPECT_EQ(fresh, 1u);
  publish();
  auto second = emit(kTag, 0, nullptr, &fresh);
  ASSERT_EQ(second.size(), 2u) << "LF keeps the last lf_set, so it carries both records";
  EXPECT_EQ(second[0].ordinal, 1u);
  EXPECT_EQ(second[1].ordinal, 2u);
  EXPECT_EQ(fresh, 1u);
  publish();
  EmitStatus st = EmitStatus::OK;
  emit(kTag, 1, &st);
  EXPECT_EQ(st, EmitStatus::COLLAPSE) << "records at (t, 1) after a send at (t, 0)";
  pub.close_epoch();
  EXPECT_NE(problems(pub).find("egress_unsent edge 0: records 3 != sent 2, 1 queued"),
    std::string::npos) << problems(pub);
}

// A relay commits records at several microsteps of time t. One
// flush per time, at t + 1 ns, sends them all in one message.
TEST_F(XFixture, FlushIsDueOncePerTimeAndSendsEveryMicrostep)
{
  EXPECT_FALSE(pub.flush_due(0, kTag)) << "nothing queued";
  publish();
  EXPECT_TRUE(pub.flush_due(0, kTag));
  publish();
  EXPECT_FALSE(pub.flush_due(0, kTag)) << "the flush of this time is already scheduled";
  uint32_t fresh = 0;
  EmitStatus st = EmitStatus::CAP;
  auto out = emit(kTag, 0, &st, &fresh);
  EXPECT_EQ(st, EmitStatus::OK);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(fresh, 2u);
  publish(kTag + kD);
  EXPECT_TRUE(pub.flush_due(0, kTag + kD)) << "a new time needs its own flush";
}

// B_e bounds the records of one publishing reaction, counted at its
// flush_due call. The flush of a relay that publishes once at two microsteps
// sends two records and is within B_e = 1.
TEST(XfedBurst, BurstCountsRecordsPerReactionNotPerFlush)
{
  Table pub{50};
  pub.set_clock([] {return XFixture::kTag;});
  pub.add_edge(0, 0, XFixture::kD, XFixture::kT, -1, 1, 0, 0, Role::EGRESS);
  const Gid g = gid(9);
  pub.register_gid(g);
  uint64_t n = 0;
  auto publish = [&] {
      pub.predict(g, ++n, Origin::ADMITTED, {0}, true, XFixture::kTag);
      pub.commit(g, n, true);
    };
  publish();
  EXPECT_TRUE(pub.flush_due(0, XFixture::kTag));
  publish();
  EXPECT_FALSE(pub.flush_due(0, XFixture::kTag));
  std::vector<XRecord> out;
  uint32_t fresh = 0;
  ASSERT_EQ(pub.emit_remote(0, XFixture::kTag, 0, 8, &out, &fresh), EmitStatus::OK);
  EXPECT_EQ(out.size(), 2u);
  auto problems = [&pub] {
      std::string all;
      for (const auto & p : pub.reconcile().problems) {
        all += p + "\n";
      }
      return all;
    };
  EXPECT_EQ(problems().find("burst_exceeded"), std::string::npos) << problems();
  publish();
  publish();
  EXPECT_TRUE(pub.flush_due(0, XFixture::kTag + XFixture::kD));
  EXPECT_NE(problems().find("burst_exceeded edge 0: 2 records in one reaction > B = 1"),
    std::string::npos) << problems();
}

// A record of another time in the queue means a flush was lost or
// ran late. Sending it with time t would put it on the wrong tag.
TEST_F(XFixture, FlushRefusesARecordOfAnotherTime)
{
  publish(kTag);
  publish(kTag + 1);
  EmitStatus st = EmitStatus::OK;
  auto out = emit(kTag, 0, &st);
  EXPECT_EQ(st, EmitStatus::STALE);
  EXPECT_TRUE(out.empty());
  pub.close_epoch();
  EXPECT_NE(problems(pub).find("egress_unsent edge 0: records 2 != sent 0, 2 queued"),
    std::string::npos) << problems(pub);
}

TEST_F(XFixture, RefusedFlushIsAProblem)
{
  publish();
  ASSERT_TRUE(pub.flush_due(0, kTag));
  pub.flush_refused(0);
  pub.close_epoch();
  EXPECT_NE(problems(pub).find("flush_refused edge 0: 1 flush(es) not scheduled"),
    std::string::npos) << problems(pub);
}

TEST_F(XFixture, EgressEmitAboveTheMessageCapIsRefused)
{
  for (int k = 0; k < 9; ++k) {
    publish();
  }
  EmitStatus st = EmitStatus::OK;
  emit(kTag, 0, &st);
  EXPECT_EQ(st, EmitStatus::CAP);
}

// B2: early sample then record matches, the join hands out that sample.
TEST_F(XFixture, EarlySampleThenRecordIsMatched)
{
  publish();
  sclock = kTag + 1000000;
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(11)), SampleOutcome::RETAINED);
  auto toks = deliver(emit());
  ASSERT_EQ(toks.size(), 1u);
  sclock = kTag + kD;
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(payload_of(out), 11);
  sub.close_epoch();
  pub.close_epoch();
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
  EXPECT_TRUE(pub.reconcile().ok) << problems(pub);
  EXPECT_NE(pub.reconcile().summary.find("\"egress_records\":1,\"egress_sent\":1"),
    std::string::npos) << pub.reconcile().summary;
}

// Records that arrived after their intended tag on a
// decentralized ingress edge end LOST once, and their sample arriving after
// does not revive them. On-time records are not tardy.
TEST_F(XFixture, TardyRecordsEndLostOnceAndTheirSampleDoesNotReviveThem)
{
  publish();
  publish();
  const auto recs = emit();
  ASSERT_EQ(recs.size(), 2u);
  const int64_t late = kTag + kD + 1000000;
  sclock = late;
  sub.arrive_remote(0, recs, kTag, late, 0);
  sub.terminate_tardy(0, recs);
  std::vector<Token> toks;
  while (auto tok = sub.pop_released(0, late)) {
    toks.push_back(*tok);
    sub.next_wake(0, late);
  }
  ASSERT_EQ(toks.size(), 2u);
  Sample out;
  for (const auto & t : toks) {
    EXPECT_TRUE(sub.is_tardy(t));
    EXPECT_EQ(sub.join(t, milliseconds(0), &out), Outcome::LOST);
  }
  EXPECT_NE(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  sub.close_epoch();
  EXPECT_EQ(sub.counts(0).outcomes[Outcome::LOST], 2u);
  EXPECT_EQ(sub.counts(0).missing, 2u);
}

TEST_F(XFixture, OnTimeRecordsAreNotTardy)
{
  publish();
  const auto toks = deliver(emit());
  ASSERT_EQ(toks.size(), 1u);
  EXPECT_FALSE(sub.is_tardy(toks[0]));
}

// B2: a record whose sample never comes, while the writer's next sample does,
// is LOST (one writer delivers in order).
TEST_F(XFixture, RecordWithoutSampleIsLostWhenALaterSampleArrives)
{
  publish();
  publish();
  auto toks = deliver(emit());
  ASSERT_EQ(toks.size(), 2u);
  sclock = kTag + kD;
  EXPECT_EQ(sub.on_sample(0, g, 2, sample(2)), SampleOutcome::RETAINED);
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::LOST);
  EXPECT_EQ(sub.join(toks[1], milliseconds(0), &out), Outcome::MATCHED);
  sub.close_epoch();
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
  EXPECT_EQ(sub.counts(0).missing, 1u);
}

// B2: a duplicate record creates no second expectation.
TEST_F(XFixture, DuplicateRecordIsIgnored)
{
  publish();
  auto recs = emit();
  auto toks = deliver(recs);
  ASSERT_EQ(toks.size(), 1u);
  EXPECT_TRUE(deliver(recs, kTag + 1).empty());
  EXPECT_EQ(sub.counts(0).expectations, 1u);
  sclock = kCut + 1;
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::NOT_READY);
  sub.close_epoch();
  EXPECT_NE(sub.reconcile().summary.find("\"duplicate_records\":1"), std::string::npos) <<
    sub.reconcile().summary;
}

// The ingress cutoff counts from the publication tag. The sender's
// activation of tag t started 60 ms late (it stalled), so S(a) = t + 60 ms. A
// sample taken 1 ms past t + d + T is late although it is 59 ms inside the
// removed sender_start window S(a) + d + T.
TEST_F(XFixture, DeadlineCountsFromThePublicationTag)
{
  constexpr int64_t kStall = 60000000;  // S(a) - t, the sender's stall
  const int64_t s_a = kTag + kStall;
  pclock = s_a;
  pub.predict(g, ++next, Origin::ADMITTED, {0}, true, kTag, s_a);
  pub.commit(g, next, true);
  pub.predict(g, ++next, Origin::ADMITTED, {0}, true, kTag, s_a);
  pub.commit(g, next, true);
  auto recs = emit();
  ASSERT_EQ(recs.size(), 2u);
  EXPECT_EQ(recs[0].act, s_a);
  sclock = kCut - 1;  // ordinal 1 on time against t + d + T
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  sclock = kCut + 1000000;  // ordinal 2 late against t + d + T, early against S(a) + d + T
  sub.on_sample(0, g, 2, sample(2));
  auto toks = deliver(recs);
  ASSERT_EQ(toks.size(), 2u);
  EXPECT_EQ(sub.cutoff(toks[0]), kCut) << "expected t + d + T = " << kCut << ", got " <<
    sub.cutoff(toks[0]) << ": the deadline counted from the activation start S(a) + d + T = " <<
    s_a + kD + kT << ", not from the publication tag";
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED);
  const Outcome j2 = sub.join(toks[1], milliseconds(0), &out);
  EXPECT_NE(j2, Outcome::MATCHED) <<
    "a sample taken 1 ms past t + d + T matched: the deadline counted from the activation "
    "start S(a), not from the publication tag";
}

// The ingress deadline keeps the declared clock bound eps,
// D = t + max(0, d) + T + eps.
TEST_F(XFixture, DeadlineKeepsTheClockBound)
{
  constexpr int64_t kEps = 2000000;  // eps = 2 ms, a declared clock offset bound below T
  constexpr int64_t kStall = 60000000;  // S(a) = t + 60 ms
  sub.set_clock_bound(0, kEps);
  pclock = kTag + kStall;
  pub.predict(g, ++next, Origin::ADMITTED, {0}, true, kTag, kTag + kStall);
  pub.commit(g, next, true);
  auto toks = deliver(emit());
  ASSERT_EQ(toks.size(), 1u);
  EXPECT_EQ(sub.cutoff(toks[0]), kCut + kEps) << "expected t + d + T + eps = " << kCut + kEps <<
    ", got " << sub.cutoff(toks[0]) << " (S(a) + d + T + eps is " << kTag + kStall + kD + kT +
    kEps << ")";
}

// COMPLETE numbering, changed 2026-11-03: with d > 0 the k-th message of a
// time lands on (t + d, k). An activation at microstep 0 that published
// nothing sends no message, so the record sent at microstep 1 is the first
// message of kTag and lands on (kTag + d, 0), the stop tag: delivered.
TEST_F(XFixture, IdleActivationTakesNoReceiveSlotWithDelay)
{
  uint64_t seq = 0;
  EXPECT_TRUE(send(kTag, 0, &seq).empty());
  publish();
  ASSERT_EQ(send(kTag, 1, &seq).size(), 1u);
  EXPECT_EQ(seq, 1u);
  pub.close_epoch(kTag + kD, 0);
  const std::string js = pub.reconcile().summary;
  EXPECT_NE(js.find("\"egress_sent\":1,\"egress_unsent\":0,\"egress_at_stop\":0"),
    std::string::npos) <<
    "the record message is the first of its time and lands on the stop tag, yet it counted "
    "at stop: the activation that published nothing took a receive slot\n" << js;
  EXPECT_NE(js.find("\"completes_sent\":1,\"completes_at_stop\":0"), std::string::npos) << js;
}

// Late COMPLETE: the sender counts the COMPLETE messages that land past the
// stop tag. d > 0: of kTag the first lands on (kTag + d, 0), the second on
// (kTag + d, 1), and the one of kTag + d on (kTag + 2d, 0). Stop (kTag + d, 0)
// leaves one delivered, two at stop.
TEST_F(XFixture, CompletesAtStopWithDelay)
{
  EXPECT_EQ(pub.complete_seq(0, kTag, 0), 1u);
  EXPECT_EQ(pub.complete_seq(0, kTag, 1), 2u);
  EXPECT_EQ(pub.complete_seq(0, kTag + kD, 0), 3u);
  pub.close_epoch(kTag + kD, 0);
  const std::string js = pub.reconcile().summary;
  EXPECT_NE(js.find("\"completes_sent\":3,\"completes_at_stop\":2"), std::string::npos) <<
    "the receiver can see one COMPLETE by the stop tag (late COMPLETE)\n" << js;
}

// Late COMPLETE, d = 0: a message sent at (t, m) lands on (t, m + 1). With
// stop (kTag, 1) the one of microstep 0 lands on the stop tag, the one of
// microstep 1 past it. Older times landed already.
TEST(CompleteAtStop, ZeroDelayCountsMicrostepsAtTheStopTime)
{
  Table t{52};
  t.add_edge(0, 0, 0, 100000000, -1, 0, 0, 0, Role::EGRESS);
  EXPECT_EQ(t.complete_seq(0, 500, 0), 1u);
  EXPECT_EQ(t.complete_seq(0, 1000, 0), 2u);
  EXPECT_EQ(t.complete_seq(0, 1000, 1), 3u);
  t.close_epoch(1000, 1);
  const std::string js = t.reconcile().summary;
  EXPECT_NE(js.find("\"completes_sent\":3,\"completes_at_stop\":1"), std::string::npos) <<
    "only the COMPLETE of (1000, 1) lands past the stop tag (1000, 1) (late COMPLETE)\n" << js;
}

// Late COMPLETE: the receiver reports the last completion number it saw.
TEST_F(XFixture, IngressReportsItsCompleteHigh)
{
  sub.note_complete(0, 1);
  sub.note_complete(0, 2);
  sub.close_epoch();
  EXPECT_NE(sub.reconcile().summary.find("\"complete_high\":2"), std::string::npos) <<
    sub.reconcile().summary;
}

// Stall watch: the stall watch fires once per episode, only past the bound,
// and a new tag starts a new episode.
TEST(StallWatch, FiresOncePerEpisodePastTheBound)
{
  StallWatch w;
  EXPECT_FALSE(w.check(1000, 10)) << "no dispatch yet, nothing stands still";
  w.progress(5, 0, 100);
  EXPECT_FALSE(w.check(110, 10)) << "exactly the bound is not past it";
  w.progress(5, 0, 105);  // another dispatch at the same tag is no progress
  EXPECT_TRUE(w.check(111, 10)) <<
    "logical time stood still 11 ns past a 10 ns bound and no stall was reported (stall watch)";
  EXPECT_FALSE(w.check(500, 10)) << "one report per episode";
  w.progress(6, 0, 600);
  EXPECT_FALSE(w.check(605, 10));
  EXPECT_TRUE(w.check(611, 10)) << "a new tag starts a new episode";
  EXPECT_FALSE(w.check(1u << 30, -1)) << "a negative bound disables the watch";
}

// A run of microsteps at one time is progress. A watch
// keyed on the time alone would report a stall while the tag still advances.
TEST(StallWatch, MicrostepIsProgress)
{
  StallWatch w;
  w.progress(5, 0, 100);
  w.progress(5, 1, 108);
  w.progress(5, 2, 116);
  EXPECT_FALSE(w.check(120, 10)) <<
    "the microstep advanced 4 ns ago, yet a stall was reported (time-only progress)";
  EXPECT_TRUE(w.check(127, 10));
}

// The watch starts at the negotiated start time, before
// any dispatch (corr_rt::stall_watch_start). An upstream that stops before
// the start tag leaves this federate without a single dispatch, so the start
// itself is the origin of the stall, and the first dispatch at (start, 0)
// does not move it.
TEST(StallWatch, StartTimeIsTheOriginBeforeAnyDispatch)
{
  StallWatch w;
  w.progress(1000, 0, 1000);  // armed at the handshake, start due at 1000
  EXPECT_FALSE(w.check(990, 10)) << "a stall reported before the start time was due";
  EXPECT_FALSE(w.check(1010, 10));
  w.progress(1000, 0, 1005);  // the start tag's own dispatch, late by 5 ns
  EXPECT_TRUE(w.check(1011, 10)) <<
    "the start tag stood still 11 ns from its start time, yet no stall was reported";
  w.progress(1001, 0, 1012);
  EXPECT_FALSE(w.check(1020, 10));
}

// Stall watch: W = P + sum over ingress edges of (d + T) + the lag limit
// (2 * the largest T without max_lag). Egress and local edges add nothing,
// and an infinite T or no timer disables the watch.
TEST(StallWatch, BoundAddsPeriodWindowsAndLag)
{
  Table t{53};
  t.add_edge(0, 0, 5, 100, -1, 0, 0, 0, Role::INGRESS);
  t.add_edge(1, 0, 0, 200, -1, 0, 0, 0, Role::INGRESS);
  t.add_edge(2, 0, 7, 300, -1, 0, 0, 0, Role::EGRESS);
  EXPECT_EQ(t.stall_bound_ns(1000), 1000 + 105 + 200 + 2 * 300);
  t.set_clock_bound(0, 40);
  t.set_clock_bound(2, 900);  // egress: its eps is the receiver's, adds nothing here
  EXPECT_EQ(t.stall_bound_ns(1000), 1000 + 105 + 40 + 200 + 2 * 300) <<
    "the ingress clock bound eps is missing from W";
  EXPECT_EQ(t.stall_bound_ns(0), -1) << "no timer, an idle federate may stand still";
  Table inf{54};
  inf.add_edge(0, 0, 5, -1, -1, 0, 0, 0, Role::INGRESS);
  EXPECT_EQ(inf.stall_bound_ns(1000), -1) << "infinite T: a healthy wait has no bound";
  Table none{55};
  none.add_edge(0, 0, 5, 100, -1, 0, 0, 0, Role::EGRESS);
  EXPECT_EQ(none.stall_bound_ns(1000), -1) << "no ingress edge, no upstream to stall";
}

// The timer-free receiver keeps a stop-due window,
// the bound without the timer period, so its stalled upstream is caught.
TEST(StallWatch, WindowCoversTimerFreeReceiver)
{
  Table t{57};
  t.add_edge(0, 0, 5, 100, -1, 0, 0, 0, Role::INGRESS);
  t.add_edge(1, 0, 0, 200, -1, 0, 0, 0, Role::INGRESS);
  t.set_clock_bound(0, 40);
  EXPECT_EQ(t.stall_bound_ns(0), -1) << "the timer watch stays off without a timer";
  EXPECT_EQ(t.stall_window_ns(), 105 + 40 + 200 + 2 * 200) <<
    "a timer-free receiver has no stop-due window";
  EXPECT_EQ(t.stall_window_ns() + 1000, t.stall_bound_ns(1000)) <<
    "the window is W without the timer period";
  Table inf{58};
  inf.add_edge(0, 0, 5, -1, -1, 0, 0, 0, Role::INGRESS);
  EXPECT_EQ(inf.stall_window_ns(), -1) << "infinite T: a healthy wait has no bound";
  Table none{59};
  none.add_edge(0, 0, 5, 100, -1, 0, 0, 0, Role::EGRESS);
  EXPECT_EQ(none.stall_window_ns(), -1) << "no ingress edge, no upstream to stall";
}

// Stall watch: a stall episode fails the reconcile as a CONTROL_FAILURE.
TEST(StallWatch, StallFailsTheReconcile)
{
  Table t{56};
  t.add_edge(0, 0, 5, 100, -1, 0, 0, 0, Role::INGRESS);
  t.note_stall();
  t.close_epoch();
  const auto r = t.reconcile();
  EXPECT_FALSE(r.ok);
  std::string all;
  for (const auto & p : r.problems) {
    all += p + "\n";
  }
  EXPECT_NE(all.find("control_failure stall"), std::string::npos) << all;
  EXPECT_NE(r.summary.find("\"stalls\":1"), std::string::npos) << r.summary;
}

// Regression (c), changed 2026-11-03: an activation that
// published nothing sends no COMPLETE and takes no number. The receiver sees
// 1 and 2 with no gap, takes the next record at its tag and reconciles clean.
TEST_F(XFixture, IdleActivationSendsNoCompleteAndTheReceiverAdvances)
{
  uint64_t seq = 0;
  publish(kTag);
  auto first = send(kTag, 0, &seq);
  ASSERT_EQ(first.size(), 1u);
  ASSERT_EQ(seq, 1u);
  EXPECT_TRUE(sub.note_complete(0, seq).control_failures.empty());
  auto toks = deliver(first, kTag);
  ASSERT_EQ(toks.size(), 1u);
  sclock = kTag + 1;
  ASSERT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED);
  const int64_t idle = kTag + kD;  // published nothing
  EXPECT_TRUE(send(idle, 0, &seq).empty()) << "an activation that published nothing sent";
  EXPECT_EQ(seq, 0u) << "an activation that published nothing took a completion number";
  const int64_t later = kTag + 2 * kD;
  publish(later);
  auto third = send(later, 0, &seq);
  ASSERT_EQ(third.size(), 1u);
  const auto res = sub.note_complete(0, seq);
  EXPECT_TRUE(res.control_failures.empty()) <<
    "CONTROL_FAILURE for completion number " <<
    (res.control_failures.empty() ? 0 : res.control_failures[0]) <<
    ": the idle activation took a number but sent no message";
  toks = deliver(third, later);
  ASSERT_EQ(toks.size(), 1u) << "the receiver did not take the next record after the idle tag";
  sclock = later + 1;
  ASSERT_EQ(sub.on_sample(0, g, 2, sample(2)), SampleOutcome::RETAINED);
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED);
  sub.expect_complete_end(0);
  pub.close_epoch();
  sub.note_complete_end(pub.complete_ends().at(0));
  sub.close_epoch();
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
  EXPECT_NE(sub.reconcile().summary.find("\"completes\":2,\"control_failures\":0,"
    "\"complete_high\":2"), std::string::npos) << sub.reconcile().summary;
}

// Regression (a), changed 2026-11-03: an activation that published sends its COMPLETE
// with the record. The sample never comes in time, so at D = S(a) + d + T
// the join reports it missing, and a sample after D is never handed out.
TEST_F(XFixture, LostSampleOfACompletedActivationIsLostAtItsDeadline)
{
  constexpr int64_t kRun = 60000000;
  const int64_t s_a = kTag;
  pclock = s_a + kRun;
  pub.predict(g, ++next, Origin::ADMITTED, {0}, true, kTag, s_a);
  pub.commit(g, next, true);
  uint64_t seq = 0;
  auto recs = send(kTag, 0, &seq);
  ASSERT_EQ(recs.size(), 1u) <<
    "the activation published, yet its COMPLETE carried no record: no expectation exists "
    "and a lost sample would never be reported";
  EXPECT_EQ(seq, 1u);
  EXPECT_TRUE(sub.note_complete(0, seq).control_failures.empty());
  auto toks = deliver(recs);
  ASSERT_EQ(toks.size(), 1u);
  sclock = kCut + 1;  // 1 ns past D = S(a) + d + T
  EXPECT_NE(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED) <<
    "a sample 1 ns past D = S(a) + d + T was retained for its join";
  Sample out;
  const Outcome o = sub.join(toks[0], milliseconds(0), &out);
  EXPECT_NE(o, Outcome::MATCHED) << "a sample past D = S(a) + d + T was handed out";
  EXPECT_EQ(o, Outcome::NOT_READY) << "the join at D did not report the sample missing";
  EXPECT_EQ(sub.counts(0).missing, 1u) << "the lost sample was not counted missing at D";
  sub.close_epoch();
  EXPECT_EQ(sub.counts(0).missing, 1u) <<
    "after the close the lost sample is not counted missing exactly once";
}

// Regression (b), changed 2026-11-03: with idle activations in between, a COMPLETE
// that never arrives is still a gap in the numbers (CONTROL_FAILURE), and a
// trailing one still fails the end-of-run check.
TEST_F(XFixture, DroppedCompleteIsAGapAndATrailingOneFailsTheEndCheck)
{
  uint64_t seq = 0;
  std::vector<uint64_t> sent;
  for (int i = 0; i < 6; ++i) {
    const int64_t t = kTag + i * kD;
    if (i % 2 == 0) {
      publish(t);  // even ticks publish, odd ticks publish nothing
    }
    send(t, 0, &seq);
    if (seq != 0) {
      sent.push_back(seq);
    }
  }
  ASSERT_EQ(sent, (std::vector<uint64_t>{1, 2, 3}));
  sub.expect_complete_end(0);
  EXPECT_TRUE(sub.note_complete(0, 1).control_failures.empty());
  // number 2 is dropped on the wire
  const auto res = sub.note_complete(0, 3);
  ASSERT_EQ(res.control_failures.size(), 1u) <<
    "a COMPLETE never arrived and no CONTROL_FAILURE was reported";
  EXPECT_EQ(res.control_failures[0], 2u);
  publish(kTag + 6 * kD);
  send(kTag + 6 * kD, 0, &seq);  // number 4 is dropped too, no later one exposes it
  EXPECT_EQ(seq, 4u);
  pub.close_epoch();
  sub.note_complete_end(pub.complete_ends().at(0));
  sub.close_epoch();
  EXPECT_FALSE(sub.reconcile().ok) << "a dropped COMPLETE passed the reconcile";
  EXPECT_NE(problems(sub).find("control_failure edge 0: 1 activation(s) without a COMPLETE "
    "record (2)"), std::string::npos) << problems(sub);
  EXPECT_NE(problems(sub).find("control_failure edge 0: 1 trailing activation(s) without a "
    "COMPLETE record (sender numbered 4, 0 past the stop tag, receiver's last 3)"),
    std::string::npos) << "the trailing dropped COMPLETE passed the end check\n" << problems(sub);
}

// The flush (decentralized d > 0, RCLLF_XFED_FLUSH=1) sends
// one message per time at t + 1 ns. It is that time's COMPLETE record: the
// records of every microstep of t share one completion number, so a flushed
// message dropped on the wire is a gap the receiver reports as
// CONTROL_FAILURE, and a dropped last one fails the end-of-run check. As in
// send_xcorr, a message without a completion number is not accounted.
TEST_F(XFixture, DroppedFlushMessageIsAControlFailure)
{
  auto flush = [this](int64_t t) {
      std::vector<XRecord> out;
      uint32_t f = 0;
      uint64_t seq = 0;
      EXPECT_TRUE(pub.flush_due(0, t));
      EXPECT_EQ(pub.emit_remote(0, t, 0, 8, &out, &f, false, &seq), EmitStatus::OK);
      EXPECT_FALSE(out.empty());
      return seq;
    };
  publish(kTag);  // a relay commits at two microsteps of kTag, one flush sends both
  publish(kTag);
  std::vector<uint64_t> sent;
  sent.push_back(flush(kTag));
  for (int i = 1; i < 4; ++i) {
    publish(kTag + i * kD);
    sent.push_back(flush(kTag + i * kD));
  }
  sub.expect_complete_end(0);
  std::vector<uint64_t> failures;
  for (size_t i = 0; i < sent.size(); ++i) {
    if (i == 1 || i == 3 || sent[i] == 0) {
      continue;  // the 2nd and the last flushed message are dropped on the wire
    }
    const auto res = sub.note_complete(0, sent[i]);
    failures.insert(failures.end(), res.control_failures.begin(), res.control_failures.end());
  }
  ASSERT_EQ(failures, (std::vector<uint64_t>{2})) <<
    "a flushed message was dropped and no CONTROL_FAILURE was reported "
    "(completion numbers sent: " << sent[0] << ", " << sent[1] << ", " << sent[2] << ", " <<
    sent[3] << ")";
  EXPECT_EQ(sent, (std::vector<uint64_t>{1, 2, 3, 4}));
  pub.close_epoch();
  sub.note_complete_end(pub.complete_ends().at(0));
  sub.close_epoch();
  EXPECT_FALSE(sub.reconcile().ok) << "a dropped flushed message passed the reconcile";
  EXPECT_NE(problems(sub).find("control_failure edge 0: 1 trailing activation(s) without a "
    "COMPLETE record (sender numbered 4, 0 past the stop tag, receiver's last 3)"),
    std::string::npos) << "the trailing dropped flush passed the end check\n" << problems(sub);
}

// A flush of time t sends at (t + 1 ns, 0) over `after d - 1 ns`,
// so it lands on (t + d, 0), the 0-th message of t. Stop (kTag + d, 0): the
// flush of kTag lands on the stop tag, the one of kTag + 1 ms past it.
TEST_F(XFixture, FlushCompletesAtStopCountOneMessagePerTime)
{
  for (const int64_t t : {kTag, kTag + 1000000}) {
    publish(t);
    std::vector<XRecord> out;
    uint32_t f = 0;
    uint64_t seq = 0;
    ASSERT_TRUE(pub.flush_due(0, t));
    ASSERT_EQ(pub.emit_remote(0, t, 0, 8, &out, &f, false, &seq), EmitStatus::OK);
    ASSERT_NE(seq, 0u) << "the flush of time " << t << " carries no completion number";
  }
  pub.close_epoch(kTag + kD, 0);
  const std::string js = pub.reconcile().summary;
  EXPECT_NE(js.find("\"completes_sent\":2,\"completes_at_stop\":1"), std::string::npos) <<
    "only the flush of kTag + 1 ms lands past the stop tag\n" << js;
}

// One sequence number per tag, so two sends at one tag (LF keeps the
// last lf_set) share it and a new microstep or time takes the next one.
TEST_F(XFixture, CompleteSeqCountsDistinctTags)
{
  EXPECT_EQ(pub.complete_seq(0, kTag, 0), 1u);
  EXPECT_EQ(pub.complete_seq(0, kTag, 0), 1u);
  EXPECT_EQ(pub.complete_seq(0, kTag, 1), 2u);
  EXPECT_EQ(pub.complete_seq(0, kTag + kD, 0), 3u);
}

// A reaction that published nothing after a
// record-carrying one at the same tag sets nothing, LF keeps the earlier
// lf_set. A third reaction that publishes again sends both records under the
// tag's one completion number.
TEST_F(XFixture, IdleReactionAtSameTagSendsNothingAndKeepsTheTagCumulative)
{
  uint64_t seq = 0;
  publish();
  ASSERT_EQ(send(kTag, 0, &seq).size(), 1u);
  EXPECT_EQ(seq, 1u);
  EXPECT_TRUE(send(kTag, 0, &seq).empty());
  publish();
  EXPECT_EQ(send(kTag, 0, &seq).size(), 2u) << "LF keeps the last lf_set, it carries both";
  EXPECT_EQ(seq, 1u) << "one tag, one completion number";
  EXPECT_TRUE(send(kTag, 1, &seq).empty());
}

// A sender activation whose COMPLETE never arrives is a
// CONTROL_FAILURE, reported once with its sequence number, and the run
// reconcile fails.
TEST_F(XFixture, MissingCompleteIsControlFailure)
{
  EXPECT_TRUE(sub.note_complete(0, 1).control_failures.empty());
  const auto res = sub.note_complete(0, 3);
  ASSERT_EQ(res.control_failures.size(), 1u);
  EXPECT_EQ(res.control_failures[0], 2u);
  EXPECT_EQ(res.control_failure_count, 1u);
  sub.close_epoch();
  EXPECT_FALSE(sub.reconcile().ok);
  EXPECT_NE(problems(sub).find("control_failure edge 0: 1 activation(s) without a COMPLETE "
    "record (2)"), std::string::npos) << problems(sub);
}

// The sender numbered three activations, the
// receiver saw 1 and 2. No later number exposes the gap, so only the sender's
// end-of-run count does, and the receiver's own reconcile fails with it.
TEST_F(XFixture, TrailingMissingCompleteFailsTheReceiversReconcile)
{
  EXPECT_EQ(pub.complete_seq(0, kTag, 0), 1u);
  EXPECT_EQ(pub.complete_seq(0, kTag + kD, 0), 2u);
  EXPECT_EQ(pub.complete_seq(0, kTag + 2 * kD, 0), 3u);
  sub.expect_complete_end(0);
  EXPECT_TRUE(sub.note_complete(0, 1).control_failures.empty());
  EXPECT_TRUE(sub.note_complete(0, 2).control_failures.empty());
  pub.close_epoch();
  const auto ends = pub.complete_ends();
  ASSERT_EQ(ends.size(), 1u);
  EXPECT_EQ(ends[0].due, 3u);
  sub.note_complete_end(ends[0]);
  EXPECT_TRUE(sub.complete_ends_missing().empty());
  sub.close_epoch();
  EXPECT_FALSE(sub.reconcile().ok) << "a trailing COMPLETE lost after the last one passed";
  EXPECT_NE(problems(sub).find("control_failure edge 0: 1 trailing activation(s) without a "
    "COMPLETE record (sender numbered 3, 0 past the stop tag, receiver's last 2)"),
    std::string::npos) << problems(sub);
}

// A sender whose end-of-run count never came (crashed, stalled,
// cut off) fails the receiver's reconcile, it never passes silently.
TEST_F(XFixture, MissingCompleteEndFailsTheReconcile)
{
  sub.expect_complete_end(0);
  EXPECT_TRUE(sub.note_complete(0, 1).control_failures.empty());
  ASSERT_EQ(sub.complete_ends_missing().size(), 1u);
  sub.close_epoch();
  EXPECT_FALSE(sub.reconcile().ok) << "a missing end-of-run count passed";
  EXPECT_NE(problems(sub).find("complete_end_missing edge 0"), std::string::npos) <<
    problems(sub);
}

// Every number up to the count arrived, the reconcile passes.
TEST_F(XFixture, MatchingCompleteEndReconciles)
{
  EXPECT_EQ(pub.complete_seq(0, kTag, 0), 1u);
  EXPECT_EQ(pub.complete_seq(0, kTag + kD, 0), 2u);
  sub.expect_complete_end(0);
  EXPECT_TRUE(sub.note_complete(0, 1).control_failures.empty());
  EXPECT_TRUE(sub.note_complete(0, 2).control_failures.empty());
  pub.close_epoch();
  sub.note_complete_end(pub.complete_ends().at(0));
  sub.close_epoch();
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
}

// A COMPLETE not above the last one is a fault, never a second arrival.
TEST_F(XFixture, DuplicateCompleteIsReported)
{
  EXPECT_FALSE(sub.note_complete(0, 1).duplicate);
  EXPECT_TRUE(sub.note_complete(0, 1).duplicate);
  sub.close_epoch();
  EXPECT_FALSE(sub.reconcile().ok);
  EXPECT_NE(problems(sub).find("duplicate_complete edge 0: 1"), std::string::npos) <<
    problems(sub);
}

// A corrupt huge sequence number lists a bounded number of gaps and
// keeps the exact count, it never loops over the whole range.
TEST_F(XFixture, HugeCompleteGapIsBounded)
{
  const uint64_t seq = uint64_t{1} << 40;
  const auto res = sub.note_complete(0, seq);
  EXPECT_EQ(res.control_failures.size(), 64u);
  EXPECT_EQ(res.control_failure_count, seq - 1);
}

// B3: an unrecorded early sample below the highest record never gets one
// (a refused-origin publication), an unknown writer stays UNRESOLVED.
TEST_F(XFixture, UnrecordedEarlySampleIsUnsupportedAndUnknownWriterUnresolved)
{
  sclock = kTag + 1000000;
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  EXPECT_EQ(sub.on_sample(0, gid(77), 1, sample(9)), SampleOutcome::RETAINED);
  XRecord r;
  r.gid = g;
  r.ordinal = 2;
  auto toks = deliver({r});
  ASSERT_EQ(toks.size(), 1u);
  auto c = sub.counts(0);
  EXPECT_EQ(c.samples[SampleOutcome::UNSUPPORTED], 1u);
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::UNSUPPORTED) <<
    "below the highest record, never recorded";
  sclock = kCut + 1;
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::NOT_READY);
  sub.close_epoch();
  c = sub.counts(0);
  EXPECT_EQ(c.samples[SampleOutcome::UNRESOLVED], 1u);
  EXPECT_EQ(c.samples[SampleOutcome::RETAINED], 0u);
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
}

// B4 (R1-1): a slow receiver stamps a late sample late at intake; the join
// running later still does not match it.
TEST_F(XFixture, SlowReceiverLateSampleIsLateAndMissing)
{
  publish();
  auto toks = deliver(emit());
  sclock = kCut + 1;
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::LATE);
  sclock = kCut + 50000000;
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::NOT_READY);
  EXPECT_EQ(sub.counts(0).missing, 1u);
}

// B4: an early sample stamped after the cutoff (the arrive ran late) is
// released LATE when the record comes, and the ID ends missing.
TEST_F(XFixture, EarlySampleStampedPastTheCutoffIsReleasedLate)
{
  publish();
  sclock = kCut + 10;
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  auto toks = deliver(emit());
  EXPECT_EQ(sub.retained(), 0u);
  EXPECT_EQ(sub.counts(0).samples[SampleOutcome::LATE], 1u);
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::NOT_READY);
  sub.close_epoch();
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
}

// B5 (R1-1): a slow publisher. The activation started 3 T after its
// tag and committed at once, the sample taken 1 ns after the commit. The window
// is t + d + T, so the sample is LATE and the record ends NOT_READY at its
// join: the stall is charged to this edge. The commit lag above L_e is the
// sender's publisher_lag_exceeded report, and the receiver reconciles clean
// (late = lost + reported, no publisher_late counter).
TEST_F(XFixture, SlowPublisherIsLateAtTheReceiver)
{
  pclock = kTag + 3 * kT;  // L_e = 2 T_e
  pub.predict(g, ++next, Origin::ADMITTED, {0}, true, kTag, pclock);
  pub.commit(g, next, true);
  auto recs = emit();
  ASSERT_EQ(recs.size(), 1u);
  sclock = recs[0].phys + 1;
  sub.on_sample(0, g, 1, sample(1));
  auto toks = deliver(recs, kTag);
  ASSERT_EQ(toks.size(), 1u);
  EXPECT_EQ(sub.cutoff(toks[0]), kCut) << "expected t + d + T = " << kCut << ", got " <<
    sub.cutoff(toks[0]) << ": the cutoff counted from the activation start S(a) + d + T = " <<
    kTag + 3 * kT + kD + kT << ", not from the publication tag";
  Sample out;
  EXPECT_NE(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED) <<
    "a sample taken 2 T past t + d + T matched: the cutoff counted from the activation "
    "start, not from the publication tag";
  pub.close_epoch();
  sub.close_epoch();
  EXPECT_NE(problems(pub).find("publisher_lag_exceeded edge 0: 1 commit(s)"),
    std::string::npos) << problems(pub);
  EXPECT_TRUE(sub.reconcile().ok) << "a late sample failed the receiver's reconcile instead of "
    "being reported: " << problems(sub);
  EXPECT_EQ(sub.counts(0).missing, 1u) << "the late sample was not reported missing";
}

// T = 30 ms, L = 60 ms, the activation starts 40 ms after its tag
// (within L) and the sample is taken 2 ms after S(a). The window is
// t + T = t + 30 ms, so the sample, taken at t + 42 ms, is LATE: a start lag
// within L is not on time downstream, L stays a retention and watchdog bound
// only. Both sides reconcile clean, the loss is reported, not refused.
TEST(XfedActivationWindow, ALateStartWithinLIsLateDownstream)
{
  constexpr int64_t kMs = 1000000;
  constexpr int64_t kTag = 1000 * kMs;
  constexpr int64_t kT = 30 * kMs;
  constexpr int64_t kL = 60 * kMs;
  const int64_t s_a = kTag + 40 * kMs;
  int64_t pclock = s_a;
  int64_t sclock = s_a;
  Table pub{70};
  Table sub{71};
  pub.set_clock([&pclock] {return pclock;});
  sub.set_clock([&sclock] {return sclock;});
  pub.add_edge(0, 0, 0, kT, kL, 0, 0, 0, Role::EGRESS);
  sub.add_edge(0, 7, 0, kT, kL, 0, 0, 0, Role::INGRESS);
  const Gid g = gid(9);
  pub.register_gid(g);
  pub.predict(g, 1, Origin::ADMITTED, {0}, true, kTag, s_a);
  pub.commit(g, 1, true);
  std::vector<XRecord> recs;
  uint32_t fresh = 0;
  pub.emit_remote(0, kTag, 0, 8, &recs, &fresh);
  ASSERT_EQ(recs.size(), 1u);
  sclock = s_a + 2 * kMs;
  sub.on_sample(0, g, 1, sample(1));
  sub.arrive_remote(0, recs, kTag, kTag, 0);
  std::vector<Token> toks;
  while (auto tok = sub.pop_released(0, kTag)) {
    toks.push_back(*tok);
    sub.next_wake(0, kTag);
  }
  ASSERT_EQ(toks.size(), 1u);
  EXPECT_EQ(sub.cutoff(toks[0]), kTag + kT) << "expected t + T = " << kTag + kT << ", got " <<
    sub.cutoff(toks[0]) << ": the cutoff counted from the activation start S(a) + T = " <<
    s_a + kT << ", not from the publication tag";
  Sample out;
  EXPECT_NE(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED) <<
    "a sample taken 12 ms past t + T matched: the cutoff counted from the activation start "
    "";
  pub.close_epoch();
  sub.close_epoch();
  EXPECT_TRUE(pub.reconcile().ok && sub.reconcile().ok) <<
    "a tag-anchored late sample failed reconciliation instead of being reported";
  EXPECT_EQ(sub.counts(0).missing, 1u);
}

// Slice item 2: a nonzero logical delay d on an ingress edge.
// The record of tag t is released at t + d, not before, and its cutoff is
// t + d + T. d = 30 ms stands for a modeled actuator delay (/brake_cmd),
// T = 50 ms is the micro system's timeout, S(a) = t + 10 ms a late start.
TEST(XfedActivationWindow, WithDelayReleasesAtTPlusDAndCutsAtTPlusDPlusT)
{
  constexpr int64_t kMs = 1000000;
  constexpr int64_t kTag = 1000 * kMs;
  constexpr int64_t kD = 30 * kMs;
  constexpr int64_t kT = 50 * kMs;
  const int64_t s_a = kTag + 10 * kMs;
  int64_t pclock = s_a;
  int64_t sclock = s_a;
  Table pub{72};
  Table sub{73};
  pub.set_clock([&pclock] {return pclock;});
  sub.set_clock([&sclock] {return sclock;});
  pub.add_edge(0, 0, kD, kT, -1, 0, 0, 0, Role::EGRESS);
  sub.add_edge(0, 7, kD, kT, -1, 0, 0, 0, Role::INGRESS);
  const Gid g = gid(9);
  pub.register_gid(g);
  pub.predict(g, 1, Origin::ADMITTED, {0}, true, kTag, s_a);
  pub.commit(g, 1, true);
  std::vector<XRecord> recs;
  uint32_t fresh = 0;
  pub.emit_remote(0, kTag, 0, 8, &recs, &fresh);
  ASSERT_EQ(recs.size(), 1u);
  sclock = kTag + kD + kT - 1;  // on time against t + d + T
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  sub.arrive_remote(0, recs, kTag, kTag + kD, 0);
  EXPECT_FALSE(sub.pop_released(0, kTag + kD - 1).has_value()) <<
    "the record of tag t was released before t + d";
  auto tok = sub.pop_released(0, kTag + kD);
  ASSERT_TRUE(tok.has_value()) << "the record of tag t was not released at t + d";
  EXPECT_EQ(sub.cutoff(*tok), kTag + kD + kT) << "expected t + d + T = " << kTag + kD + kT <<
    ", got " << sub.cutoff(*tok) << " (S(a) + d + T is " << s_a + kD + kT << ")";
  Sample out;
  EXPECT_EQ(sub.join(*tok, milliseconds(0), &out), Outcome::MATCHED);
}

// B7 (R1-4): a sample after its ID ended missing is LATE, never retained as
// early, also once the key left the tombstone ring.
TEST_F(XFixture, SampleAfterItsIdEndedMissingIsLate)
{
  publish();
  auto toks = deliver(emit());
  sclock = kCut + 1;
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::NOT_READY);
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::LATE);
  for (int64_t k = 1; k <= 70; ++k) {  // push ordinal 1 out of the ring
    publish(kTag + k * 1000000);
    for (const auto & tok : deliver(emit(kTag + k * 1000000), kTag + k * 1000000)) {
      sclock = kCut + k * 1000000 + 1;
      EXPECT_EQ(sub.join(tok, milliseconds(0), &out), Outcome::NOT_READY);
    }
  }
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::LATE);
  EXPECT_EQ(sub.retained(), 0u);
}

// B8 (R1-5): the publisher reconcile is cumulative over the epoch.
TEST_F(XFixture, EgressReconcileCountsUnsentRecords)
{
  publish();
  emit(kTag);
  publish(kTag + 1000000);
  pub.close_epoch();
  auto r = pub.reconcile();
  EXPECT_FALSE(r.ok);
  EXPECT_NE(problems(pub).find("egress_unsent edge 0: records 2 != sent 1, 1 queued at close"),
    std::string::npos) << problems(pub);

  Table all{52};
  all.add_edge(0, 0, kD, kT, -1, 0, 0, 0, Role::EGRESS);
  all.register_gid(g);
  all.set_clock([] {return kTag + 3;});
  for (int64_t k = 1; k <= 3; ++k) {
    all.predict(g, k, Origin::ADMITTED, {0}, true, kTag + k);
    all.commit(g, k, true);
    std::vector<XRecord> out;
    uint32_t fresh = 0;
    EXPECT_EQ(all.emit_remote(0, kTag + k, 0, 8, &out, &fresh), EmitStatus::OK);
  }
  all.close_epoch();
  EXPECT_TRUE(all.reconcile().ok) << all.reconcile().summary;
}

// A record committed at the stop tag's time has its flush at
// (stop time + 1 ns, 0), after the stop tag, so LF never runs it. It is
// retained at stop and named in the summary, not an invariant break. SIGINT
// shape: the flush was scheduled and LF cleared it at stop.
TEST_F(XFixture, EgressRecordAtTheStopTimeIsRetainedAtStop)
{
  constexpr int64_t kStop = kTag + 2 * kD;  // the kTag record lands before the stop
  publish();
  ASSERT_TRUE(pub.flush_due(0, kTag));
  emit(kTag);
  publish(kStop);  // the last publishing reaction, at the stop tag
  publish(kStop);
  ASSERT_TRUE(pub.flush_due(0, kStop));
  pub.close_epoch(kStop);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":3,\"egress_sent\":1,\"egress_unsent\":0,\"egress_at_stop\":2,"
      "\"flushes_at_stop\":0"),
    std::string::npos) << r.summary;
}

// A record of t < stop time is flushed at t + 1 ns and sent, but
// it lands on t + d. Past the stop tag LF drops it, so the receiver never
// expects it. It is at stop, not sent, and a record landing on the stop time
// itself is sent.
TEST_F(XFixture, SentRecordLandingPastTheStopTagIsAtStop)
{
  constexpr int64_t kStop = kTag + kD;
  publish(kTag);
  ASSERT_TRUE(pub.flush_due(0, kTag));
  emit(kTag);
  publish(kTag + 1);
  ASSERT_TRUE(pub.flush_due(0, kTag + 1));
  publish(kTag + 1);  // a second reaction at the same time, one flush
  EXPECT_FALSE(pub.flush_due(0, kTag + 1));
  EXPECT_EQ(emit(kTag + 1).size(), 2u);
  pub.close_epoch(kStop);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":3,\"egress_sent\":1,\"egress_unsent\":0,\"egress_at_stop\":2,"),
    std::string::npos) << r.summary;
}

// An edge with d = 0. `after 0` maps (t, m) to
// (t, m + 1), so each microstep sends its own message and nothing collapses.
struct ZFixture : XFixture
{
  void SetUp() override
  {
    pub.set_clock([this] {return pclock;});
    sub.set_clock([this] {return sclock;});
    pub.add_edge(0, 0, 0, kT, -1, 0, 0, 0, Role::EGRESS);
    sub.add_edge(0, 7, 0, kT, -1, 0, 0, 0, Role::INGRESS);
    pub.register_gid(g);
  }
};

TEST_F(ZFixture, ZeroDelayEgressSendsEachMicrostepItsOwnMessage)
{
  publish();
  EmitStatus st = EmitStatus::OK;
  EXPECT_EQ(emit(kTag, 0, &st).size(), 1u);
  publish();
  auto second = emit(kTag, 1, &st);
  ASSERT_EQ(st, EmitStatus::OK) << "d = 0: (t, 1) is a new message, not a collapse "
    "(status " << static_cast<int>(st) << ")";
  ASSERT_EQ(second.size(), 1u) << "a new microstep starts a new message";
  EXPECT_EQ(second[0].ordinal, 2u);
  publish();
  EXPECT_EQ(emit(kTag, 1, &st).size(), 2u) << "cumulative within one (t, m)";
  // The receiver takes each message at its own time, pub_time + 0.
  sub.arrive_remote(0, second, kTag, kTag, 0);
  ASSERT_TRUE(sub.pop_released(0, kTag).has_value());
  pub.close_epoch();
  EXPECT_TRUE(pub.reconcile().ok) << problems(pub);
  EXPECT_NE(pub.reconcile().summary.find(
      "\"egress_records\":3,\"egress_sent\":3,\"egress_unsent\":0,\"egress_at_stop\":0,"),
    std::string::npos) << pub.reconcile().summary;
}

// A timeout stops at (T, 0). A record sent there lands on
// (T, 1), past the stop tag, so LF drops it: at stop, never sent. A record of
// an earlier time landed before the stop and counts as sent. Same rule as d > 0.
TEST_F(ZFixture, ZeroDelayRecordAtTheStopTagIsAtStop)
{
  constexpr int64_t kStop = kTag + 1000000;
  publish(kTag);
  emit(kTag);
  publish(kStop);
  emit(kStop);
  pub.close_epoch(kStop);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":2,\"egress_sent\":1,\"egress_unsent\":0,\"egress_at_stop\":1,"),
    std::string::npos) << "d = 0 stop accounting: " << r.summary;
}

// A stop tag (T, 2), as a requested stop negotiates it. Records
// sent at (T, 0) and (T, 1) land on (T, 1) and (T, 2) and are delivered; the
// one sent at (T, 2) lands past the stop tag.
TEST_F(ZFixture, ZeroDelayStopTagMicrostepDecidesDelivery)
{
  constexpr int64_t kStop = kTag + 1000000;
  for (uint32_t m = 0; m < 3; ++m) {
    publish(kStop);
    emit(kStop, m);
  }
  pub.close_epoch(kStop, 2);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":3,\"egress_sent\":2,\"egress_unsent\":0,\"egress_at_stop\":1,"),
    std::string::npos) << r.summary;
}

// A centralized d = 0 edge: its record link is a plain zero-delay
// connection, so a message sent at (t, m) lands on (t, m) itself, on both
// sides (set_zero_link). The egress once kept the `after 0` rule, so at
// a timeout stop (T, 0) it counted the message of (T, 0) at stop while the
// receiver took it.
struct ZeroLinkFixture : ZFixture
{
  void SetUp() override
  {
    ZFixture::SetUp();
    pub.set_zero_link(0);
    sub.set_zero_link(0);
  }
};

// Timeout stop (T, 0): the message of (T, 0) lands on the stop tag and is
// delivered. Its record and its COMPLETE are sent, not at stop.
TEST_F(ZeroLinkFixture, MessageAtTheTimeoutStopTagIsDelivered)
{
  constexpr int64_t kStop = kTag + 1000000;
  uint64_t seq = 0;
  publish(kTag);
  send(kTag, 0, &seq);
  publish(kStop);
  send(kStop, 0, &seq);
  pub.close_epoch(kStop, 0);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":2,\"egress_sent\":2,\"egress_unsent\":0,\"egress_at_stop\":0,"),
    std::string::npos) << "zero-delay link stop accounting: " << r.summary;
  EXPECT_NE(r.summary.find("\"completes_sent\":2,\"completes_at_stop\":0"), std::string::npos) <<
    r.summary;
}

// Stop tag (T, 1): the messages of (T, 0) and (T, 1) land on or before it,
// the one of (T, 2) past it.
TEST_F(ZeroLinkFixture, StopTagMicrostepDecidesDelivery)
{
  constexpr int64_t kStop = kTag + 1000000;
  uint64_t seq = 0;
  for (uint32_t m = 0; m < 3; ++m) {
    publish(kStop);
    send(kStop, m, &seq);
  }
  pub.close_epoch(kStop, 1);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":3,\"egress_sent\":2,\"egress_unsent\":0,\"egress_at_stop\":1,"),
    std::string::npos) << r.summary;
  EXPECT_NE(r.summary.find("\"completes_sent\":3,\"completes_at_stop\":1"), std::string::npos) <<
    r.summary;
}

// End to end: the receiver takes the COMPLETE of the timeout
// stop tag (T, 0); the sender's end-of-run count must include it.
TEST_F(ZeroLinkFixture, TimeoutStopCompleteAccountingAgrees)
{
  constexpr int64_t kStop = kTag + 1000000;
  uint64_t seq = 0;
  publish(kTag);
  send(kTag, 0, &seq);
  sub.note_complete(0, seq);
  publish(kStop);
  send(kStop, 0, &seq);
  sub.note_complete(0, seq);
  sub.expect_complete_end(0);
  pub.close_epoch(kStop, 0);
  sub.note_complete_end(pub.complete_ends().at(0));
  sub.close_epoch(kStop, 0);
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
}

// By default the publishing reaction sends over
// `after d` itself, so (t, 1) after a send at (t, 0) is a new message, not
// the D2 collapse. The receiver queues it at (t + d, 1) (reactor-c patch 0002).
TEST_F(XFixture, PubEgressSendsEachMicrostepItsOwnMessage)
{
  std::vector<XRecord> out;
  uint32_t fresh = 0;
  publish();
  ASSERT_EQ(pub.emit_remote(0, kTag, 0, 8, &out, &fresh, true), EmitStatus::OK);
  ASSERT_EQ(out.size(), 1u);
  publish();
  const EmitStatus st = pub.emit_remote(0, kTag, 1, 8, &out, &fresh, true);
  ASSERT_EQ(st, EmitStatus::OK) << "PUB: (t, 1) is a new message, not a collapse "
    "(status " << static_cast<int>(st) << ")";
  ASSERT_EQ(out.size(), 1u) << "a new microstep starts a new message";
  EXPECT_EQ(out[0].ordinal, 2u);
  EXPECT_EQ(fresh, 1u) << "each record is sent once";
  // Both messages carry time t, the receiver takes each at t + d.
  sub.arrive_remote(0, out, kTag, kTag + kD, 0);
  sclock = kTag + kD;
  EXPECT_TRUE(sub.pop_released(0, kTag + kD).has_value());
}

// Messages of time t sent at (t, 0) and (t, 1) land on (t + d, 0) and
// (t + d, 1). For t + d the stop time and a timeout stop tag (t + d, 0), the
// second is past the stop tag: LF drops it, so it is at stop, not sent.
TEST_F(XFixture, PubSecondMessageOfTheStopTimeIsAtStop)
{
  constexpr int64_t kStop = kTag + kD;
  std::vector<XRecord> out;
  uint32_t fresh = 0;
  publish();
  ASSERT_EQ(pub.emit_remote(0, kTag, 0, 8, &out, &fresh, true), EmitStatus::OK);
  publish();
  ASSERT_EQ(pub.emit_remote(0, kTag, 1, 8, &out, &fresh, true), EmitStatus::OK);
  pub.close_epoch(kStop, 0);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":2,\"egress_sent\":1,\"egress_unsent\":0,\"egress_at_stop\":1,"),
    std::string::npos) << "PUB stop accounting, stop tag (t + d, 0): " << r.summary;
}

// A send at the stop time itself must not drop
// the history of time stop - d before close_epoch reads it. Messages of time
// t at (t, 0) and (t, 1), then one at (t + d, 0), timeout stop (t + d, 0):
// the second of t lands on (t + d, 1) and the one of t + d on (t + 2d, 0),
// both past the stop tag.
TEST_F(XFixture, PubSendAtTheStopTimeKeepsTheMessagesOfStopMinusD)
{
  constexpr int64_t kStop = kTag + kD;
  std::vector<XRecord> out;
  uint32_t fresh = 0;
  publish();
  ASSERT_EQ(pub.emit_remote(0, kTag, 0, 8, &out, &fresh, true), EmitStatus::OK);
  publish();
  ASSERT_EQ(pub.emit_remote(0, kTag, 1, 8, &out, &fresh, true), EmitStatus::OK);
  publish(kStop);
  ASSERT_EQ(pub.emit_remote(0, kStop, 0, 8, &out, &fresh, true), EmitStatus::OK);
  pub.close_epoch(kStop, 0);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":3,\"egress_sent\":1,\"egress_unsent\":0,\"egress_at_stop\":2,"),
    std::string::npos) << "PUB stop accounting after a send at the stop time: " << r.summary;
}

TEST_F(XFixture, PubBothMessagesLandBeforeAStopTagAtMicrostepOne)
{
  constexpr int64_t kStop = kTag + kD;
  std::vector<XRecord> out;
  uint32_t fresh = 0;
  publish();
  ASSERT_EQ(pub.emit_remote(0, kTag, 0, 8, &out, &fresh, true), EmitStatus::OK);
  publish();
  ASSERT_EQ(pub.emit_remote(0, kTag, 1, 8, &out, &fresh, true), EmitStatus::OK);
  pub.close_epoch(kStop, 1);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":2,\"egress_sent\":2,\"egress_unsent\":0,\"egress_at_stop\":0,"),
    std::string::npos) << "PUB stop accounting, stop tag (t + d, 1): " << r.summary;
}

// Self-stop shape: the publishing reaction requested the stop, so
// lf_schedule refused the flush. A refused flush of the stop time is at stop.
TEST_F(XFixture, RefusedFlushAtTheStopTimeIsRetainedAtStop)
{
  constexpr int64_t kStop = kTag + 1000000;
  publish(kStop);
  ASSERT_TRUE(pub.flush_due(0, kStop));
  pub.flush_refused(0);
  pub.close_epoch(kStop);
  const auto r = pub.reconcile();
  EXPECT_TRUE(r.ok) << problems(pub);
  EXPECT_NE(r.summary.find(
      "\"egress_records\":1,\"egress_sent\":0,\"egress_unsent\":0,\"egress_at_stop\":1,"
      "\"flushes_at_stop\":1"),
    std::string::npos) << r.summary;
}

// A record 1 ns before the stop time had its flush at the stop
// tag's time, which LF runs. Left queued it is a lost flush, and a refused
// flush of that time stays refused.
TEST_F(XFixture, EgressRecordBeforeTheStopTimeStaysUnsent)
{
  constexpr int64_t kStop = kTag + 1000000;
  publish(kStop - 1);
  ASSERT_TRUE(pub.flush_due(0, kStop - 1));
  pub.flush_refused(0);
  publish(kStop);
  pub.close_epoch(kStop);
  EXPECT_FALSE(pub.reconcile().ok);
  const std::string p = problems(pub);
  EXPECT_NE(p.find("egress_unsent edge 0: records 2 != sent 0 + 1 at stop, 1 queued at close"),
    std::string::npos) << p;
  EXPECT_NE(p.find("flush_refused edge 0: 1 flush(es) not scheduled"), std::string::npos) << p;
}

// No reaction runs at a time after the stop time, so a
// record or refused flush later than it means a wrong stop time. It is not
// retained at stop, reconcile reports it.
TEST_F(XFixture, EgressRecordAfterTheStopTimeStaysUnsent)
{
  constexpr int64_t kStop = kTag + 1000000;
  publish(kStop + 1);
  ASSERT_TRUE(pub.flush_due(0, kStop + 1));
  pub.flush_refused(0);
  pub.close_epoch(kStop);
  EXPECT_FALSE(pub.reconcile().ok);
  const std::string p = problems(pub);
  EXPECT_NE(p.find("egress_unsent edge 0: records 1 != sent 0, 1 queued at close"),
    std::string::npos) << p;
  EXPECT_NE(p.find("flush_refused edge 0: 1 flush(es) not scheduled"), std::string::npos) << p;
}

// Overload: the publisher federate keeps its period, the
// subscriber works 15 ms per matched sample every 10 ms. Each DDS sample
// lands 1 ms after its tag, long before the record reaches the subscriber's
// lagging logical time. Every sample was taken 1 ms after its
// publish moment, within T, so time never declares an ID lost however far the
// worker lags. The outstanding work is bounded by the retain cap N_e = 22: a sample
// that finds it full ends OVERFLOW, and the lag above L_e is reported.
TEST_F(XFixture, OverloadedIngressLosesOnlyToTheRetainCapNeverToTime)
{
  constexpr int64_t kP = 10000000;
  constexpr int64_t kWork = 15000000;
  constexpr int kN = 200;
  Table s{53};
  int64_t clock = kTag;
  s.set_clock([&clock] {return clock;});
  s.add_edge(0, 7, kD, kT, -1, 0, 22, 0, Role::INGRESS);
  int64_t now = kTag;  // the subscriber's physical time
  int fed = 0;         // samples handed to the ingress so far
  uint64_t matched = 0;
  uint64_t missing = 0;
  for (int k = 0; k < kN; ++k) {
    const int64_t tag = kTag + k * kP;
    const int64_t at = tag + kD;  // the record's logical arrival
    now = std::max(now, at);
    for (; fed < kN && kTag + fed * kP + 1000000 <= now; ++fed) {
      clock = kTag + fed * kP + 1000000;  // the ingress thread stamps on arrival
      s.on_sample(0, g, static_cast<uint64_t>(fed + 1), sample(fed));
    }
    clock = now;
    XRecord r;
    r.gid = g;
    r.ordinal = static_cast<uint64_t>(k + 1);
    r.phys = tag;  // the publisher keeps its period: it commits at the tag
    r.tag = tag;
    s.arrive_remote(0, {r}, tag, at, 0);
    while (auto tok = s.pop_released(0, at)) {
      s.note_lag(0, at, now - at, "start");
      Sample out;
      const Outcome o = s.join(*tok, milliseconds(0), &out);
      if (o == Outcome::MATCHED) {
        ++matched;
        now += kWork;
        clock = now;
      } else {
        ++missing;
      }
      s.note_lag(0, at, now - at, "complete");
      s.next_wake(0, at);
    }
  }
  s.close_epoch();
  auto c = s.counts(0);
  EXPECT_EQ(matched + missing, static_cast<uint64_t>(kN));
  EXPECT_EQ(c.samples[SampleOutcome::LATE], 0u)
    << "on-time sample(s) declared LATE because the worker lagged";
  EXPECT_EQ(c.missing, c.samples[SampleOutcome::OVERFLOW]) << "every miss is a retain overflow";
  EXPECT_GT(c.missing, 0u) << "the overload must hit the retain cap";
  EXPECT_EQ(c.samples[SampleOutcome::UNSUPPORTED], 0u);
  EXPECT_NE(problems(s).find("worker_lag_exceeded edge 0"), std::string::npos) << problems(s);
}

// The receiver runs eps behind the publisher at most. A sample stamped
// before its tag on the receiver's clock is still before its cutoff after
// stamp + d + T, so it must not be shed until stamp + eps + d + T.
TEST_F(XFixture, EarlySampleIsNotShedBeforeItsCutoffUnderAClockBound)
{
  constexpr int64_t kEps = 2000000;
  constexpr int64_t kTag2 = kTag + kT;
  sub.set_clock_bound(0, kEps);
  publish();
  auto rec1 = emit();
  sclock = kTag - 1000000;  // the receiver's clock is 1 ms behind the publisher's
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  publish(kTag2);
  auto rec2 = emit(kTag2);
  sclock = kCut - 500000;  // past stamp + d + T of ordinal 1, before its cutoff
  EXPECT_EQ(sub.on_sample(0, g, 2, sample(2)), SampleOutcome::RETAINED);
  EXPECT_EQ(sub.retained(), 2u) << "ordinal 1 shed before its cutoff";
  EXPECT_EQ(sub.counts(0).samples[SampleOutcome::LATE], 0u);
  auto toks = deliver(rec1);
  ASSERT_EQ(toks.size(), 1u);
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(payload_of(out), 1);
  sub.close_epoch();
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
}

// The early sample was taken before its cutoff. Time going
// on past stamp + eps + d + T before its record comes changes nothing.
TEST_F(XFixture, EarlySampleStaysPastStampPlusTheClockBound)
{
  constexpr int64_t kEps = 2000000;
  constexpr int64_t kTag2 = kTag + kT;
  sub.set_clock_bound(0, kEps);
  publish();
  auto rec1 = emit();
  sclock = kTag - 1000000;
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  publish(kTag2);
  emit(kTag2);
  sclock = kTag - 1000000 + kEps + kD + kT + 1;
  EXPECT_EQ(sub.on_sample(0, g, 2, sample(2)), SampleOutcome::RETAINED);
  EXPECT_EQ(sub.retained(), 2u) << "ordinal 1 shed at stamp + eps + d + T";
  EXPECT_EQ(sub.counts(0).samples[SampleOutcome::LATE], 0u);
  auto toks = deliver(rec1);
  ASSERT_EQ(toks.size(), 1u);
  Sample out;
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(payload_of(out), 1);
}

// The fed1host t30 idxradar run shape. The camera sample arrived
// 1 ms after its tag, but the receiving worker was blocked in the tracker
// drain until the dropped radar's cutoff, so the camera record was processed
// after the camera cutoff. The sample was taken in time and must match. Before
// The next intake shed it LATE (stamp + d + T passed) and the record then
// declared camera ordinal 20 lost next to the one radar drop.
TEST_F(XFixture, OnTimeEarlySampleMatchesWhenItsRecordIsProcessedPastTheCutoff)
{
  constexpr int64_t kTag2 = kTag + kT;
  publish();
  auto rec1 = emit();
  sclock = kTag + 1000000;
  EXPECT_EQ(sub.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  publish(kTag2);
  auto rec2 = emit(kTag2);
  sclock = kCut + 1000001;  // past stamp + d + T of ordinal 1, before the cutoff of 2
  EXPECT_EQ(sub.on_sample(0, g, 2, sample(2)), SampleOutcome::RETAINED);
  EXPECT_EQ(sub.retained(), 2u) << "ordinal 1 shed at the intake of ordinal 2";
  EXPECT_EQ(sub.counts(0).samples[SampleOutcome::LATE], 0u);
  auto toks = deliver(rec1);  // processed at kCut + 1000001, past ordinal 1's cutoff
  ASSERT_EQ(toks.size(), 1u);
  Sample out;
  const Outcome j1 = sub.join(toks[0], milliseconds(0), &out);
  EXPECT_EQ(j1, Outcome::MATCHED) << "the on-time ordinal 1 ended " <<
    outcome_msg(Outcome::MATCHED, j1) << ": declared lost because its record was processed "
    "after the cutoff although its sample was taken before it";
  EXPECT_EQ(out.message ? payload_of(out) : -1, 1);
  toks = deliver(rec2, kTag2);
  ASSERT_EQ(toks.size(), 1u);
  EXPECT_EQ(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(payload_of(out), 2);
  sub.close_epoch();
  auto c = sub.counts(0);
  EXPECT_EQ(c.missing, 0u);
  EXPECT_EQ(c.samples[SampleOutcome::UNSUPPORTED], 0u);
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
}

/// An ingress edge's early sample from a replaced reader.
/// Its record brings the publish tag, so the sample is STALE_READER then and
/// the record stays open and ends missing. Before the fix the record adopted
/// the old reader's sample and MATCHED.
TEST_F(XFixture, AReplacedReadersEarlySampleIsStaleWhenItsRecordComes)
{
  sub.set_sub_rebind(0);
  sub.note_reader_created(0, kTag - 50);
  sub.note_reader_created(0, kTag - 10);
  publish();
  auto rec = emit();
  sclock = kTag + 1000000;
  EXPECT_EQ(
    sub.on_sample(0, g, 1, sample(1), nullptr, nullptr, kTag - 50), SampleOutcome::RETAINED)
    << "no record yet, so no publish tag";
  auto toks = deliver(rec);
  ASSERT_EQ(toks.size(), 1u);
  Sample out;
  EXPECT_NE(sub.join(toks[0], milliseconds(0), &out), Outcome::MATCHED)
    << "the record adopted the replaced reader's early sample";
  auto c = sub.counts(0);
  EXPECT_EQ(c.samples[SampleOutcome::STALE_READER], 1u);
  EXPECT_EQ(c.samples[SampleOutcome::RETAINED], 0u);
  sub.close_epoch();
  EXPECT_TRUE(sub.reconcile().ok) << problems(sub);
}

// --- Fan-in groups (several publishers into one subscription) -----------------

// A remote writer's record history kept the newest 1024
// recorded ordinals and took every older ordinal as recorded, so a sample of
// an old ordinal that never had a record (a refused origin) read LATE instead
// of UNSUPPORTED. The history is now exact for the whole run.
TEST_F(XFixture, AnOldOrdinalWithoutARecordStaysUnsupportedAfterManyRecords)
{
  constexpr uint64_t kN = 1100;  // more than the old 1024 kept ordinals
  constexpr uint64_t kGap = 5;   // the publication that made no record
  std::vector<XRecord> recs;
  for (uint64_t o = 1; o <= kN; ++o) {
    if (o != kGap) {
      recs.push_back(XRecord{g, o, kTag, kTag});
    }
  }
  deliver(recs);
  sclock = kCut + 1;
  SampleOutcome o = sub.on_sample(0, g, kGap, sample(5));
  EXPECT_EQ(o, SampleOutcome::UNSUPPORTED)
    << "ordinal " << kGap << " never had a record but is reported " <<
    ros2_lf_binding::corr::sample_outcome_name(o) << " after " << kN - 1 << " records";
  o = sub.on_sample(0, g, 3, sample(3));
  EXPECT_EQ(o, SampleOutcome::LATE) << "ordinal 3 had a record and its cutoff passed";
  o = sub.on_sample(0, g, kN + 1, sample(6));  // above the highest record: early
  EXPECT_EQ(o, SampleOutcome::RETAINED);
}

// The reconcile JSON names at most 64 missing keys per edge and
// gave no sign that the list was cut. It now says so next to missing_total.
TEST_F(XFixture, ReconcileMarksATruncatedMissingList)
{
  constexpr uint64_t kN = 100;  // above the 64 keys listed
  sclock = kCut + 1;  // past every cutoff, no sample ever came
  Sample out;
  size_t joined = 0;
  for (uint64_t o = 1; o <= kN; o += 4) {  // the records of one tag, four at a time
    std::vector<XRecord> recs;
    for (uint64_t k = o; k < o + 4; ++k) {
      recs.push_back(XRecord{g, k, kTag, kTag});
    }
    for (const auto & tok : deliver(recs)) {
      EXPECT_NE(sub.join(tok, milliseconds(0), &out), Outcome::MATCHED);
      ++joined;
    }
  }
  ASSERT_EQ(joined, kN);
  sub.close_epoch();
  ASSERT_EQ(sub.counts(0).missing, kN);
  const std::string js = sub.reconcile().summary;
  size_t listed = 0;
  for (size_t at = js.find("\"ordinal\":"); at != std::string::npos;
    at = js.find("\"ordinal\":", at + 1))
  {
    ++listed;
  }
  EXPECT_EQ(listed, 64u) << js;
  EXPECT_NE(js.find("\"missing_total\":100,"), std::string::npos) << js;
  EXPECT_NE(js.find("\"missing_truncated\":true"), std::string::npos) <<
    "the reconcile summary lists " << listed << " of " << kN <<
    " missing IDs and does not say the list is truncated: " << js;
  EXPECT_NE(js.find("\"pending_truncated\":false"), std::string::npos) << js;
}
