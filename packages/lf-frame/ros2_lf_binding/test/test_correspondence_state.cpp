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

/// @file test_correspondence_state.cpp
/// @brief Correspondence state machine (T2): D5 rows, D6 outcomes,
///        bounds, wake discipline and the D7 reconcile invariants.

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

namespace
{

struct Fixture : ::testing::Test
{
  Table t{42};
  const Gid g = gid(1);
  uint64_t next = 0;
  void SetUp() override
  {
    t.add_edge(0, 7, 1000000);
    t.register_gid(g);
  }
  uint64_t publish(std::vector<uint32_t> edges = {0}, Origin o = Origin::ADMITTED, bool ok = true)
  {
    ++next;
    t.predict(g, next, o, edges);
    t.commit(g, next, ok);
    return next;
  }
  std::vector<Token> move_all(uint32_t edge = 0, int64_t now = 0)
  {
    t.arrive(edge, t.in_flight(edge), now);
    std::vector<Token> out;
    while (auto tok = t.pop_released(edge, now)) {
      out.push_back(*tok);
      t.next_wake(edge, now);
    }
    return out;
  }
};

TEST_F(Fixture, ZeroOneAndManyPublishesCreateThatManyTokensInOrder)
{
  EXPECT_EQ(t.in_flight(0), 0u);
  publish();
  EXPECT_EQ(t.in_flight(0), 1u);
  move_all();
  for (int i = 0; i < 3; ++i) {
    publish();
  }
  auto toks = move_all();
  ASSERT_EQ(toks.size(), 3u);
  EXPECT_EQ(toks[0].ordinal, 2u);
  EXPECT_EQ(toks[1].ordinal, 3u);
  EXPECT_EQ(toks[2].ordinal, 4u);
  EXPECT_EQ(toks[0].instance, 7u);
  EXPECT_EQ(toks[0].epoch, 42u);
}

TEST_F(Fixture, IdenticalPayloadsStayDistinctByOrdinal)
{
  publish();
  publish();
  EXPECT_EQ(t.on_sample(0, g, 1, sample(5)), SampleOutcome::RETAINED);
  EXPECT_EQ(t.on_sample(0, g, 2, sample(5)), SampleOutcome::RETAINED);
  auto toks = move_all();
  ASSERT_EQ(toks.size(), 2u);
  Sample a, b;
  EXPECT_EQ(t.join(toks[0], milliseconds(0), &a), Outcome::MATCHED);
  EXPECT_EQ(t.join(toks[1], milliseconds(0), &b), Outcome::MATCHED);
  EXPECT_NE(a.message.get(), b.message.get());
}

TEST_F(Fixture, EarlySampleBeforeCommitIsRetainedAndMatchedSameObject)
{
  t.predict(g, 1, Origin::ADMITTED, {0});
  Sample s = sample(9);
  void * addr = s.message.get();
  EXPECT_EQ(t.on_sample(0, g, 1, s), SampleOutcome::RETAINED);  // write still in progress
  t.commit(g, 1, true);
  next = 1;
  auto toks = move_all();
  Sample out;
  ASSERT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(out.message.get(), addr);
}

TEST_F(Fixture, D5Rows)
{
  // refused origin: zero expectations -> unsupported
  uint64_t k = publish({}, Origin::NO_CONTEXT);
  EXPECT_EQ(t.on_sample(0, g, k, sample(1)), SampleOutcome::UNSUPPORTED);
  // unknown GID -> unresolved
  EXPECT_EQ(t.on_sample(0, gid(9), 1, sample(1)), SampleOutcome::UNRESOLVED);
  // ordinal above the last assigned -> rejected(identity)
  EXPECT_EQ(t.on_sample(0, g, 99, sample(1)), SampleOutcome::REJECTED_IDENTITY);
  EXPECT_EQ(t.identity_faults(), 1u);
  // matched then duplicate
  k = publish();
  EXPECT_EQ(t.on_sample(0, g, k, sample(2)), SampleOutcome::RETAINED);
  EXPECT_EQ(t.on_sample(0, g, k, sample(2)), SampleOutcome::DUPLICATE);  // same key retained
  auto toks = move_all();
  Sample out;
  ASSERT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(t.on_sample(0, g, k, sample(2)), SampleOutcome::DUPLICATE);  // expectation MATCHED
  // terminal (not ready) then late
  k = publish();
  toks = move_all();
  EXPECT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::NOT_READY);
  EXPECT_EQ(t.on_sample(0, g, k, sample(3)), SampleOutcome::LATE);
}

TEST_F(Fixture, FailedPublishPoisonsAndItsOrdinalIsAnIdentityFault)
{
  uint64_t k = publish({0}, Origin::ADMITTED, false);
  EXPECT_TRUE(t.poisoned(g));
  EXPECT_EQ(t.in_flight(0), 0u);
  EXPECT_EQ(t.on_sample(0, g, k, sample(1)), SampleOutcome::REJECTED_IDENTITY);
  publish();  // poisoned: no expectation any more
  EXPECT_EQ(t.in_flight(0), 0u);
}

TEST_F(Fixture, FinalizedGidReuseFaults)
{
  t.finalize(g);
  t.register_gid(g);
  EXPECT_EQ(t.identity_faults(), 1u);
}

TEST_F(Fixture, RetentionOverflowAtNine)
{
  for (int i = 0; i < 9; ++i) {
    publish();
  }
  for (uint64_t k = 1; k <= 8; ++k) {
    EXPECT_EQ(t.on_sample(0, g, k, sample(static_cast<int>(k))), SampleOutcome::RETAINED);
  }
  EXPECT_EQ(t.on_sample(0, g, 9, sample(9)), SampleOutcome::OVERFLOW);
  EXPECT_EQ(t.retained(), 8u);
  EXPECT_EQ(t.counts(0).outcomes[Outcome::OVERFLOW], 1u);
}

TEST_F(Fixture, CarrierRejectsNewestAtNine)
{
  for (int i = 0; i < 9; ++i) {
    publish();
  }
  EXPECT_TRUE(t.arrive(0, 9, 0));
  EXPECT_EQ(t.carrier_size(0), 8u);
  EXPECT_EQ(t.counts(0).outcomes[Outcome::PUSH_OVERFLOW], 1u);
}

TEST_F(Fixture, AtMostOnePendingWakeAndReleaseAtTPlusD)
{
  publish();
  EXPECT_TRUE(t.arrive(0, 1, 1000));    // first record: schedule the wake
  publish();
  EXPECT_FALSE(t.arrive(0, 1, 1000));   // wake pending: no second schedule
  EXPECT_FALSE(t.pop_released(0, 999).has_value());  // not released before t+d
  auto a = t.pop_released(0, 1000);
  ASSERT_TRUE(a.has_value());
  EXPECT_EQ(t.next_wake(0, 1000), 0);   // a released head remains: next microstep
  auto b = t.pop_released(0, 1000);
  ASSERT_TRUE(b.has_value());
  EXPECT_LT(a->ordinal, b->ordinal);
  EXPECT_EQ(t.next_wake(0, 1000), -1);
  publish();
  EXPECT_TRUE(t.arrive(0, 1, 5000));
  EXPECT_EQ(t.next_wake(0, 2000), 3000);  // gap to the next head's release
}

TEST_F(Fixture, LossGapTerminalizesEarlierOrdinals)
{
  uint64_t k1 = publish();
  uint64_t k2 = publish();
  auto toks = move_all();
  EXPECT_EQ(t.on_sample(0, g, k2, sample(2)), SampleOutcome::RETAINED);
  Sample out;
  EXPECT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::LOST);
  EXPECT_EQ(toks.at(0).ordinal, k1);
  EXPECT_EQ(t.join(toks.at(1), milliseconds(0), &out), Outcome::MATCHED);
}

namespace
{
/// Every line that reaches rcutils' installed output handler. In a running
/// system that is rcl's handler, which also publishes on /rosout: an
/// rcl_publish the publication gate checks under the corr Table's lock.
std::vector<std::string> g_handled;

void handler_capture(
  const rcutils_log_location_t *, int, const char * name, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  if (std::string(name) != "ros2_lf_binding.corr") {
    return;
  }
  char buf[1024];
  va_list copy;
  va_copy(copy, *args);
  vsnprintf(buf, sizeof(buf), format, copy);
  va_end(copy);
  g_handled.emplace_back(buf);
}

/// Runs `f` with rcutils' output handler replaced; returns the corr lines
/// that went through it.
template<typename F>
std::vector<std::string> handler_lines_while(F && f)
{
  EXPECT_EQ(rcutils_logging_initialize(), RCUTILS_RET_OK);
  g_handled.clear();
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(handler_capture);
  f();
  rcutils_logging_set_output_handler(previous);
  return g_handled;
}

/// Runs `f` with stderr redirected to a temporary file; returns the corr
/// WARN lines written there. The missing-sample line goes through rcutils'
/// console handler straight to stderr, never through the output handler
/// above, so a test of its text reads the console.
template<typename F>
std::vector<std::string> corr_warnings_while(F && f)
{
  EXPECT_EQ(rcutils_logging_initialize(), RCUTILS_RET_OK);
  std::fflush(stderr);
  FILE * tmp = std::tmpfile();
  if (tmp == nullptr) {
    ADD_FAILURE() << "tmpfile failed";
    return {};
  }
  const int saved = dup(STDERR_FILENO);
  dup2(fileno(tmp), STDERR_FILENO);
  f();
  std::fflush(stderr);
  dup2(saved, STDERR_FILENO);
  close(saved);
  std::vector<std::string> lines;
  std::rewind(tmp);
  char buf[2048];
  while (std::fgets(buf, sizeof(buf), tmp) != nullptr) {
    std::string line(buf);
    if (line.find("[WARN]") != std::string::npos &&
      line.find("[ros2_lf_binding.corr]") != std::string::npos)
    {
      lines.push_back(line);
    }
  }
  std::fclose(tmp);
  return lines;
}
}  // namespace

// The missing line is issued under
// the Table lock. Through rcl's output handler it would be published on
// /rosout, an rcl_publish the publication gate checks under the Table lock,
// so a node logging at the same moment deadlocked the process and the LOST
// record never reached the trace. The line goes to the console handler only.
TEST_F(Fixture, MissingSampleLineNeverReachesTheOutputHandler)
{
  publish();
  auto toks = move_all();
  Sample out;
  const auto handled = handler_lines_while(
    [&] {EXPECT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::NOT_READY);});
  for (const auto & line : handled) {
    ADD_FAILURE() << "the missing-sample line went through rcl's output handler, "
      "whose /rosout publish takes the publication gate and so the Table lock this line "
      "holds (a deadlock): " << line;
  }
  EXPECT_EQ(t.reconcile().missing_total, 1u);
}

// A missing sample is said at once, rate-limited per edge, and
// the record at stop counts it in missing_total beside reconciled.
TEST_F(Fixture, MissingSampleWarnsWhenDecidedAndTheRecordCountsIt)
{
  int64_t clock_ns = 0;
  t.set_clock([&clock_ns] {return clock_ns;});
  Sample out;
  auto miss = [&] {
      publish();
      auto toks = move_all();
      EXPECT_EQ(t.join(toks.at(0), milliseconds(10), &out), Outcome::TIMED_OUT);
    };
  // The first missing sample of the edge: one line at once.
  auto warned = corr_warnings_while(miss);
  ASSERT_EQ(warned.size(), 1u)
    << "a missing sample was not reported until the record at stop";
  EXPECT_NE(warned.at(0).find("edge 0"), std::string::npos) << warned.at(0);
  EXPECT_NE(warned.at(0).find("ordinal 1 TIMED_OUT"), std::string::npos) << warned.at(0);
  EXPECT_NE(warned.at(0).find("1 missing on this edge so far"), std::string::npos) << warned.at(0);
  // Two more within the period: no line.
  clock_ns += ros2_lf_binding::corr::kMissingWarnPeriodNs / 2;
  warned = corr_warnings_while([&] {miss(); miss();});
  EXPECT_TRUE(warned.empty()) << "the rate limit let a second line through: " << warned.at(0);
  // The period is over: one line, carrying the count since the last one.
  clock_ns += ros2_lf_binding::corr::kMissingWarnPeriodNs / 2;
  warned = corr_warnings_while(miss);
  ASSERT_EQ(warned.size(), 1u);
  EXPECT_NE(warned.at(0).find("ordinal 4 TIMED_OUT"), std::string::npos) << warned.at(0);
  EXPECT_NE(warned.at(0).find("4 missing on this edge so far, 3 since the last line"),
    std::string::npos) << warned.at(0);
  t.close_epoch();
  const auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << "the accounting balanced; the loss is not an accounting fault";
  EXPECT_EQ(r.missing_total, 4u);
  EXPECT_NE(r.summary.find("\"missing_total\":4,\"reconciled\":true"), std::string::npos) <<
    "the record does not count the missing samples beside the accounting verdict: " <<
    r.summary;
}

// The other side: a clean run is reconciled with nothing missing.
TEST_F(Fixture, CleanRunIsReconciledWithNothingMissing)
{
  publish();
  auto toks = move_all();
  Sample out;
  t.on_sample(0, g, toks.at(0).ordinal, sample(1));
  EXPECT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::MATCHED);
  t.close_epoch();
  const auto r = t.reconcile();
  EXPECT_TRUE(r.ok);
  EXPECT_EQ(r.missing_total, 0u);
  EXPECT_NE(r.summary.find("\"missing_total\":0,\"reconciled\":true"), std::string::npos) <<
    r.summary;
}

// A join with no wait gives the sample up for
// good, so it is said and counted like a timed-out one.
TEST_F(Fixture, ZeroBoundNotReadyIsSaidAndCountedMissing)
{
  publish();
  auto toks = move_all();
  Sample out;
  const auto warned = corr_warnings_while(
    [&] {EXPECT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::NOT_READY);});
  ASSERT_EQ(warned.size(), 1u)
    << "a join with no wait gave the sample up without a line";
  EXPECT_NE(warned.at(0).find("ordinal 1 NOT_READY"), std::string::npos) << warned.at(0);
  t.close_epoch();
  const auto r = t.reconcile();
  EXPECT_TRUE(r.ok);
  EXPECT_EQ(r.missing_total, 1u) << "the give-up was not counted missing";
  EXPECT_NE(r.summary.find("\"missing_total\":1,\"reconciled\":true"), std::string::npos) <<
    r.summary;
}

TEST_F(Fixture, JoinWaitsForALateSampleAndTimesOut)
{
  uint64_t k = publish();
  auto toks = move_all();
  std::thread ingress([&]() {
      std::this_thread::sleep_for(milliseconds(20));
      t.on_sample(0, g, k, sample(4));
    });
  Sample out;
  EXPECT_EQ(t.join(toks.at(0), milliseconds(2000), &out), Outcome::MATCHED);
  ingress.join();
  EXPECT_EQ(payload_of(out), 4);
  publish();
  toks = move_all();
  EXPECT_EQ(t.join(toks.at(0), milliseconds(10), &out), Outcome::TIMED_OUT);
}

TEST_F(Fixture, RejectedDuplicateAndOrphanTokens)
{
  publish();
  auto toks = move_all();
  Token wrong = toks.at(0);
  wrong.generation = 1;
  Sample out;
  EXPECT_EQ(t.join(wrong, milliseconds(0), &out), Outcome::REJECTED);
  wrong = toks.at(0);
  wrong.epoch = 1;
  EXPECT_EQ(t.join(wrong, milliseconds(0), &out), Outcome::REJECTED);
  EXPECT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::NOT_READY);
  EXPECT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::DUPLICATE);
  Token orphan = toks.at(0);
  orphan.ordinal = 50;
  EXPECT_EQ(t.join(orphan, milliseconds(0), &out), Outcome::REJECTED);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_FALSE(r.ok);
  ASSERT_FALSE(r.problems.empty());
  EXPECT_NE(
    r.summary.find("\"reconciled\":false"), std::string::npos) << r.summary;
  bool named = false;
  for (const auto & p : r.problems) {
    named |= p == "false notification: 1 dispatch attempts without expectation on edge 0";
  }
  EXPECT_TRUE(named) << r.problems.front();
}

TEST_F(Fixture, EpochCloseBalancesAndMissingOutcomeIsNamed)
{
  publish();
  publish();
  // The token is lost, not the sample.
  EXPECT_EQ(t.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  t.arrive(0, 2, 0);
  t.set_drop_token_for_test(1);
  auto tok = t.pop_released(0, 0);  // ordinal 1 is dropped, 2 is returned
  ASSERT_TRUE(tok.has_value());
  EXPECT_EQ(tok->ordinal, 2u);
  Sample out;
  EXPECT_EQ(t.join(*tok, milliseconds(0), &out), Outcome::NOT_READY);
  publish();  // its sample arrives after the token closed: released at close
  // Stays in flight, closes as EPOCH_CLOSE.
  EXPECT_EQ(t.on_sample(0, g, 3, sample(3)), SampleOutcome::RETAINED);
  t.close_epoch();
  EXPECT_EQ(t.retained(), 0u);
  auto r = t.reconcile();
  ASSERT_FALSE(r.ok);
  const std::string want = "missing outcome: expectation (" +
    ros2_lf_binding::corr::gid_hex(g) + ", 1, edge 0) has no terminal outcome";
  bool named = false;
  for (const auto & p : r.problems) {
    named |= p == want;
  }
  EXPECT_TRUE(named) << r.problems.front();
}

// Every expectation close_epoch ends EPOCH_CLOSE is listed
// with the stop tag, and with the release tag its carrier entry holds. One never
// moved to the carrier has no recorded release tag (release_known false).
TEST_F(Fixture, EpochClosedEntriesCarryTheReleaseAndStopTags)
{
  publish();
  publish();
  EXPECT_EQ(t.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  t.arrive(0, 1, 5000);  // ordinal 1 enters the carrier, ordinal 2 stays in flight
  std::vector<ros2_lf_binding::corr::Queued> terminal;
  const auto carrier = t.carrier_entries(0, &terminal);
  ASSERT_EQ(carrier.size(), 1u);
  EXPECT_TRUE(t.epoch_closed_entries().empty());
  t.close_epoch(4000, 2);
  const auto ec = t.epoch_closed_entries();
  ASSERT_EQ(ec.size(), 2u);
  EXPECT_EQ(t.epoch_close_terminals(), 2u);
  for (const auto & e : ec) {
    EXPECT_EQ(e.edge, 0u);
    EXPECT_EQ(e.q.token.gid, g);
    EXPECT_EQ(e.stop_time, 4000);
    EXPECT_EQ(e.stop_micro, 2u);
    if (e.q.token.ordinal == 1u) {
      EXPECT_TRUE(e.release_known);
      EXPECT_EQ(e.q.release_ns, carrier[0].release_ns);
      EXPECT_EQ(e.q.release_micro, carrier[0].release_micro);
    } else {
      EXPECT_EQ(e.q.token.ordinal, 2u);
      EXPECT_FALSE(e.release_known);
    }
  }
}

TEST_F(Fixture, RefusedDrainEndsTheSampleNeitherMissingNorPending)
{
  // LF refuses to queue a drain whose tag lies after the stop tag
  // (lf_schedule returns 0). The sample that drain would have delivered ends
  // schedule_refused: nothing is left to deliver, it is neither missing nor
  // pending, and the epoch still balances.
  publish();
  EXPECT_EQ(t.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  EXPECT_TRUE(t.arrive(0, 1, 2000));      // first record: the drain is due at 2000
  EXPECT_EQ(t.next_wake(0, 1000), 1000);
  t.schedule_refused(0);                   // LF refused that drain
  EXPECT_FALSE(t.pop_released(0, 2000).has_value()) << "a refused sample stayed deliverable";
  EXPECT_EQ(t.next_wake(0, 2000), -1);
  t.close_epoch();
  const auto c = t.counts(0);
  const auto n = [&c](Outcome o) {
      const auto it = c.outcomes.find(o);
      return it == c.outcomes.end() ? uint64_t{0} : it->second;
    };
  EXPECT_EQ(c.expectations, 1u);
  EXPECT_EQ(n(Outcome::SCHEDULE_REFUSED), 1u);
  EXPECT_EQ(n(Outcome::MATCHED), 0u);
  EXPECT_EQ(c.missing, 0u);
  EXPECT_EQ(c.pending_at_stop, 0u);
  const auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? std::string{} : r.problems.front());
}

namespace
{
uint64_t sample_count(const ros2_lf_binding::corr::EdgeCounts & c, SampleOutcome o)
{
  const auto it = c.samples.find(o);
  return it == c.samples.end() ? uint64_t{0} : it->second;
}
}  // namespace

TEST_F(Fixture, StopTagSampleAfterTheRefusalClosesTheEpochNotLate)
{
  // The stop-tag publication's drain is refused past the stop
  // tag and its intra-process sample is taken after that refusal (a recorded
  // two-host run, side a, edge 7, ordinal 4044). Its expectation ended at the stop
  // tag, so the sample closes with the epoch. It was counted late, and only
  // in the runs where the take lost the race, so the reconcile differed.
  // a d = 0 edge, as /sim/state: the release is (t, 1), the stop tag (t, 0)
  t.add_edge(1, 8, 0);
  const int64_t stop = 2000;
  publish({1});
  EXPECT_TRUE(t.arrive(1, 1, stop, 0));    // release (stop, 1), past the stop tag (stop, 0)
  t.schedule_refused(1, stop, 0);
  const SampleOutcome o = t.on_sample(1, g, 1, sample(1));
  EXPECT_TRUE(o == SampleOutcome::EPOCH_CLOSE) <<
    "expected EPOCH_CLOSE, got " << ros2_lf_binding::corr::sample_outcome_name(o);
  t.close_epoch(stop, 0);
  const auto c = t.counts(1);
  EXPECT_EQ(sample_count(c, SampleOutcome::LATE), 0u) << "a no-loss run reported a late sample";
  EXPECT_EQ(sample_count(c, SampleOutcome::EPOCH_CLOSE), 1u);
  EXPECT_EQ(sample_count(c, SampleOutcome::RETAINED), 0u);
  const auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? std::string{} : r.problems.front());
}

TEST_F(Fixture, StopTagSampleCountsTheSameWhicheverSideWinsTheRace)
{
  // The other order of the same race (another run, side a, edge 7):
  // the sample is retained, then the drain is refused past the stop tag. The
  // per-edge sample counts must equal the late-arrival order's above.
  // a d = 0 edge, as /sim/state: the release is (t, 1), the stop tag (t, 0)
  t.add_edge(1, 8, 0);
  const int64_t stop = 2000;
  publish({1});
  EXPECT_EQ(t.on_sample(1, g, 1, sample(1)), SampleOutcome::RETAINED);
  EXPECT_TRUE(t.arrive(1, 1, stop, 0));
  t.schedule_refused(1, stop, 0);
  t.close_epoch(stop, 0);
  const auto c = t.counts(1);
  EXPECT_EQ(sample_count(c, SampleOutcome::LATE), 0u);
  EXPECT_EQ(sample_count(c, SampleOutcome::EPOCH_CLOSE), 1u) <<
    "the retained stop-tag sample is counted retained, the late-arrival order epoch_close";
  EXPECT_EQ(sample_count(c, SampleOutcome::RETAINED), 0u);
  const auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? std::string{} : r.problems.front());
}

namespace
{
/// The reconcile summary's epoch_close_ids entry of edge 1, or "".
std::string epoch_close_ids_of(const std::string & summary)
{
  const auto e = summary.find("{\"edge\":1,");
  if (e == std::string::npos) {
    return {};
  }
  const auto k = summary.find("\"epoch_close_ids\":[", e);
  const auto next = summary.find("{\"edge\":2,", e);
  if (k == std::string::npos || (next != std::string::npos && k > next)) {
    return {};
  }
  return summary.substr(k, summary.find(']', k) + 1 - k);
}
}  // namespace

TEST_F(Fixture, ReconcileNamesTheSampleTheStopRefusalClosed)
{
  // The stop-tag sample retained
  // before its refusal moves to epoch_close in schedule_refused with no trace
  // of its own (desk P03: /brake_cmd ordinals 159 to 162 traced 'retained',
  // reconcile epoch_close 4). The reconcile line must name it by identity,
  // so the gate can prove the epoch_close samples ARE the refused tokens.
  t.add_edge(1, 8, 0);
  const int64_t stop = 2000;
  publish({1});
  EXPECT_EQ(t.on_sample(1, g, 1, sample(1)), SampleOutcome::RETAINED);
  EXPECT_TRUE(t.arrive(1, 1, stop, 0));    // release (stop, 1), past the stop tag
  t.schedule_refused(1, stop, 0);
  t.close_epoch(stop, 0);
  const auto r = t.reconcile();
  const std::string want = "\"epoch_close_ids\":[{\"gid\":\"" +
    ros2_lf_binding::corr::gid_hex(g) + "\",\"ordinal\":1}]";
  EXPECT_EQ(epoch_close_ids_of(r.summary), want) <<
    "the reconcile JSON does not name the sample schedule_refused moved to epoch_close: " <<
    r.summary;
}

TEST_F(Fixture, ReconcileNamesTheStopTagSampleTakenAfterItsRefusal)
{
  // The other side of the race, the sample taken after the refusal
  // (desk P03 edge 9, ordinal 4044).
  t.add_edge(1, 8, 0);
  const int64_t stop = 2000;
  publish({1});
  EXPECT_TRUE(t.arrive(1, 1, stop, 0));    // release (stop, 1), past the stop tag
  t.schedule_refused(1, stop, 0);
  EXPECT_TRUE(t.on_sample(1, g, 1, sample(1)) == SampleOutcome::EPOCH_CLOSE);
  t.close_epoch(stop, 0);
  const auto r = t.reconcile();
  const std::string want = "\"epoch_close_ids\":[{\"gid\":\"" +
    ros2_lf_binding::corr::gid_hex(g) + "\",\"ordinal\":1}]";
  EXPECT_EQ(epoch_close_ids_of(r.summary), want) <<
    "the reconcile JSON does not name the epoch_close sample taken after the refusal: " <<
    r.summary;
}

TEST_F(Fixture, StopDrainWaitsForTheStopTagSampleItsRefusalEnded)
{
  // Stop drain: the stop-tag publication's drain is refused past
  // the stop tag before its sample was taken. The stop drain must still owe
  // that sample, or it returns at once and the run ends with samples_taken
  // one short (a workstation-pair smoke: 4043 vs 4044 in 1 run of 5).
  t.add_edge(1, 8, 0);
  const int64_t stop = 2000;
  publish({1});
  EXPECT_TRUE(t.arrive(1, 1, stop, 0));    // release (stop, 1), past the stop tag
  t.schedule_refused(1, stop, 0);
  EXPECT_EQ(t.drain_in_flight(0), 1u) <<
    "the stop drain owes nothing, so it never takes the stop-tag sample: "
    "samples_taken stays one short (4043 vs 4044)";
  EXPECT_TRUE(t.on_sample(1, g, 1, sample(1)) == SampleOutcome::EPOCH_CLOSE);
  EXPECT_EQ(t.drain_in_flight(0), 0u) << "the taken stop-tag sample is still owed";
  EXPECT_EQ(t.counts(1).samples_taken, 1u);
  t.close_epoch(stop, 0);
  const auto c = t.counts(1);
  EXPECT_EQ(sample_count(c, SampleOutcome::EPOCH_CLOSE), 1u);
  EXPECT_EQ(sample_count(c, SampleOutcome::LATE), 0u);
  const auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? std::string{} : r.problems.front());
}

TEST_F(Fixture, StopTagSampleThatNeverArrivesStaysOwed)
{
  // Stop drain: a refused stop-tag sample that never comes keeps its
  // writer owing one after the bound, so G7 fails loudly ("1 writer(s) still
  // owe one"), never passes silently. A refusal before the stop tag owes
  // nothing new: that sample is late, not drained.
  t.add_edge(1, 8, 0);
  const int64_t stop = 2000;
  publish({1});
  EXPECT_TRUE(t.arrive(1, 1, stop, 0));
  t.schedule_refused(1, stop, 0);
  EXPECT_EQ(t.drain_in_flight(1000000), 1u) << "a missing stop-tag sample passed silently";
  const size_t owed = t.drain_in_flight(0);
  publish();
  EXPECT_TRUE(t.arrive(0, 1, 1000, 0));    // release (1000, 1), before the stop tag
  t.schedule_refused(0, stop, 0);
  EXPECT_EQ(t.drain_in_flight(0), owed) << "a refusal before the stop tag made the drain wait";
}

TEST_F(Fixture, SampleLateBeforeTheStopTagIsStillLate)
{
  // Only an expectation the stop tag closed makes its sample epoch
  // close. (a) A refusal whose release lies at or before the stop tag (a
  // same-tag conflict, reactor-c schedule.c returns 0 for both) is no stop.
  const int64_t stop = 5000;
  publish();
  EXPECT_TRUE(t.arrive(0, 1, 2000, 0));    // release (2000, 1), before the stop tag
  t.schedule_refused(0, stop, 0);
  SampleOutcome o = t.on_sample(0, g, 1, sample(1));
  EXPECT_TRUE(o == SampleOutcome::LATE) <<
    "expected late, got " << ros2_lf_binding::corr::sample_outcome_name(o);
  // (b) No stop tag known: a refusal is never the stop.
  publish();
  EXPECT_TRUE(t.arrive(0, 1, 2000, 0));
  t.schedule_refused(0);
  o = t.on_sample(0, g, 2, sample(2));
  EXPECT_TRUE(o == SampleOutcome::LATE) <<
    "expected late, got " << ros2_lf_binding::corr::sample_outcome_name(o);
  // (c) The expectation ended mid-run at its dispatch (NOT_READY).
  publish();
  auto toks = move_all();
  Sample out;
  ASSERT_EQ(t.join(toks.at(0), milliseconds(0), &out), Outcome::NOT_READY);
  o = t.on_sample(0, g, 3, sample(3));
  EXPECT_TRUE(o == SampleOutcome::LATE) <<
    "expected late, got " << ros2_lf_binding::corr::sample_outcome_name(o);
  EXPECT_EQ(sample_count(t.counts(0), SampleOutcome::LATE), 3u);
  EXPECT_EQ(sample_count(t.counts(0), SampleOutcome::EPOCH_CLOSE), 0u);
}

TEST_F(Fixture, TombstoneRingNeverErasesAQueuedToken)
{
  publish();
  publish();
  t.arrive(0, 2, 0);                                            // carrier [1, 2]
  EXPECT_EQ(t.on_sample(0, g, 2, sample(2)), SampleOutcome::RETAINED);  // 1 -> LOST, still queued
  for (int i = 0; i < 80; ++i) {
    publish();
  }
  t.arrive(0, t.in_flight(0), 0);  // 6 fit, 74 end PUSH_OVERFLOW: > 64 tombstones
  auto first = t.pop_released(0, 0);
  ASSERT_TRUE(first.has_value());
  Sample out;
  EXPECT_EQ(t.join(*first, milliseconds(0), &out), Outcome::LOST);  // not a false orphan
  EXPECT_EQ(t.counts(0).orphan_dispatches, 0u);
}

TEST_F(Fixture, UntrackedPublisherIsCountedApartFromRefusals)
{
  // A publisher on no admitted edge (/clock, /rosout) is not a refusal.
  const Gid other = gid(2);
  t.register_gid(other);
  t.predict(other, 1, Origin::NO_CONTEXT, {}, false);
  t.commit(other, 1, true);
  t.note_nested(other, 2, false);
  publish({}, Origin::NO_CONTEXT);  // tracked publisher outside a reaction: refused
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
  EXPECT_NE(r.summary.find("\"refused_origin\":1,\"untracked\":2,"),
      std::string::npos) << r.summary;
  EXPECT_NE(r.summary.find("\"refused\":{\"no_context\":1}"), std::string::npos) << r.summary;
}

TEST_F(Fixture, CleanRunReconciles)
{
  for (int i = 0; i < 5; ++i) {
    uint64_t k = publish();
    t.on_sample(0, g, k, sample(i));
  }
  publish({}, Origin::NO_CONTEXT);
  auto toks = move_all();
  for (const auto & tok : toks) {
    Sample out;
    EXPECT_EQ(t.join(tok, milliseconds(0), &out), Outcome::MATCHED);
  }
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
  EXPECT_NE(r.summary.find("\"MATCHED\":5"), std::string::npos) << r.summary;
  EXPECT_NE(r.summary.find("\"no_context\":1"), std::string::npos) << r.summary;
}

// --- missing-message semantics ----------------------------------------

TEST_F(Fixture, EarlyOverflowIsDispatchedOnceAsMissing)
{
  // Nine samples arrive before their publishes commit: the ninth overflows
  // retention. Its token must still reach the subscriber, once, as missing.
  std::vector<uint64_t> ks;
  for (int i = 0; i < 9; ++i) {
    ks.push_back(++next);
    t.predict(g, next, Origin::ADMITTED, {0});
  }
  for (uint64_t k : ks) {
    t.on_sample(0, g, k, sample(static_cast<int>(k)));
  }
  std::vector<Token> toks;
  for (size_t i = 0; i < ks.size(); ++i) {  // two arrives: the carrier holds 8
    t.commit(g, ks[i], true);
    if (i == 4 || i + 1 == ks.size()) {
      for (const auto & tok : move_all()) {
        toks.push_back(tok);
      }
    }
  }
  ASSERT_EQ(toks.size(), 9u) << "expected 9 tokens, the early overflow one included";
  for (size_t i = 0; i < 8; ++i) {
    Sample out;
    EXPECT_EQ(t.join(toks[i], milliseconds(0), &out), Outcome::MATCHED);
  }
  Sample out;
  EXPECT_EQ(t.join(toks[8], milliseconds(0), &out), Outcome::OVERFLOW);
  EXPECT_EQ(t.join(toks[8], milliseconds(0), &out), Outcome::DUPLICATE);
  EXPECT_EQ(t.counts(0).missing, 1u);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
  EXPECT_NE(r.summary.find("\"missing_total\":1,\"missing\":[{\"gid\":\"01"),
    std::string::npos) << r.summary;
  EXPECT_NE(r.summary.find("\"ordinal\":9}]"), std::string::npos) << r.summary;
}

TEST_F(Fixture, EarlyOverflowPastTheCarrierCapStillReachesOneMissingDispatch)
{
  // Review of b234d7b, finding 1: nine early samples, one arrive. The carrier
  // takes eight, the ninth token is already OVERFLOW and must still be drained.
  std::vector<uint64_t> ks;
  for (int i = 0; i < 9; ++i) {
    ks.push_back(++next);
    t.predict(g, next, Origin::ADMITTED, {0});
  }
  for (uint64_t k : ks) {
    t.on_sample(0, g, k, sample(static_cast<int>(k)));
  }
  for (uint64_t k : ks) {
    t.commit(g, k, true);
  }
  auto toks = move_all();
  ASSERT_EQ(toks.size(), 9u) << "expected 9 tokens, the early overflow one included, got " <<
    toks.size();
  for (size_t i = 0; i < 8; ++i) {
    Sample out;
    EXPECT_EQ(toks[i].ordinal, ks[i]);
    EXPECT_EQ(t.join(toks[i], milliseconds(0), &out), Outcome::MATCHED);
  }
  Sample out;
  EXPECT_EQ(toks[8].ordinal, 9u);
  EXPECT_EQ(t.join(toks[8], milliseconds(0), &out), Outcome::OVERFLOW);
  EXPECT_EQ(t.counts(0).missing, 1u) << "expected missing_total 1, got " << t.counts(0).missing;
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
  EXPECT_NE(r.summary.find("\"ordinal\":9}]"), std::string::npos) << r.summary;
}

TEST_F(Fixture, CutoffPastInt64SaturatesToNoCutoff)
{
  // Review of b234d7b, finding 2: tag + d + T must not wrap negative.
  Table u{44};
  int64_t clock = 0;
  u.set_clock([&clock] {return clock;});
  u.add_edge(0, 7, 1000000, 100000000);
  u.register_gid(g);
  // A real-time cutoff counts from the publish moment (the clock at
  // predict), so the publish moment sits next to INT64_MAX here.
  clock = kNoCutoff - 50000000;
  u.predict(g, 1, Origin::ADMITTED, {0}, true, kNoCutoff - 50000000);
  u.commit(g, 1, true);
  u.arrive(0, u.in_flight(0), 0);
  auto tok = u.pop_released(0, 0);
  ASSERT_TRUE(tok.has_value());
  EXPECT_EQ(u.cutoff(*tok), kNoCutoff) << "expected no cutoff (INT64_MAX), got " <<
    u.cutoff(*tok);
  SampleOutcome o = u.on_sample(0, g, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << "expected retained, got " <<
    ros2_lf_binding::corr::sample_outcome_name(o);
}

// Inside one federate the cutoff is fixed at predict. It counts
// from S(a), the activation start, not from the clock at the publish call.
TEST_F(Fixture, InProcessCutoffCountsFromTheActivationStart)
{
  constexpr int64_t kD = 1000000;  // d = 1 ms, the edge's after delay
  constexpr int64_t kT = 100000000;  // T = 100 ms, the edge's timeout
  constexpr int64_t kSa = 5000000000;  // S(a), 5 s into the run
  constexpr int64_t kRun = 60000000;  // 60 ms of user code before the publish
  Table u{45};
  int64_t clock = kSa + kRun;
  u.set_clock([&clock] {return clock;});
  u.add_edge(0, 7, kD, kT);
  u.register_gid(g);
  u.predict(g, 1, Origin::ADMITTED, {0}, true, kSa, kSa);
  u.commit(g, 1, true);
  u.arrive(0, u.in_flight(0), 0);
  auto tok = u.pop_released(0, 0);
  ASSERT_TRUE(tok.has_value());
  EXPECT_EQ(u.cutoff(*tok), kSa + kD + kT) << "expected S(a) + d + T = " << kSa + kD + kT <<
    ", got " << u.cutoff(*tok) << " (publish moment + d + T is " << kSa + kRun + kD + kT << ")";
}

TEST_F(Fixture, DefaultLagLimitPastInt64SaturatesToNoCheck)
{
  // Review of b234d7b, finding 3: L = 2 * T must not wrap negative.
  Table u{45};
  u.add_edge(0, 7, 1000000, kNoCutoff / 2 + 1);
  EXPECT_EQ(u.max_lag_ns(0), kNoCutoff) << "expected L = INT64_MAX (no check), got " <<
    u.max_lag_ns(0);
  u.note_lag(0, 0, 1000000, "complete");
  u.close_epoch();
  auto r = u.reconcile();
  EXPECT_TRUE(r.ok) << "expected no lag problem, got " <<
    (r.problems.empty() ? "" : r.problems.front());
}

/// Edge 0 with d = 1 ms, T = 100 ms (so L = 200 ms) and a settable clock.
struct CutoffFixture : ::testing::Test
{
  static constexpr int64_t kTag = 1000000000;
  static constexpr int64_t kCutoff = kTag + 1000000 + 100000000;
  Table t{43};
  const Gid g = gid(1);
  uint64_t next = 0;
  int64_t clock = kTag;  // the publish moment, the cutoff counts from it
  void SetUp() override
  {
    t.set_clock([this] {return clock;});
    t.add_edge(0, 7, 1000000, 100000000);
    t.register_gid(g);
  }
  uint64_t predict()
  {
    clock = kTag;  // published at its tag, the cutoff counts from here
    t.predict(g, ++next, Origin::ADMITTED, {0}, true, kTag);
    return next;
  }
  Token arrive_one()
  {
    t.arrive(0, t.in_flight(0), kTag + 1000000);
    auto tok = t.pop_released(0, kTag + 1000000);
    EXPECT_TRUE(tok.has_value());
    t.next_wake(0, kTag + 1000000);
    return tok.value_or(Token{});
  }
};

std::string late_msg(SampleOutcome o)
{
  return std::string("expected LATE, got ") + ros2_lf_binding::corr::sample_outcome_name(o);
}

TEST_F(CutoffFixture, StampedAfterCutoffIsLateBeforeBetweenAndAfterArrive)
{
  // Between predict and commit: the cutoff exists before the real publish.
  uint64_t k1 = predict();
  clock = kCutoff + 1;
  SampleOutcome o = t.on_sample(0, g, k1, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  t.commit(g, k1, true);
  Sample out;
  Token tok1 = arrive_one();
  EXPECT_EQ(t.join(tok1, milliseconds(0), &out), Outcome::NOT_READY);

  // After commit, before arrive.
  uint64_t k2 = predict();
  clock = kCutoff + 1;
  t.commit(g, k2, true);
  o = t.on_sample(0, g, k2, sample(2));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  Token tok2 = arrive_one();
  EXPECT_EQ(t.join(tok2, milliseconds(0), &out), Outcome::NOT_READY);

  // After arrive, before the dispatch.
  uint64_t k3 = predict();
  clock = kCutoff + 1;
  t.commit(g, k3, true);
  Token tok3 = arrive_one();
  o = t.on_sample(0, g, k3, sample(3));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  EXPECT_EQ(t.join(tok3, milliseconds(0), &out), Outcome::NOT_READY);

  EXPECT_EQ(t.retained(), 0u);
  EXPECT_EQ(t.counts(0).missing, 3u);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
  EXPECT_NE(r.summary.find("\"missing_total\":3,"), std::string::npos) << r.summary;
  // Three keys, all listed.
  EXPECT_NE(r.summary.find("\"missing_truncated\":false"), std::string::npos) << r.summary;
}

TEST_F(CutoffFixture, JoinNeverMatchesASampleStampedPastTheCutoff)
{
  uint64_t k = predict();
  t.commit(g, k, true);
  Token tok = arrive_one();
  clock = kCutoff + 1;  // the sample is taken after the cutoff
  SampleOutcome o = t.on_sample(0, g, k, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  clock = kCutoff - 1000000;  // the join entered 1 ms before the cutoff
  Sample out;
  const Outcome j = t.join(tok, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::TIMED_OUT) <<
    "expected TIMED_OUT, got " << ros2_lf_binding::corr::outcome_name(j);
  EXPECT_EQ(out.message, nullptr);
}

TEST_F(CutoffFixture, StampAtTheCutoffMatchesEvenWhenTheJoinIsLater)
{
  uint64_t k = predict();
  t.commit(g, k, true);
  Token tok = arrive_one();
  clock = kCutoff;
  EXPECT_EQ(t.on_sample(0, g, k, sample(7)), SampleOutcome::RETAINED);
  clock = kCutoff + 50000000;  // a slow worker joins 50 ms after the cutoff
  Sample out;
  EXPECT_EQ(t.join(tok, milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(payload_of(out), 7);
}

TEST_F(CutoffFixture, UnpredictedOrdinalStaysAnIdentityFaultPastTheCutoff)
{
  predict();
  t.commit(g, 1, true);
  clock = kCutoff + 1;
  EXPECT_EQ(t.on_sample(0, g, 5, sample(5)), SampleOutcome::REJECTED_IDENTITY);
  EXPECT_EQ(t.identity_faults(), 1u);
}

TEST_F(CutoffFixture, LagAboveLAtCompletionIsAReconcileProblem)
{
  EXPECT_EQ(t.max_lag_ns(0), 200000000);
  t.note_lag(0, kTag, 150000000, "complete");  // below L: no problem
  t.close_epoch();
  EXPECT_TRUE(t.reconcile().ok);
  t.note_lag(0, kTag, 250000000, "complete");
  auto r = t.reconcile();
  ASSERT_FALSE(r.ok);
  ASSERT_EQ(r.problems.size(), 1u);
  EXPECT_NE(r.problems[0].find("worker_lag_exceeded"), std::string::npos) << r.problems[0];
  EXPECT_NE(r.problems[0].find("point=complete"), std::string::npos) << r.problems[0];
}

TEST_F(CutoffFixture, UndrainedTokenPastReleasePlusLIsAReconcileProblem)
{
  uint64_t k = predict();
  t.commit(g, k, true);
  t.arrive(0, t.in_flight(0), kTag + 1000000);
  clock = kTag + 1000000 + 200000001;
  t.close_epoch();
  auto r = t.reconcile();
  ASSERT_FALSE(r.ok);
  EXPECT_NE(r.problems[0].find("undrained"), std::string::npos) << r.problems[0];
}

/// Edge 0 is a local self edge, the cutoff fixture otherwise unchanged.
struct SelfEdgeFixture : CutoffFixture
{
  void SetUp() override
  {
    CutoffFixture::SetUp();
    t.set_self_local(0);
  }
};

std::string retained_msg(SampleOutcome o)
{
  return std::string("expected RETAINED (a present sample on a self edge skips the "
           "cutoff), got ") + ros2_lf_binding::corr::sample_outcome_name(o);
}

TEST_F(SelfEdgeFixture, PresentSamplePastTheCutoffIsMatchedBeforeBetweenAndAfterArrive)
{
  Sample out;
  // Between predict and commit: Fast DDS hands the sample over inside the write.
  uint64_t k1 = predict();
  clock = kCutoff + 1;
  SampleOutcome o = t.on_sample(0, g, k1, sample(1));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << retained_msg(o);
  t.commit(g, k1, true);
  Token tok1 = arrive_one();
  clock = kCutoff + 50000000;  // the drain runs 50 ms past the cutoff
  Outcome j = t.join(tok1, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::MATCHED) << outcome_msg(Outcome::MATCHED, j);
  EXPECT_EQ(out.message ? payload_of(out) : -1, 1);

  // After commit, before arrive.
  uint64_t k2 = predict();
  t.commit(g, k2, true);
  o = t.on_sample(0, g, k2, sample(2));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << retained_msg(o);
  Token tok2 = arrive_one();
  j = t.join(tok2, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::MATCHED) << outcome_msg(Outcome::MATCHED, j);
  EXPECT_EQ(out.message ? payload_of(out) : -1, 2);

  // After arrive, before the dispatch.
  uint64_t k3 = predict();
  t.commit(g, k3, true);
  Token tok3 = arrive_one();
  o = t.on_sample(0, g, k3, sample(3));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << retained_msg(o);
  j = t.join(tok3, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::MATCHED) << outcome_msg(Outcome::MATCHED, j);
  EXPECT_EQ(out.message ? payload_of(out) : -1, 3);

  EXPECT_EQ(t.retained(), 0u);
  EXPECT_EQ(t.counts(0).missing, 0u);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
  EXPECT_NE(r.summary.find("\"outcomes\":{\"MATCHED\":3}"), std::string::npos) << r.summary;
}

TEST_F(SelfEdgeFixture, AbsentSampleIsDecidedWithoutAWait)
{
  // A self edge is a local_now edge. Its sample is in the reader when
  // the publish returns, so an absent one never waits for a cutoff: the join
  // ends it LOST (local_undelivered), never TIMED_OUT after the 20 ms left.
  EXPECT_TRUE(t.local_now(0)) << "a self edge is not a local_now edge";
  uint64_t k = predict();
  t.commit(g, k, true);
  Token tok = arrive_one();
  EXPECT_EQ(t.cutoff(tok), kNoCutoff);
  clock = kCutoff - 20000000;  // the join enters 20 ms before a timed edge's cutoff
  Sample out;
  const uint64_t waits = t.join_waits();
  Outcome j = t.join(tok, milliseconds(5000), &out);
  EXPECT_EQ(j, Outcome::LOST) << outcome_msg(Outcome::LOST, j);
  EXPECT_EQ(t.join_waits(), waits) << "the join waited: it entered the timed wait on a "
    "local_now edge";
  EXPECT_EQ(out.message, nullptr);
  // The sample shows up after its expectation ended: late, never matched.
  SampleOutcome o = t.on_sample(0, g, k, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  EXPECT_EQ(t.counts(0).missing, 1u);
  EXPECT_EQ(t.counts(0).local_undelivered, 1u);
  t.close_epoch();
  auto r = t.reconcile();
  ASSERT_FALSE(r.ok);
  EXPECT_NE(r.problems[0].find("local_undelivered edge 0: 1"), std::string::npos) <<
    r.problems[0];
}

TEST_F(SelfEdgeFixture, IdentityDuplicateAndRetentionStillApply)
{
  predict();
  t.commit(g, 1, true);
  clock = kCutoff + 1;
  EXPECT_EQ(t.on_sample(0, g, 5, sample(5)), SampleOutcome::REJECTED_IDENTITY);
  EXPECT_EQ(t.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  EXPECT_EQ(t.on_sample(0, g, 1, sample(1)), SampleOutcome::DUPLICATE);
  EXPECT_EQ(t.identity_faults(), 1u);

  Table u{47};
  u.set_clock([this] {return clock;});
  u.add_edge(0, 7, 1000000, 100000000, -1, 1, 3, 1);
  u.set_self_local(0);
  u.register_gid(g);
  for (uint64_t k = 1; k <= 4; ++k) {
    u.predict(g, k, Origin::ADMITTED, {0}, true, kTag);
    u.commit(g, k, true);
  }
  for (uint64_t k = 1; k <= 3; ++k) {
    EXPECT_EQ(u.on_sample(0, g, k, sample(static_cast<int>(k))), SampleOutcome::RETAINED);
  }
  EXPECT_EQ(u.on_sample(0, g, 4, sample(4)), SampleOutcome::OVERFLOW) <<
    "sample 4 exceeds retain 3, past the cutoff as well";
}

TEST(CorrSelfEdge, OtherLocalAndIngressEdgesKeepTheCutoff)
{
  constexpr int64_t kTag = CutoffFixture::kTag;
  constexpr int64_t kCut = CutoffFixture::kCutoff;
  int64_t clock = kTag;  // published at its tag
  Table t{48};
  t.set_clock([&clock] {return clock;});
  t.add_edge(0, 7, 1000000, 100000000);  // the self edge
  t.add_edge(1, 8, 1000000, 100000000);  // a local edge between two nodes
  t.set_self_local(0);
  t.set_self_local(5);  // no such edge: ignored
  const Gid g = gid(1);
  t.register_gid(g);
  t.predict(g, 1, Origin::ADMITTED, {0, 1}, true, kTag);
  t.commit(g, 1, true);
  clock = kCut + 1;
  EXPECT_EQ(t.on_sample(0, g, 1, sample(1)), SampleOutcome::RETAINED);
  SampleOutcome o = t.on_sample(1, g, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);

  // An ingress edge never becomes a self edge.
  Table x{49};
  x.set_clock([&clock] {return clock;});
  x.add_edge(0, 7, 1000000, 100000000, -1, 0, 0, 0, ros2_lf_binding::corr::Role::INGRESS);
  x.set_self_local(0);
  std::vector<ros2_lf_binding::corr::XRecord> rec{{g, 1, kTag, kTag}};
  x.arrive_remote(0, rec, kTag, kTag + 1000000, 0);
  o = x.on_sample(0, g, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
}

/// Edge 0 of the cutoff fixture (d = 1 ms, T = 100 ms) is a local edge
/// between two nodes, decided when its publish returns.
struct LocalNowFixture : CutoffFixture
{
  void SetUp() override
  {
    CutoffFixture::SetUp();
    t.set_local_now(0);
  }
  std::string summary()
  {
    t.close_epoch();
    return t.reconcile().summary;
  }
};

constexpr int64_t kTenSeconds = 10000000000;

TEST_F(LocalNowFixture, SampleTenSecondsPastATimedCutoffIsRetainedAndMatched)
{
  // (a) The worker that takes the sample runs 10 s behind a timed edge's
  // cutoff. A local edge is never late: retained, then matched.
  EXPECT_TRUE(t.local_now(0));
  Sample out;
  uint64_t k = predict();
  t.commit(g, k, true);
  Token tok = arrive_one();
  clock = kCutoff + kTenSeconds;
  SampleOutcome o = t.on_sample(0, g, k, sample(9));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << "expected RETAINED (a local_now edge has no "
    "cutoff), got " << ros2_lf_binding::corr::sample_outcome_name(o);
  Outcome j = t.join(tok, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::MATCHED) << outcome_msg(Outcome::MATCHED, j);
  EXPECT_EQ(out.message ? payload_of(out) : -1, 9);
  // The same between predict and commit, the take inside rcl_publish.
  uint64_t k2 = predict();
  clock = kCutoff + kTenSeconds;
  o = t.on_sample(0, g, k2, sample(10));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << "expected RETAINED (a local_now edge has no "
    "cutoff), got " << ros2_lf_binding::corr::sample_outcome_name(o);
  t.commit(g, k2, true);
  EXPECT_EQ(t.settle_local(g, k2, {}), 0u) << "a retained sample was settled LOST";
  Token tok2 = arrive_one();
  j = t.join(tok2, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::MATCHED) << outcome_msg(Outcome::MATCHED, j);
  EXPECT_EQ(t.counts(0).missing, 0u);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
  EXPECT_NE(r.summary.find("\"outcomes\":{\"MATCHED\":2}"), std::string::npos) << r.summary;
}

TEST_F(LocalNowFixture, SettledAbsentSampleIsLostWithoutAWait)
{
  // (b) No sample in the reader after the publish: settle_local ends it LOST,
  // and the drain's join returns at once, not after the 5 s bound or the
  // 101 ms a timed edge would wait for its cutoff.
  uint64_t k = predict();
  t.commit(g, k, true);
  EXPECT_EQ(t.local_now_edges(g, k), std::vector<uint32_t>{0});
  EXPECT_EQ(t.settle_local(g, k, {}), 1u);
  EXPECT_EQ(t.settle_local(g, k, {}), 0u) << "settled twice";
  Token tok = arrive_one();
  Sample out;
  const uint64_t waits = t.join_waits();
  Outcome j = t.join(tok, milliseconds(5000), &out);
  EXPECT_EQ(j, Outcome::LOST) << outcome_msg(Outcome::LOST, j);
  EXPECT_EQ(t.join_waits(), waits) << "the join waited: it entered the timed wait on a "
    "local_now edge";
  SampleOutcome o = t.on_sample(0, g, k, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  EXPECT_EQ(t.counts(0).missing, 1u);
  EXPECT_EQ(t.counts(0).local_undelivered, 1u);
  EXPECT_EQ(t.counts(0).local_undelivered_planted, 0u);
  t.close_epoch();
  auto r = t.reconcile();
  ASSERT_FALSE(r.ok) << "an unplanted local_undelivered must fail the run (exit 3)";
  ASSERT_EQ(r.problems.size(), 1u) << r.problems.back();
  EXPECT_NE(r.problems[0].find("local_undelivered edge 0: 1"), std::string::npos) <<
    r.problems[0];
  EXPECT_NE(r.summary.find("\"local_undelivered\":1,\"local_undelivered_planted\":0"),
    std::string::npos) << r.summary;
  // Nothing of a settled local edge is in flight at stop.
  EXPECT_NE(r.summary.find("\"owed_at_close\":0"), std::string::npos) << r.summary;
}

TEST_F(LocalNowFixture, PlantedDropIsCountedPerEdgeAndOnlyItPasses)
{
  // A planted drop on one subscriber must not hide a
  // real undelivered sample on a second one.
  t.add_edge(1, 8, 1000000, 100000000);
  t.set_local_now(1);
  clock = kTag;
  t.predict(g, 1, Origin::ADMITTED, {0, 1}, true, kTag);
  t.commit(g, 1, true);
  EXPECT_EQ(t.local_now_edges(g, 1), (std::vector<uint32_t>{0, 1}));
  EXPECT_EQ(t.settle_local(g, 1, {0}), 2u);
  EXPECT_EQ(t.counts(0).local_undelivered_planted, 1u);
  EXPECT_EQ(t.counts(0).local_undelivered, 0u);
  EXPECT_EQ(t.counts(1).local_undelivered, 1u);
  for (uint32_t e : {0u, 1u}) {
    t.arrive(e, t.in_flight(e), kTag + 1000000);
    auto tok = t.pop_released(e, kTag + 1000000);
    ASSERT_TRUE(tok.has_value());
    Sample out;
    const Outcome j = t.join(*tok, milliseconds(5000), &out);
    EXPECT_EQ(j, Outcome::LOST) << "edge " << e << ": " << outcome_msg(Outcome::LOST, j);
  }
  t.close_epoch();
  auto r = t.reconcile();
  ASSERT_FALSE(r.ok);
  ASSERT_EQ(r.problems.size(), 1u) << r.problems.back();
  EXPECT_NE(r.problems[0].find("local_undelivered edge 1: 1"), std::string::npos) <<
    r.problems[0];

  // Only the planted drop: the run reconciles.
  Table u{60};
  u.add_edge(0, 7, 1000000, 100000000);
  u.set_local_now(0);
  u.register_gid(g);
  u.predict(g, 1, Origin::ADMITTED, {0}, true, kTag);
  u.commit(g, 1, true);
  EXPECT_EQ(u.settle_local(g, 1, {0}), 1u);
  u.arrive(0, u.in_flight(0), 0);
  auto tok = u.pop_released(0, 0);
  ASSERT_TRUE(tok.has_value());
  Sample out;
  const Outcome j = u.join(*tok, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::LOST) << outcome_msg(Outcome::LOST, j);
  u.close_epoch();
  auto ru = u.reconcile();
  EXPECT_TRUE(ru.ok) << (ru.problems.empty() ? "" : ru.problems.front());
  EXPECT_NE(ru.summary.find("\"local_undelivered\":0,\"local_undelivered_planted\":1"),
    std::string::npos) << ru.summary;
}

TEST_F(LocalNowFixture, UnsettledAbsentSampleEndsLostAtTheJoinWithoutAWait)
{
  // No settle_local (a wiring gap): the join still never waits on a local edge.
  uint64_t k = predict();
  t.commit(g, k, true);
  Token tok = arrive_one();
  Sample out;
  const uint64_t waits = t.join_waits();
  Outcome j = t.join(tok, milliseconds(5000), &out);
  EXPECT_EQ(j, Outcome::LOST) << outcome_msg(Outcome::LOST, j);
  EXPECT_EQ(t.join_waits(), waits) << "the join waited: it entered the timed wait on a "
    "local_now edge";
  EXPECT_EQ(t.counts(0).local_undelivered, 1u);
}

TEST_F(LocalNowFixture, PredictedPublicationHasNoCutoff)
{
  // (d) the cutoff a timed edge would get is S(a) + d + T = kCutoff.
  uint64_t k = predict();
  t.commit(g, k, true);
  t.settle_local(g, k, {0});
  Token tok = arrive_one();
  EXPECT_EQ(t.cutoff(tok), kNoCutoff) << "expected no cutoff (INT64_MAX) on a local_now edge, "
    "got " << t.cutoff(tok) << " (S(a) + d + T = " << kCutoff << ")";
  Sample out;
  t.join(tok, milliseconds(0), &out);
  const std::string js = summary();
  EXPECT_NE(js.find("\"local_now\":true,\"cutoff\":\"none\""), std::string::npos) << js;
}

TEST(CorrLocalNow, CrossFederateRebindAndDeferredEdgesKeepTheirWindow)
{
  // (c) regression guard: only a plain local edge becomes local_now.
  constexpr int64_t kTag = CutoffFixture::kTag;
  constexpr int64_t kCut = CutoffFixture::kCutoff;
  using ros2_lf_binding::corr::Role;
  int64_t clock = kTag;
  const Gid g = gid(1);
  Table x{61};
  x.set_clock([&clock] {return clock;});
  x.add_edge(0, 7, 1000000, 100000000, -1, 0, 0, 0, Role::INGRESS);
  x.add_edge(1, 8, 1000000, 100000000, -1, 0, 0, 0, Role::EGRESS);
  x.add_edge(2, 9, 1000000, 100000000);  // sub_rebind, set first
  x.add_edge(3, 10, 1000000, 100000000);  // local_now, then sub_rebind
  x.add_edge(4, 11, 1000000, 100000000);  // deferred
  x.add_edge(5, 12, 1000000, 100000000);  // local_now
  x.set_sub_rebind(2);
  x.set_local_now(3);
  x.set_sub_rebind(3);
  EXPECT_TRUE(x.set_deferred(4));
  for (uint32_t e = 0; e < 6; ++e) {
    x.set_local_now(e);
  }
  x.set_local_now(9);  // no such edge: ignored
  EXPECT_FALSE(x.local_now(0)) << "an ingress edge became local_now";
  EXPECT_FALSE(x.local_now(1)) << "an egress edge became local_now";
  EXPECT_FALSE(x.local_now(2)) << "a sub_rebind edge became local_now";
  EXPECT_FALSE(x.local_now(3)) << "set_sub_rebind left local_now set";
  EXPECT_FALSE(x.local_now(4)) << "a deferred edge became local_now";
  EXPECT_TRUE(x.local_now(5));
  EXPECT_FALSE(x.set_deferred(5)) << "join: deferred accepted on a local_now edge";

  // Ingress keeps D = S(a) + d + T.
  std::vector<ros2_lf_binding::corr::XRecord> rec{{g, 1, kTag, kTag}};
  x.arrive_remote(0, rec, kTag, kTag + 1000000, 0);
  clock = kCut + 1;
  SampleOutcome o = x.on_sample(0, g, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);

  // The local edges 2, 3 and 4 keep the cutoff; edge 5 has none.
  const Gid w = gid(2);
  x.register_gid(w);
  clock = kTag;
  x.predict(w, 1, Origin::ADMITTED, {1, 2, 3, 4, 5}, true, kTag);
  x.commit(w, 1, true);
  EXPECT_EQ(x.local_now_edges(w, 1), std::vector<uint32_t>{5});
  clock = kCut + 1;
  for (uint32_t e : {2u, 3u, 4u}) {
    o = x.on_sample(e, w, 1, sample(1));
    EXPECT_EQ(o, SampleOutcome::LATE) << "edge " << e << ": " << late_msg(o);
  }
  o = x.on_sample(5, w, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << ros2_lf_binding::corr::sample_outcome_name(o);
}

TEST(CorrLocalNow, LocalNowEdgesNameEachFanInLeadOnceInEdgeOrder)
{
  const Gid g = gid(1);
  Table t{62};
  for (uint32_t e = 0; e < 5; ++e) {
    t.add_edge(e, 7 + e, 0, 100000000);
  }
  ASSERT_TRUE(t.set_fan_in(3, 3, 0));  // group led by 3: members 3 and 4
  ASSERT_TRUE(t.set_fan_in(4, 3, 1));
  for (uint32_t e : {0u, 3u, 4u}) {
    t.set_local_now(e);
  }
  t.register_gid(g);
  t.predict(g, 1, Origin::ADMITTED, {4, 1, 0, 3}, true, 0);
  EXPECT_EQ(t.local_now_edges(g, 1), (std::vector<uint32_t>{0, 3})) << "after predict";
  t.commit(g, 1, true);
  EXPECT_EQ(t.local_now_edges(g, 1), (std::vector<uint32_t>{0, 3}));
  // Planted is per edge: the lead's id does not cover member 4's real loss.
  EXPECT_EQ(t.settle_local(g, 1, {3}), 3u);
  EXPECT_EQ(t.counts(3).local_undelivered_planted, 1u);
  EXPECT_EQ(t.counts(4).local_undelivered_planted, 0u);
  EXPECT_EQ(t.counts(4).local_undelivered, 1u) << "a planted lead hid member 4's loss";
  EXPECT_EQ(t.counts(0).local_undelivered, 1u);
  EXPECT_EQ(t.counts(1).local_undelivered, 0u) << "a timed edge was settled";
  t.predict(g, 2, Origin::ADMITTED, {0}, true, 0);
  t.commit(g, 2, false);
  EXPECT_TRUE(t.local_now_edges(g, 2).empty()) << "a failed publish has no take";
  EXPECT_EQ(t.settle_local(g, 2, {}), 0u);
  EXPECT_TRUE(t.local_now_edges(gid(9), 1).empty()) << "unknown writer";
}

/// Edge 0 of the cutoff fixture with `join: deferred`.
struct DeferredFixture : CutoffFixture
{
  void SetUp() override
  {
    CutoffFixture::SetUp();
    t.set_deferred(0);
  }
};

TEST_F(DeferredFixture, ReleaseMovesToTheCutoffTag)
{
  EXPECT_TRUE(t.deferred(0));
  EXPECT_EQ(t.release_extra_ns(0), 100000000) << "the drain must wake at release + T";
  Table u{50};
  u.add_edge(0, 7, 1000000, 100000000);
  EXPECT_FALSE(u.deferred(0)) << "blocking stays the default";
  EXPECT_EQ(u.release_extra_ns(0), 0);
  u.set_self_local(0);
  EXPECT_FALSE(u.set_deferred(0)) << "a self edge's sample is present, the opt-in is refused";
  EXPECT_FALSE(u.deferred(0));
  EXPECT_FALSE(u.set_deferred(5)) << "no such edge";
  Table v{51};
  v.add_edge(0, 7, 1000000, 100000000, -1, 0, 0, 0, ros2_lf_binding::corr::Role::EGRESS);
  EXPECT_FALSE(v.set_deferred(0)) << "an egress edge has no join, the opt-in is refused";
  EXPECT_FALSE(v.deferred(0));
}

TEST_F(DeferredFixture, SampleTakenAfterTheCutoffBeforeALaggingJoinIsLate)
{
  // The race: the sample is taken in at or after the
  // cutoff, the LF worker has not run the join of the cutoff tag yet. It is
  // late at intake, and the lagging join never hands it out.
  Sample out;
  uint64_t k1 = predict();
  t.commit(g, k1, true);
  Token tok1 = arrive_one();
  clock = kCutoff;  // at the cutoff: late on a deferred edge
  SampleOutcome o = t.on_sample(0, g, k1, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  clock = kCutoff + 30000000;  // the worker reaches the join 30 ms later
  Outcome j = t.join(tok1, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::TIMED_OUT) << outcome_msg(Outcome::TIMED_OUT, j);
  EXPECT_EQ(out.message, nullptr);

  uint64_t k2 = predict();
  t.commit(g, k2, true);
  Token tok2 = arrive_one();
  clock = kCutoff + 1;
  o = t.on_sample(0, g, k2, sample(2));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  clock = kCutoff + 30000000;
  j = t.join(tok2, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::TIMED_OUT) << outcome_msg(Outcome::TIMED_OUT, j);
  EXPECT_EQ(out.message, nullptr);

  EXPECT_EQ(t.retained(), 0u);
  EXPECT_EQ(t.counts(0).missing, 2u);
  // Exactly one terminal outcome per record: TIMED_OUT once each, no match,
  // and a second join of either token is a duplicate, not a new outcome.
  EXPECT_EQ(t.join(tok1, milliseconds(0), &out), Outcome::DUPLICATE);
  EXPECT_EQ(t.join(tok2, milliseconds(0), &out), Outcome::DUPLICATE);
  const auto & c = t.counts(0);
  EXPECT_EQ(c.expectations, 2u);
  uint64_t terminal = 0;
  for (const auto & kv : c.outcomes) {
    terminal += kv.second;
  }
  EXPECT_EQ(terminal, 2u) << "one terminal outcome per record";
  EXPECT_EQ(c.outcomes.count(Outcome::TIMED_OUT) ? c.outcomes.at(Outcome::TIMED_OUT) : 0u, 2u);
  EXPECT_EQ(c.outcomes.count(Outcome::MATCHED), 0u);
  EXPECT_EQ(c.samples.count(SampleOutcome::LATE) ? c.samples.at(SampleOutcome::LATE) : 0u, 2u);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
}

TEST_F(DeferredFixture, PreCutoffSampleMatchesWhenTheJoinRunsLate)
{
  uint64_t k = predict();
  t.commit(g, k, true);
  Token tok = arrive_one();
  clock = kCutoff - 1;
  EXPECT_EQ(t.on_sample(0, g, k, sample(7)), SampleOutcome::RETAINED);
  clock = kCutoff + 50000000;  // a slow worker joins 50 ms after the cutoff
  Sample out;
  Outcome j = t.join(tok, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::MATCHED) << outcome_msg(Outcome::MATCHED, j);
  EXPECT_EQ(out.message ? payload_of(out) : -1, 7);
}

TEST_F(DeferredFixture, AbsentSampleTimesOutAtTheCutoffTagWithoutAWait)
{
  uint64_t k = predict();
  t.commit(g, k, true);
  Token tok = arrive_one();
  clock = kCutoff;  // LF runs the join at the cutoff tag
  Sample out;
  const uint64_t waits = t.join_waits();
  Outcome j = t.join(tok, milliseconds(5000), &out);
  EXPECT_EQ(j, Outcome::TIMED_OUT) << outcome_msg(Outcome::TIMED_OUT, j);
  EXPECT_EQ(t.join_waits(), waits) << "a deferred join waited for a lost sample";
  EXPECT_EQ(out.message, nullptr);

  EXPECT_EQ(t.counts(0).missing, 1u);
  t.close_epoch();
  EXPECT_TRUE(t.reconcile().ok);
}

TEST_F(DeferredFixture, JoinBeforeTheCutoffDecidesAtOnceAndALaterSampleIsLate)
{
  // The join decides from the table as it stands. With
  // the injected clock 20 ms before the cutoff and the sample absent, a
  // waiting join would block until the cutoff (or the 5 s bound).
  uint64_t k = predict();
  t.commit(g, k, true);
  Token tok = arrive_one();
  clock = kCutoff - 20000000;
  Sample out;
  const uint64_t waits = t.join_waits();
  Outcome j = t.join(tok, milliseconds(5000), &out);
  EXPECT_EQ(j, Outcome::TIMED_OUT) << outcome_msg(Outcome::TIMED_OUT, j);
  EXPECT_EQ(t.join_waits(), waits) << "a deferred join waited for its sample";
  EXPECT_EQ(out.message, nullptr);
  clock = kCutoff - 10000000;  // the sample comes after the join, before the cutoff
  SampleOutcome o = t.on_sample(0, g, k, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
  EXPECT_EQ(t.retained(), 0u);
  EXPECT_EQ(t.counts(0).missing, 1u);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
}

TEST(CorrDeferred, IngressSampleAtTheCutoffIsLate)
{
  constexpr int64_t kTag = CutoffFixture::kTag;
  constexpr int64_t kCut = CutoffFixture::kCutoff;
  int64_t clock = kTag;
  const Gid g = gid(1);
  auto make = [&clock](uint32_t id, bool deferred) {
      auto x = std::make_unique<Table>(id);
      x->set_clock([&clock] {return clock;});
      x->add_edge(0, 7, 1000000, 100000000, -1, 0, 0, 0, ros2_lf_binding::corr::Role::INGRESS);
      if (deferred) {
        x->set_deferred(0);
      }
      std::vector<ros2_lf_binding::corr::XRecord> rec{{gid(1), 1, kTag, kTag}};
      x->arrive_remote(0, rec, kTag, kTag + 1000000, 0);
      return x;
    };
  auto blocking = make(52, false);
  auto deferred = make(53, true);
  clock = kCut;
  SampleOutcome o = blocking->on_sample(0, g, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << "a blocking edge keeps stamp <= cutoff";
  o = deferred->on_sample(0, g, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << late_msg(o);
}

TEST(CorrDeferred, IngressRecordAfterTheCutoffAdoptsAPreCutoffSample)
{
  // The sample is taken in before the cutoff, its
  // record (the expectation) comes after it. A deferred edge decides by the
  // intake stamp alone and matches; a blocking edge refuses the late record.
  constexpr int64_t kTag = CutoffFixture::kTag;
  constexpr int64_t kCut = CutoffFixture::kCutoff;
  for (const bool deferred : {true, false}) {
    int64_t clock = kTag;
    const Gid g = gid(1);
    Table x{deferred ? 54u : 55u};
    x.set_clock([&clock] {return clock;});
    x.add_edge(0, 7, 1000000, 100000000, -1, 0, 0, 0, ros2_lf_binding::corr::Role::INGRESS);
    if (deferred) {
      ASSERT_TRUE(x.set_deferred(0));
    }
    clock = kCut - 1;
    EXPECT_EQ(x.on_sample(0, g, 1, sample(9)), SampleOutcome::RETAINED);
    clock = kCut + 5000000;  // the record comes 5 ms after the cutoff
    std::vector<ros2_lf_binding::corr::XRecord> rec{{g, 1, kTag, kTag}};
    ASSERT_TRUE(x.arrive_remote(0, rec, kTag, clock, 0));
    auto tok = x.pop_released(0, clock);
    ASSERT_TRUE(tok.has_value());
    Sample out;
    Outcome j = x.join(*tok, milliseconds(0), &out);
    // The intake stamp decides on both join kinds. A blocking
    // edge no longer refuses an on-time sample because its record was
    // processed after the cutoff (the worker ran behind).
    EXPECT_EQ(j, Outcome::MATCHED) << (deferred ? "deferred: " : "blocking: ") <<
      outcome_msg(Outcome::MATCHED, j);
    EXPECT_EQ(out.message ? payload_of(out) : -1, 9);
    EXPECT_EQ(x.counts(0).missing, 0u);
    x.close_epoch();
    auto r = x.reconcile();
    EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
  }
}

// A drain reaction runs its callback once per record due at its
// tag, and B_e bounds one invocation. Two invocations that publish one record
// each on a B = 1 edge are within the bound; the same two records from one
// invocation (no end_invocation between them) exceed it.
TEST(CorrBurst, BurstIsCountedPerCallbackInvocation)
{
  auto run = [](bool split) {
      Table t{45};
      const Gid g = gid(3);
      t.add_edge(0, 7, 1000000, -1, -1, 1);
      t.register_gid(g);
      for (uint64_t k = 1; k <= 2; ++k) {
        t.predict(g, k, Origin::ADMITTED, {0});
        t.commit(g, k, true);
        if (split) {
          t.end_invocation();
        }
      }
      uint32_t fresh = 0;
      EXPECT_EQ(t.emit(0, &fresh), 2u);
      EXPECT_EQ(fresh, 2u) << "the emit still carries both records";
      t.close_epoch();
      std::string all;
      for (const auto & p : t.reconcile().problems) {
        all += p + "\n";
      }
      return all;
    };
  const std::string split = run(true);
  EXPECT_EQ(split.find("burst_exceeded"), std::string::npos) << split;
  const std::string one = run(false);
  EXPECT_NE(one.find("burst_exceeded edge 0: 2 records in one reaction > B = 1"),
    std::string::npos) << one;
}

TEST(CorrBurst, MoreRecordsThanBInOneReactionIsAReconcileProblem)
{
  Table t{44};
  const Gid g = gid(2);
  t.add_edge(0, 7, 1000000, -1, -1, 2);
  t.register_gid(g);
  for (uint64_t k = 1; k <= 3; ++k) {
    t.predict(g, k, Origin::ADMITTED, {0});
    t.commit(g, k, true);
  }
  uint32_t fresh = 0;
  EXPECT_EQ(t.emit(0, &fresh), 3u);
  t.close_epoch();
  auto r = t.reconcile();
  ASSERT_FALSE(r.ok);
  EXPECT_NE(r.problems[0].find("burst_exceeded edge 0: 3 records"), std::string::npos) <<
    r.problems[0];
}

// The generated retain and carrier bounds replace the fixed caps.
// Fixture `one` emits retain 3, carrier 1; k 9 emits carrier 9 > kCarrierCap.
TEST(CorrBounds, RetainBoundOverflowsTheFourthSample)
{
  Table t{45};
  const Gid g = gid(3);
  t.add_edge(0, 7, 1000000, -1, -1, 1, 3, 1);
  t.register_gid(g);
  for (uint64_t k = 1; k <= 4; ++k) {
    t.predict(g, k, Origin::ADMITTED, {0});
    t.commit(g, k, true);
  }
  for (uint64_t k = 1; k <= 3; ++k) {
    EXPECT_EQ(t.on_sample(0, g, k, sample(static_cast<int>(k))), SampleOutcome::RETAINED) <<
      "sample " << k << " is within retain 3";
  }
  EXPECT_EQ(t.on_sample(0, g, 4, sample(4)), SampleOutcome::OVERFLOW) <<
    "sample 4 exceeds retain 3";
  EXPECT_EQ(t.retained(), 3u);
}

TEST(CorrBounds, CarrierBoundRejectsTheSecondToken)
{
  Table t{46};
  const Gid g = gid(4);
  t.add_edge(0, 7, 1000000, -1, -1, 1, 3, 1);
  t.register_gid(g);
  for (uint64_t k = 1; k <= 2; ++k) {
    t.predict(g, k, Origin::ADMITTED, {0});
    t.commit(g, k, true);
  }
  t.arrive(0, 2, 0);
  EXPECT_EQ(t.carrier_size(0), 1u) << "carrier 1 holds one token";
  EXPECT_EQ(t.counts(0).outcomes[Outcome::PUSH_OVERFLOW], 1u);
}

TEST(CorrBounds, CarrierBoundAboveTheDefaultCapHoldsNine)
{
  Table t{47};
  const Gid g = gid(5);
  t.add_edge(0, 7, 1000000, -1, -1, 9, 19, 9);
  t.register_gid(g);
  for (uint64_t k = 1; k <= 10; ++k) {
    t.predict(g, k, Origin::ADMITTED, {0});
    t.commit(g, k, true);
  }
  t.arrive(0, 10, 0);
  EXPECT_EQ(t.carrier_size(0), 9u) << "carrier 9 holds nine tokens, not kCarrierCap 8";
  EXPECT_EQ(t.counts(0).outcomes[Outcome::PUSH_OVERFLOW], 1u);
}

}  // namespace

// Controlled shutdown. A join waiting below the stop tag ends within the
// stop's join bound as EPOCH_CLOSE and is counted pending at the stop, not
// missing; a sample that lands before that deadline still matches; a sample
// still in flight for an expectation that already ended missing is taken late
// by the stop drain.
TEST_F(Fixture, AJoinPendingAtTheStopEndsPendingNotMissing)
{
  uint64_t k = publish();
  auto toks = move_all();
  std::vector<Table::PendingJoin> pending;
  std::thread stopper([&]() {
      std::this_thread::sleep_for(milliseconds(50));
      pending = t.note_stop_requested(200 * 1000000);  // the join bound of the stop
    });
  Sample out;
  const auto t0 = std::chrono::steady_clock::now();
  const Outcome j = t.join(toks.at(0), milliseconds(2000), &out);
  const auto took = std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - t0);
  stopper.join();
  EXPECT_EQ(j, Outcome::EPOCH_CLOSE)
    << "a join pending at the stop was counted " << static_cast<int>(j)
    << " (TIMED_OUT = missing) instead of EPOCH_CLOSE (pending at the stop)";
  EXPECT_LT(took.count(), 1500) << "the join did not end within the stop's join bound";
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.at(0).edge, 0u);
  EXPECT_EQ(pending.at(0).ordinal, k);
  const auto c = t.counts(0);
  EXPECT_EQ(c.missing, 0u) << "a sample still in flight at the stop was counted missing";
  EXPECT_EQ(c.pending_at_stop, 1u);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_NE(r.summary.find("\"pending_at_stop\":1"), std::string::npos) << r.summary;
  EXPECT_NE(r.summary.find("\"owed_at_close\":1"), std::string::npos) << r.summary;
}

TEST_F(Fixture, ASampleLandingBeforeTheStopDeadlineStillMatches)
{
  uint64_t k = publish();
  auto toks = move_all();
  std::thread stopper([&]() {
      std::this_thread::sleep_for(milliseconds(20));
      t.note_stop_requested(1000 * 1000000);
      std::this_thread::sleep_for(milliseconds(50));
      t.on_sample(0, g, k, sample(9));
    });
  Sample out;
  EXPECT_EQ(t.join(toks.at(0), milliseconds(2000), &out), Outcome::MATCHED);
  stopper.join();
  EXPECT_EQ(payload_of(out), 9);
  EXPECT_EQ(t.counts(0).pending_at_stop, 0u);
  EXPECT_EQ(t.counts(0).missing, 0u);
}

// The campaign path: an expectation with a cutoff that passed before the join
// (the program lagged) ends NOT_READY and missing; its sample is still in
// flight, so the stop drain waits for it and takes it late (fake clock: the
// drain's bound is real time, the cutoff is table time).
TEST_F(CutoffFixture, TheStopDrainTakesASampleStillInFlightLate)
{
  uint64_t k = predict();
  t.commit(g, k, true);
  clock = kCutoff + 1;
  Token tok = arrive_one();
  Sample out;
  ASSERT_EQ(t.join(tok, milliseconds(0), &out), Outcome::NOT_READY);
  ASSERT_EQ(t.counts(0).missing, 1u);
  std::thread ingress([&]() {
      std::this_thread::sleep_for(milliseconds(50));
      t.on_sample(0, g, k, sample(5));
    });
  const auto t0 = std::chrono::steady_clock::now();
  const size_t owed = t.drain_in_flight(2000 * 1000000);
  const auto took = std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - t0);
  ingress.join();
  EXPECT_EQ(owed, 0u) << "the drain did not see the sample land";
  EXPECT_LT(took.count(), 1500) << "the drain waited past the sample";
  EXPECT_EQ(t.counts(0).samples[SampleOutcome::LATE], 1u);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_NE(r.summary.find("\"owed_at_close\":0"), std::string::npos) << r.summary;
}

TEST_F(CutoffFixture, TheStopDrainEndsAtItsBoundWhenTheSampleNeverComes)
{
  uint64_t k = predict();
  t.commit(g, k, true);
  clock = kCutoff + 1;
  Token tok = arrive_one();
  Sample out;
  ASSERT_EQ(t.join(tok, milliseconds(0), &out), Outcome::NOT_READY);
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(t.drain_in_flight(100 * 1000000), 1u);
  const auto took = std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - t0);
  EXPECT_GE(took.count(), 90);
  EXPECT_LT(took.count(), 1000);
  t.close_epoch();
  auto r = t.reconcile();
  EXPECT_NE(r.summary.find("\"owed_at_close\":1"), std::string::npos) << r.summary;
}

// A local writer's history pruned the oldest publication once
// 1024 newer ones existed, whatever its state. A sample of a publication whose
// expectation was still open, inside its cutoff, then read LATE and the
// expectation ended missing. The history now keeps every publication with an
// open expectation and prunes the ended ones around it.
TEST_F(CutoffFixture, AnOpenExpectationKeepsItsPublicationPastTheWriterHistory)
{
  const uint64_t k1 = predict();  // edge 0, cutoff kCutoff
  t.commit(g, k1, true);
  Token tok = arrive_one();
  // 1100 later publications of the same writer: more than the 1024 kept.
  // They name no edge, so none of them holds an expectation.
  for (int i = 0; i < 1100; ++i) {
    t.predict(g, ++next, Origin::ADMITTED, {}, false, kTag);
    t.commit(g, next, true);
  }
  clock = kCutoff - 1;  // inside the cutoff of publication 1
  SampleOutcome o = t.on_sample(0, g, k1, sample(1));
  EXPECT_EQ(o, SampleOutcome::RETAINED) <<
    "a sample of a still open expectation, 1 ns inside its cutoff, after 1100 later "
    "publications of its writer, was counted " << ros2_lf_binding::corr::sample_outcome_name(o) <<
    " (the writer history dropped its publication)";
  Sample out;
  EXPECT_EQ(t.join(tok, milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(t.counts(0).missing, 0u);
}

// The oldest open publication stopped the pruning, so
// one open publication at the head of the history (a lost sample, its
// expectation still open) pinned every later ended publication and the
// history grew with the commit count. The ended ones around an open one are
// now pruned: the history stays at the newest kWriterHistory ordinals plus
// the older publications still open (here: one).
TEST_F(CutoffFixture, AnOpenHeadPublicationDoesNotPinTheEndedHistory)
{
  const uint64_t k1 = predict();  // edge 0: its expectation stays open
  t.commit(g, k1, true);
  Token tok = arrive_one();
  constexpr uint64_t kEnded = 10 * ros2_lf_binding::corr::kWriterHistory;
  size_t worst = 0;
  for (uint64_t i = 0; i < kEnded; ++i) {
    t.predict(g, ++next, Origin::ADMITTED, {}, false, kTag);  // no edge: ended at commit
    t.commit(g, next, true);
    worst = std::max(worst, t.writer_history(g));
  }
  EXPECT_LE(worst, ros2_lf_binding::corr::kWriterHistory + 1) <<
    "one open publication at the head pinned the writer history: it held " << worst <<
    " publications after " << kEnded << " ended commits (bound kWriterHistory + 1 open = " <<
    ros2_lf_binding::corr::kWriterHistory + 1 << ")";
  // Ordinal 5 ended and was pruned above the open head (the floor cannot pass
  // the open publication): a stray sample of it still reads LATE.
  SampleOutcome o = t.on_sample(0, g, 5, sample(5));
  EXPECT_EQ(o, SampleOutcome::LATE) <<
    "a stray sample of pruned publication 5 above the open head read " <<
    ros2_lf_binding::corr::sample_outcome_name(o);
  // The open head still resolves.
  clock = kCutoff - 1;
  o = t.on_sample(0, g, k1, sample(1));
  EXPECT_EQ(o, SampleOutcome::RETAINED) << ros2_lf_binding::corr::sample_outcome_name(o);
  Sample out;
  EXPECT_EQ(t.join(tok, milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(t.counts(0).missing, 0u);
  // Once it ended, the next sweep of the older publications (at most
  // max(kHeldRecheck, held) commits later) prunes it too.
  for (size_t i = 0; i < ros2_lf_binding::corr::kHeldRecheck; ++i) {
    t.predict(g, ++next, Origin::ADMITTED, {}, false, kTag);
    t.commit(g, next, true);
  }
  EXPECT_EQ(t.writer_history(g), ros2_lf_binding::corr::kWriterHistory);
  o = t.on_sample(0, g, k1, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << ros2_lf_binding::corr::sample_outcome_name(o);
}

// `first + kWriterHistory < assigned` kept
// kWriterHistory + 1 ended publications (ordinals 1..1025 all kept). The
// history now keeps exactly the newest kWriterHistory.
TEST_F(CutoffFixture, TheWriterHistoryKeepsExactlyKWriterHistoryEndedPublications)
{
  constexpr uint64_t kKeep = ros2_lf_binding::corr::kWriterHistory;
  for (uint64_t i = 0; i < kKeep; ++i) {
    t.predict(g, ++next, Origin::ADMITTED, {}, false, kTag);
    t.commit(g, next, true);
  }
  EXPECT_EQ(t.writer_history(g), kKeep);
  SampleOutcome o = t.on_sample(0, g, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::UNSUPPORTED) << "ordinal 1 of " << kKeep << " pruned: " <<
    ros2_lf_binding::corr::sample_outcome_name(o);
  t.predict(g, ++next, Origin::ADMITTED, {}, false, kTag);
  t.commit(g, next, true);
  EXPECT_EQ(t.writer_history(g), kKeep) <<
    "after " << kKeep + 1 << " ended publications the writer history holds " <<
    t.writer_history(g) << ", not " << kKeep;
  o = t.on_sample(0, g, 1, sample(1));
  EXPECT_EQ(o, SampleOutcome::LATE) << "ordinal 1, outside the newest " << kKeep << ", read " <<
    ros2_lf_binding::corr::sample_outcome_name(o);
  o = t.on_sample(0, g, 2, sample(2));
  EXPECT_EQ(o, SampleOutcome::UNSUPPORTED) << ros2_lf_binding::corr::sample_outcome_name(o);
}

/// A replaced reader's sample of a later publish, taken
/// before commit() made the expectation. The prediction has the publish tag,
/// so the sample is STALE_READER at intake and never matches. Before the fix
/// the stale test needed the expectation: the sample was retained and the
/// record MATCHED with the old reader's copy.
TEST_F(Fixture, AReplacedReadersSampleTakenBeforeCommitIsStale)
{
  t.set_sub_rebind(0);
  t.note_reader_created(0, 100);
  t.note_reader_created(0, 130);
  t.predict(g, 1, Origin::ADMITTED, {0}, true, 140);
  EXPECT_EQ(
    t.on_sample(0, g, 1, sample(7), nullptr, nullptr, 100), SampleOutcome::STALE_READER);
  t.commit(g, 1, true);
  next = 1;
  auto toks = move_all();
  ASSERT_EQ(toks.size(), 1u);
  Sample out;
  EXPECT_NE(t.join(toks[0], milliseconds(0), &out), Outcome::MATCHED)
    << "the record matched with the replaced reader's sample";
  EXPECT_EQ(t.retained(), 0u);
}

/// A record the new reader missed (it had not matched the
/// writer yet) while the replaced reader's copy was STALE_READER ends LOST.
/// The reconcile names it lost_discovery_gap, apart from a network loss.
TEST_F(Fixture, ALostRecordWhoseOnlyCopyWasStaleIsADiscoveryGap)
{
  t.set_sub_rebind(0);
  t.note_reader_created(0, 100);
  t.note_reader_created(0, 130);
  auto pub_at = [&](int64_t tag) {
      t.predict(g, ++next, Origin::ADMITTED, {0}, true, tag);
      t.commit(g, next, true);
      return next;
    };
  const uint64_t k1 = pub_at(140);
  const uint64_t k2 = pub_at(150);
  auto toks = move_all();
  ASSERT_EQ(toks.size(), 2u);
  EXPECT_EQ(
    t.on_sample(0, g, k1, sample(1), nullptr, nullptr, 100), SampleOutcome::STALE_READER);
  EXPECT_EQ(t.on_sample(0, g, k2, sample(2), nullptr, nullptr, 130), SampleOutcome::RETAINED);
  Sample out;
  EXPECT_EQ(t.join(toks[0], milliseconds(0), &out), Outcome::LOST);
  EXPECT_EQ(t.join(toks[1], milliseconds(0), &out), Outcome::MATCHED);
  // A loss the new reader alone saw: LOST, not a discovery gap.
  pub_at(160);
  const uint64_t k4 = pub_at(170);
  toks = move_all();
  ASSERT_EQ(toks.size(), 2u);
  EXPECT_EQ(t.on_sample(0, g, k4, sample(4), nullptr, nullptr, 130), SampleOutcome::RETAINED);
  EXPECT_EQ(t.join(toks[0], milliseconds(0), &out), Outcome::LOST);
  EXPECT_EQ(t.join(toks[1], milliseconds(0), &out), Outcome::MATCHED);
  auto c = t.counts(0);
  EXPECT_EQ(c.outcomes[Outcome::LOST], 2u);
  EXPECT_EQ(c.lost_discovery_gap, 1u);
  t.close_epoch();
  const auto r = t.reconcile();
  EXPECT_TRUE(r.ok);
  EXPECT_NE(r.summary.find("\"lost_discovery_gap\":1"), std::string::npos) << r.summary;
}
