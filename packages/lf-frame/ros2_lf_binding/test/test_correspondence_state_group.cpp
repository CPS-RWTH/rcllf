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

/// @file test_correspondence_state_group.cpp
/// @brief Correspondence state machine (T2): fan-in groups
///        and same-tag / zero-link release.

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

/// One drain's pops as (member edge, ordinal).
using Pops = std::vector<std::pair<uint32_t, uint64_t>>;

/// A group of two members into one subscription. Edge 0 leads (lowest
/// edge id); publisher `ga` sends on edge 0, `gb` on edge 1. The ranks follow
/// the publisher instance names, so a test can give edge 1 rank 0.
struct GroupFixture : ::testing::Test
{
  static constexpr int64_t kD = 5000000;
  static constexpr int64_t kT = 100000000;
  static constexpr int64_t kTag = 1000000000;
  Table t{60};
  int64_t clock = kTag;
  const Gid ga = gid(0xa);
  const Gid gb = gid(0xb);
  uint64_t na = 0;
  uint64_t nb = 0;
  void make(
    int64_t d = kD, uint32_t rank0 = 0, uint32_t rank1 = 1, Role role = Role::LOCAL,
    uint32_t carrier = 0)
  {
    t.set_clock([this] {return clock;});
    t.add_edge(0, 7, d, kT, -1, 0, 0, carrier, role);
    t.add_edge(1, 7, d, kT, -1, 0, 0, carrier, role);
    ASSERT_TRUE(t.set_fan_in(0, 0, rank0));
    ASSERT_TRUE(t.set_fan_in(1, 0, rank1));
    t.register_gid(ga);
    t.register_gid(gb);
  }
  /// One publication on member `edge` at tag (`time`, `micro`), then its
  /// arrive there. True when the arrive must wake the group's drain.
  bool send(uint32_t edge, int64_t time, uint32_t micro, int64_t d = kD)
  {
    const Gid & g = edge == 0 ? ga : gb;
    uint64_t & n = edge == 0 ? na : nb;
    t.predict(g, ++n, Origin::ADMITTED, {edge}, true, time);
    t.commit(g, n, true);
    return t.arrive(edge, t.in_flight(edge), time + d, micro);
  }
  /// The drain as the runtime runs it: called with the lead, one pop per wake.
  Pops drain(int64_t now)
  {
    Pops out;
    while (auto tok = t.pop_released(0, now)) {
      out.emplace_back(tok->edge, tok->ordinal);
      t.next_wake(0, now);
    }
    return out;
  }
  std::string problems()
  {
    std::string all;
    for (const auto & p : t.reconcile().problems) {
      all += p + "\n";
    }
    return all;
  }
};

TEST_F(GroupFixture, GroupDrainOrdersByRankAtEqualTag)
{
  make(kD, 1, 0);  // edge 1's publisher sorts first
  EXPECT_TRUE(send(0, kTag, 0)) << "the group's first arrive wakes its drain";
  EXPECT_FALSE(send(1, kTag, 0));
  EXPECT_EQ(drain(kTag + kD), (Pops{{1, 1}, {0, 1}}))
    << "equal delivery tags pop in rank order, not in arrival or edge order";
  EXPECT_EQ(t.group_members(0), (std::vector<uint32_t>{0, 1}));
}

// The call sequence of the combined ingress
// arrive. Lead edge 0 is rank 1, so edge id and rank disagree.
TEST_F(GroupFixture, CombinedIngressArriveDrainsRankZeroInlineThenReArms)
{
  make(kD, 1, 0, Role::INGRESS);
  const int64_t at = kTag + kD;
  // One reaction arrives every present member before it drains.
  EXPECT_TRUE(t.arrive_remote(0, {XRecord{ga, 1, kTag, kTag}}, kTag, at, 0));
  EXPECT_FALSE(t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, at, 0))
    << "the group has one wake: the combined wake is the first member's";
  auto first = t.pop_released(0, at, 0);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(first->edge, 1u) << "the inline drain at (t + d, 0) pops rank 0, not the lead";
  EXPECT_EQ(t.next_wake(0, at), 0) << "the rest re-arms the drain for (t + d, 1)";
  auto second = t.pop_released(0, at, 1);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->edge, 0u);
  EXPECT_EQ(t.next_wake(0, at), -1);
  EXPECT_EQ(t.order_violations(0), 0u);
}

TEST_F(GroupFixture, PerMemberInlineDrainsRunEdgeOrderAndBreachRank)
{
  // The INLINE sequence (rejected, not generated) on the same group: each
  // member's arrive drains its own record at (t + d, 0) before the next
  // member's arrive runs. Kept as the reason the MERGED drain exists.
  make(kD, 1, 0, Role::INGRESS);
  const int64_t at = kTag + kD;
  EXPECT_TRUE(t.arrive_remote(0, {XRecord{ga, 1, kTag, kTag}}, kTag, at, 0));
  auto first = t.pop_released(0, at, 0);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(first->edge, 0u);
  EXPECT_EQ(t.next_wake(0, at), -1);
  EXPECT_TRUE(t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, at, 0));
  auto second = t.pop_released(0, at, 0);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->edge, 1u);
  EXPECT_EQ(t.order_violations(0), 1u) << "rank 0 popped after rank 1 at one key time";
}

TEST_F(GroupFixture, MicrostepsCollapseForPositiveDelay)
{
  make();
  send(1, kTag, 0);
  send(0, kTag, 1);
  EXPECT_EQ(drain(kTag + kD), (Pops{{0, 1}, {1, 1}}))
    << "after d > 0 both land on (t + d, 0): the rank decides, not the publication microstep";
}

TEST_F(GroupFixture, ZeroDelayOrdersByPublicationTag)
{
  make(0);
  send(1, kTag, 0, 0);
  send(0, kTag, 1, 0);
  EXPECT_EQ(drain(kTag), (Pops{{1, 1}, {0, 1}}))
    << "with d = 0 the release tag is lf_delay_tag(publication tag, 0): (t, 1) before (t, 2)";
}

TEST_F(GroupFixture, ZeroDelayReleasesAtTheNextMicrostep)
{
  // reactor-c's lf_delay_tag((t, m), 0) is (t, m + 1), the
  // tag an `after 0` connection delivers at.
  make(0);
  ASSERT_TRUE(send(0, kTag, 3, 0));
  EXPECT_FALSE(t.pop_released(0, kTag, 3).has_value())
    << "a d = 0 record published at (t, 3) is released at lf_delay_tag((t, 3), 0) = (t, 4), "
    "not at its publication tag";
  EXPECT_EQ(t.next_wake(0, kTag), 0) << "due at a later microstep of t";
  auto tok = t.pop_released(0, kTag, 4);
  ASSERT_TRUE(tok.has_value()) << "released at (t, 4)";
  EXPECT_EQ(tok->ordinal, 1u);
}

TEST_F(GroupFixture, ZeroDelayAtTheLastMicrostepIsNeverDueBeforeItsPublication)
{
  // lf_delay_tag((t, m), 0) wraps m + 1 to 0 at the last microstep (reactor-c
  // core/tag.c); the table saturates there, so the record stays at (t, max).
  constexpr uint32_t kLast = ros2_lf_binding::corr::kLastMicrostep;
  make(0);
  ASSERT_TRUE(send(0, kTag, kLast, 0));
  EXPECT_FALSE(t.pop_released(0, kTag, 0).has_value())
    << "a d = 0 record published at (t, max) came due at (t, 0), before its publication tag";
  EXPECT_TRUE(t.pop_released(0, kTag, kLast).has_value()) << "released at (t, max)";
}

TEST_F(GroupFixture, CrossHostZeroDelayKeyEqualsTheOneProcessKey)
{
  // Member A (rank 1) publishes at (t, 0), member B (rank 0) at
  // (t, 2), over `after 0`. A arrives and pops at (t, 1), B arrives at (t, 3).
  // The cross-host table must key both records as one process does.
  make(0, 1, 0);  // one process: edge 0 is A, edge 1 is B
  Table x{62};    // the receiving federate of the same group
  x.set_clock([this] {return clock;});
  x.add_edge(0, 7, 0, kT, -1, 0, 0, 0, Role::INGRESS);
  x.add_edge(1, 7, 0, kT, -1, 0, 0, 0, Role::INGRESS);
  ASSERT_TRUE(x.set_fan_in(0, 0, 1));
  ASSERT_TRUE(x.set_fan_in(1, 0, 0));
  struct Pub
  {
    uint32_t edge;
    uint32_t micro;
  };
  for (const Pub & p : {Pub{0, 0}, Pub{1, 2}}) {
    send(p.edge, kTag, p.micro, 0);
    const XRecord rec{p.edge == 0 ? ga : gb, 1, kTag, kTag};
    x.arrive_remote(p.edge, {rec}, kTag, kTag, p.micro);
    for (uint32_t m = 0; m <= p.micro; ++m) {
      EXPECT_FALSE(t.pop_released(0, kTag, m).has_value()) << "one process, edge " << p.edge;
      EXPECT_FALSE(x.pop_released(0, kTag, m).has_value())
        << "edge " << p.edge << ": a d = 0 record published at (t, " << p.micro
        << ") came due at (t, " << m << "), before its one-process key (t, " << p.micro + 1
        << ")";
    }
    auto local = t.pop_released(0, kTag, p.micro + 1);
    auto remote = x.pop_released(0, kTag, p.micro + 1);
    ASSERT_TRUE(local.has_value());
    ASSERT_TRUE(remote.has_value()) << "edge " << p.edge << " due at (t, " << p.micro + 1 << ")";
    EXPECT_EQ(remote->edge, local->edge);
  }
  EXPECT_EQ(t.order_violations(0), 0u);
  EXPECT_EQ(x.order_violations(0), t.order_violations(0))
    << "B's cross-host key went back below A's: keyed (t, 1) instead of (t, 3)";
  x.close_epoch();
  for (const auto & p : x.reconcile().problems) {
    EXPECT_EQ(p.find("order_violations"), std::string::npos) << p;
  }
}

// The PUB sender over `after d`, d > 0. One time t, member A
// (`rank_a`) publishes at (t, 0) and (t, 1), member B at (t, 0). One process
// keys all three records (t + d, 0, rank, ordinal) and the drain pops one per
// microstep. Two hosts: A's second message collides on A's port and lands at
// (t + d, 1) (reactor-c patch 0002), the others at (t + d, 0); the merged
// drain files what came at a microstep before it pops. The sender writes the
// publication microstep m, an earlier d > 0 path wrote 0: the key is the same for
// both, because a d > 0 record's release microstep is 0 whatever m.
TEST_F(GroupFixture, CrossHostPositiveDelayKeyEqualsTheOneProcessKey)
{
  for (uint32_t rank_a : {0u, 1u}) {
    for (bool write_m : {true, false}) {
      SCOPED_TRACE(
        "A rank " + std::to_string(rank_a) + (write_m ? ", sender writes m" : ", sender writes 0"));
      Table one{70};
      one.set_clock([this] {return clock;});
      Table x{72};
      x.set_clock([this] {return clock;});
      for (Table * tb : {&one, &x}) {
        const Role role = tb == &x ? Role::INGRESS : Role::LOCAL;
        tb->add_edge(0, 7, kD, kT, -1, 0, 0, 0, role);
        tb->add_edge(1, 7, kD, kT, -1, 0, 0, 0, role);
        ASSERT_TRUE(tb->set_fan_in(0, 0, rank_a));
        ASSERT_TRUE(tb->set_fan_in(1, 0, 1 - rank_a));
      }
      one.register_gid(ga);
      one.register_gid(gb);
      struct Pub
      {
        uint32_t edge;
        uint64_t ordinal;
        uint32_t pub_micro;
        uint32_t arrive_micro;  // two hosts: patch 0002 defers A's second
      };
      const Pub pubs[] = {{0, 1, 0, 0}, {1, 1, 0, 0}, {0, 2, 1, 1}};
      for (const Pub & p : pubs) {
        const Gid & g = p.edge == 0 ? ga : gb;
        one.predict(g, p.ordinal, Origin::ADMITTED, {p.edge}, true, kTag);
        one.commit(g, p.ordinal, true);
        one.arrive(p.edge, one.in_flight(p.edge), kTag + kD, p.pub_micro);
      }
      const int64_t at = kTag + kD;
      Pops local;
      Pops remote;
      for (uint32_t m = 0; m < 3; ++m) {
        for (const Pub & p : pubs) {
          if (p.arrive_micro == m) {
            const XRecord rec{p.edge == 0 ? ga : gb, p.ordinal, kTag, kTag};
            x.arrive_remote(p.edge, {rec}, kTag, at, write_m ? p.pub_micro : 0);
          }
        }
        if (auto tok = one.pop_released(0, at, m)) {
          local.emplace_back(tok->edge, tok->ordinal);
        }
        if (auto tok = x.pop_released(0, at, m)) {
          remote.emplace_back(tok->edge, tok->ordinal);
        }
      }
      const Pops expect = rank_a == 0 ? Pops{{0, 1}, {0, 2}, {1, 1}} : Pops{{1, 1}, {0, 1}, {0, 2}};
      EXPECT_EQ(local, expect) << "one process: (t + d, 0) keys pop in rank, ordinal order";
      EXPECT_EQ(remote, local)
        << "two hosts popped another sequence than one process at (t + d, 0..2)";
      EXPECT_EQ(x.order_violations(0), 0u);
    }
  }
}

TEST_F(GroupFixture, MissingRecordPopsAtItsReleaseTagAcrossQueues)
{
  // The pop keys every member's carrier and terminal queue
  // by (release tag, rank, ordinal). With d = 0 and a carrier of one, A2 is
  // already missing at its arrive and waits in the terminal queue; A4 enters
  // the emptied carrier one microstep later, so A2 is due first.
  make(0, 0, 1, Role::LOCAL, 1);
  auto pop = [&](uint32_t micro) -> uint64_t {
      auto tok = t.pop_released(0, kTag, micro);
      return tok ? tok->ordinal : 0;
    };
  uint32_t member = 99;
  send(0, kTag, 0, 0);  // A1, released at (t, 1)
  ASSERT_EQ(t.on_group_sample(0, ga, 1, sample(1), &member), SampleOutcome::RETAINED);
  for (uint64_t n = 2; n <= 3; ++n) {  // A2 and A3 at (t, 1)
    t.predict(ga, n, Origin::ADMITTED, {0}, true, kTag);
    t.commit(ga, n, true);
  }
  na = 3;
  // A3's sample proves A2 lost before their arrive.
  ASSERT_EQ(t.on_group_sample(0, ga, 3, sample(3), &member), SampleOutcome::RETAINED);
  t.arrive(0, t.in_flight(0), kTag, 1);  // A2 to the terminal queue, A3 rejected (full)
  EXPECT_EQ(pop(1), 1u);
  send(0, kTag, 2, 0);  // A4 to the emptied carrier, released at (t, 3)
  EXPECT_EQ(pop(2), 2u)
    << "A2's terminal entry (t, 2) precedes A4's carrier entry (t, 3) of the same time";
  EXPECT_EQ(pop(2), 0u) << "A4 is not due before (t, 3)";
  EXPECT_EQ(pop(3), 4u);
  EXPECT_EQ(t.order_violations(0), 0u);
}

TEST_F(GroupFixture, CarrierFirstOnAnEqualKey)
{
  // Carrier first when the keys tie. Two writers on edge 0
  // give equal (release tag, rank, ordinal): gc1 is already missing at its
  // arrive and waits in the terminal queue behind the full carrier.
  make(kD, 0, 1, Role::LOCAL, 1);
  const Gid gc = gid(0xc);
  t.register_gid(gc);
  uint32_t member = 99;
  send(0, kTag, 0);  // ga1 to the carrier
  for (uint64_t n = 1; n <= 2; ++n) {
    t.predict(gc, n, Origin::ADMITTED, {0}, true, kTag);
    t.commit(gc, n, true);
  }
  ASSERT_EQ(t.on_group_sample(0, gc, 2, sample(2), &member), SampleOutcome::RETAINED);
  t.arrive(0, t.in_flight(0), kTag + kD, 1);  // gc1 to the terminal queue
  auto first = t.pop_released(0, kTag + kD);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(first->gid, ga) << "equal key (t + d, 0, rank 0, ordinal 1): the carrier pops first";
  auto second = t.pop_released(0, kTag + kD);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->gid, gc);
}

TEST_F(GroupFixture, OneWakePerGroup)
{
  make();
  EXPECT_TRUE(send(0, kTag, 0));
  EXPECT_FALSE(send(1, kTag, 0)) << "the group's wake is pending, a member's arrive adds none";
  EXPECT_EQ(drain(kTag + kD).size(), 2u);
  EXPECT_EQ(t.next_wake(0, kTag + kD), -1) << "both carriers drained, the wake is clear";
  EXPECT_TRUE(send(1, kTag + kD, 0)) << "the next arrive of any member wakes the drain again";
}

TEST_F(GroupFixture, MissingRecordKeepsItsPosition)
{
  make();
  send(0, kTag, 0);       // A1
  send(1, kTag, 0);       // B1, its sample never comes
  send(0, kTag + kD, 0);  // A2, one release later
  uint32_t member = 99;
  EXPECT_EQ(t.on_group_sample(0, ga, 1, sample(1), &member), SampleOutcome::RETAINED);
  EXPECT_EQ(t.on_group_sample(0, ga, 2, sample(2), &member), SampleOutcome::RETAINED);
  EXPECT_EQ(drain(kTag + 2 * kD), (Pops{{0, 1}, {1, 1}, {0, 2}}))
    << "a record without its sample is dispatched at its key, not after the ready ones";
}

TEST_F(GroupFixture, LocalSampleRoutesByWriterGid)
{
  make();
  send(1, kTag, 0);
  uint32_t member = 99;
  EXPECT_EQ(t.on_group_sample(0, gb, 1, sample(3), &member), SampleOutcome::RETAINED)
    << "the group's one reader took gb's sample, and gb publishes on edge 1";
  EXPECT_EQ(member, 1u);
  auto tok = t.pop_released(0, kTag + kD);
  ASSERT_TRUE(tok.has_value());
  ASSERT_TRUE(t.sample_ready(*tok));
  Sample out;
  EXPECT_EQ(t.join(*tok, milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(payload_of(out), 3);
  EXPECT_EQ(t.counts(1).samples_taken, 1u);
  EXPECT_EQ(t.counts(0).samples_taken, 0u);
}

TEST_F(GroupFixture, EarlyPoolRoutesByGid)
{
  make(kD, 0, 1, Role::INGRESS);
  clock = kTag + 1000000;
  uint32_t member = 99;
  const SampleOutcome early = t.on_group_sample(0, gb, 1, sample(7), &member);
  const uint32_t early_member = member;
  EXPECT_TRUE(t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, kTag + kD, 0));
  auto tok = t.pop_released(0, kTag + kD);
  ASSERT_TRUE(tok.has_value());
  EXPECT_EQ(tok->edge, 1u);
  ASSERT_TRUE(t.sample_ready(*tok))
    << "the pooled sample moved to edge 1 when edge 1's record named its writer";
  Sample out;
  EXPECT_EQ(t.join(*tok, milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(payload_of(out), 7);
  EXPECT_EQ(early, SampleOutcome::POOLED) << "no member knew writer gb when its sample came";
  EXPECT_EQ(early_member, 0u);
  EXPECT_EQ(t.counts(1).samples_taken, 1u) << "counted on its member once routed";
  EXPECT_EQ(t.counts(0).samples_taken, 0u);
  // Edge 1 knows gb now: gb's next sample goes there without the pool.
  EXPECT_EQ(t.on_group_sample(0, gb, 2, sample(8), &member), SampleOutcome::RETAINED);
  EXPECT_EQ(member, 1u);
  t.close_epoch();
  EXPECT_TRUE(t.reconcile().ok) << problems();
}

TEST_F(GroupFixture, PooledSampleTracedOnItsMemberWithItsTakeStamp)
{
  struct PoolExits : ros2_lf_binding::corr::Observer
  {
    struct Exit
    {
      uint32_t edge;
      Gid gid;
      uint64_t ordinal;
      SampleOutcome outcome;
      uint64_t retained_id;
      int64_t stamp;
    };
    std::vector<Exit> exits;
    void on_expectation(const Token &) override {}
    void on_terminal(uint32_t, const Gid &, uint64_t, Outcome) override {}
    void on_pool_exit(
      uint32_t edge, const Gid & g, uint64_t ordinal, SampleOutcome o, uint64_t retained_id,
      int64_t stamp) override
    {
      exits.push_back({edge, g, ordinal, o, retained_id, stamp});
    }
  } log;
  make(kD, 0, 1, Role::INGRESS);
  t.set_observer(&log);
  const int64_t taken = kTag + 1000000;
  clock = taken;
  uint32_t member = 99;
  ASSERT_EQ(t.on_group_sample(0, gb, 1, sample(7), &member), SampleOutcome::POOLED);
  EXPECT_TRUE(log.exits.empty()) << "a pooled sample is traced when it leaves the pool";
  clock = kTag + kD;  // edge 1's record names writer gb later
  EXPECT_TRUE(t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, kTag + kD, 0));
  ASSERT_EQ(log.exits.size(), 1u) << "routing the pooled sample traces it once";
  EXPECT_EQ(log.exits[0].edge, 1u) << "traced on its member edge once routed, not on the lead";
  EXPECT_EQ(log.exits[0].gid, gb);
  EXPECT_EQ(log.exits[0].ordinal, 1u);
  EXPECT_EQ(log.exits[0].outcome, SampleOutcome::RETAINED);
  EXPECT_NE(log.exits[0].retained_id, 0u) << "a RETAINED exit names its retained sample";
  EXPECT_EQ(log.exits[0].stamp, taken) << "the take stamp, not the time it was routed";
  t.set_observer(nullptr);
}

TEST_F(GroupFixture, PooledSampleIsAdoptedWhenItsRecordComesPastTheCutoff)
{
  // A recorded one-host run under CPU load (cpu16)
  // took the first sample of each radar before any record named its writer,
  // and the records came later than d + T. The samples were taken in time,
  // so the record that names the writer adopts the pooled sample and the ID
  // matches.
  make(kD, 0, 1, Role::INGRESS);
  clock = kTag + 1000000;
  uint32_t member = 99;
  ASSERT_EQ(t.on_group_sample(0, gb, 1, sample(7), &member), SampleOutcome::POOLED);
  clock = kTag + 1000000 + kD + kT + 2000000;
  EXPECT_TRUE(t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, kTag + kD, 0));
  auto tok = t.pop_released(0, kTag + kD);
  ASSERT_TRUE(tok.has_value());
  EXPECT_EQ(tok->edge, 1u);
  EXPECT_TRUE(t.sample_ready(*tok)) << "the pooled sample was shed before its record";
  Sample out;
  EXPECT_EQ(t.join(*tok, milliseconds(0), &out), Outcome::MATCHED);
  EXPECT_EQ(out.message ? payload_of(out) : -1, 7);
  t.close_epoch();
  EXPECT_EQ(t.counts(1).missing, 0u);
  EXPECT_EQ(t.counts(1).samples[SampleOutcome::LATE], 0u);
  EXPECT_EQ(t.counts(1).samples_taken, 1u) << "the sample is counted on its member";
  EXPECT_EQ(t.counts(0).samples_taken, 0u) << "nothing stays on the lead: gb was named";
  EXPECT_EQ(t.counts(0).samples[SampleOutcome::UNRESOLVED], 0u);
  EXPECT_TRUE(t.reconcile().ok) << problems();
}

TEST_F(GroupFixture, TwoPooledSamplesOfOneWriterAreBothAdopted)
{
  // The radar period equals d + T, so the second sample of a
  // writer comes before any record named it. Both wait in the pool and both
  // move to the member when the records name the writer.
  make(kD, 0, 1, Role::INGRESS);
  clock = kTag + 1000000;
  uint32_t member = 99;
  ASSERT_EQ(t.on_group_sample(0, gb, 1, sample(7), &member), SampleOutcome::POOLED);
  clock = kTag + 1000000 + kD + kT + 1000000;
  ASSERT_EQ(t.on_group_sample(0, gb, 2, sample(8), &member), SampleOutcome::POOLED)
    << "gb is still unnamed: the second sample waits too";
  const int64_t tag2 = kTag + kD + kT;
  t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, kTag + kD, 0);
  t.arrive_remote(1, {XRecord{gb, 2, tag2, tag2}}, tag2, tag2 + kD, 0);
  t.close_epoch();
  EXPECT_EQ(t.counts(1).samples[SampleOutcome::LATE], 0u)
    << "gb's first sample was shed by its second one before any record named gb";
  EXPECT_EQ(t.counts(1).samples_taken, 2u);
  EXPECT_EQ(t.counts(0).samples_taken, 0u);
  EXPECT_EQ(t.counts(0).samples[SampleOutcome::UNRESOLVED], 0u);
  EXPECT_TRUE(t.reconcile().ok) << problems();
}

TEST_F(GroupFixture, PooledSampleOfAWriterNeverNamedIsUnresolvedAtClose)
{
  // A pooled sample whose writer no member ever names stays in
  // the pool (bounded by the pool cap, never by time) and ends UNRESOLVED on
  // the lead at close.
  make(kD, 0, 1, Role::INGRESS);
  clock = kTag + 1000000;
  uint32_t member = 99;
  ASSERT_EQ(t.on_group_sample(0, gid(0xc), 1, sample(9), &member), SampleOutcome::POOLED);
  clock = kTag + 1000000 + kD + kT + 1000000;
  EXPECT_TRUE(t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, kTag + kD, 0));
  EXPECT_EQ(t.retained(), 1u) << "the pooled sample was dropped by time";
  t.close_epoch();
  EXPECT_EQ(t.counts(0).samples[SampleOutcome::UNRESOLVED], 1u) << "no member named 0xc";
  EXPECT_EQ(t.counts(0).samples_taken, 1u);
  EXPECT_EQ(t.counts(1).samples_taken, 0u);
  EXPECT_TRUE(t.reconcile().ok) << problems();
}

TEST_F(GroupFixture, UnclaimedPooledSampleIsUnresolvedAtClose)
{
  make(kD, 0, 1, Role::INGRESS);
  uint32_t member = 99;
  EXPECT_EQ(t.on_group_sample(0, gid(0xc), 1, sample(9), &member), SampleOutcome::POOLED);
  EXPECT_EQ(t.retained(), 1u);
  t.close_epoch();
  EXPECT_EQ(t.retained(), 0u);
  EXPECT_EQ(t.counts(0).samples[SampleOutcome::UNRESOLVED], 1u)
    << "no member ever named writer 0xc, as for an early sample of one edge";
  EXPECT_TRUE(t.reconcile().ok) << problems();
}

TEST_F(GroupFixture, EarlySampleReconcilesOnItsMember)
{
  // The table resolves a sample's member under its lock and
  // counts it there. Only a sample no member resolves stays on the lead, as
  // UNRESOLVED; per edge the taken samples equal the classified ones.
  make(kD, 0, 1, Role::INGRESS);
  clock = kTag + 1000000;
  uint32_t member = 99;
  ASSERT_EQ(t.on_group_sample(0, gb, 1, sample(7), &member), SampleOutcome::POOLED);
  EXPECT_EQ(t.on_group_sample(0, gb, 1, sample(7), &member), SampleOutcome::UNRESOLVED)
    << "a second take of a parked (gid, ordinal) resolves no member either";
  ASSERT_EQ(t.on_group_sample(0, gid(0xc), 1, sample(9), &member), SampleOutcome::POOLED);
  EXPECT_TRUE(t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, kTag + kD, 0));
  auto tok = t.pop_released(0, kTag + kD);
  ASSERT_TRUE(tok.has_value());
  Sample out;
  EXPECT_EQ(t.join(*tok, milliseconds(0), &out), Outcome::MATCHED);
  t.close_epoch();
  for (uint32_t e : {0u, 1u}) {
    const ros2_lf_binding::corr::EdgeCounts c = t.counts(e);
    uint64_t classified = 0;
    for (const auto & kv : c.samples) {
      classified += kv.second;
    }
    EXPECT_EQ(c.samples_taken, classified) << "edge " << e;
  }
  EXPECT_EQ(t.counts(1).samples_taken, 1u) << "gb's early sample is counted on its member";
  for (const auto & kv : t.counts(0).samples) {
    if (kv.second != 0) {
      EXPECT_EQ(kv.first, SampleOutcome::UNRESOLVED)
        << "only UNRESOLVED stays on the lead, found " <<
        ros2_lf_binding::corr::sample_outcome_name(kv.first);
    }
  }
  EXPECT_EQ(t.counts(0).samples_taken, 2u) << "the second take and writer 0xc";
  EXPECT_TRUE(t.reconcile().ok) << problems();
}

TEST_F(GroupFixture, UnownedWriterIsUnresolvedOnTheLead)
{
  // A writer the table knows on another edge and on no
  // member is not classified on the lead (UNSUPPORTED there): no member
  // resolves it.
  make();
  t.add_edge(2, 8, kD, kT);  // a lone edge into another subscriber
  const Gid gc = gid(0xc);
  t.register_gid(gc);
  t.predict(gc, 1, Origin::ADMITTED, {2}, true, kTag);
  t.commit(gc, 1, true);
  uint32_t member = 99;
  EXPECT_EQ(t.on_group_sample(0, gc, 1, sample(5), &member), SampleOutcome::UNRESOLVED)
    << "no member of group 0 publishes as writer 0xc";
  EXPECT_EQ(member, 0u);
  EXPECT_EQ(t.counts(0).samples_taken, 1u);
  EXPECT_EQ(t.counts(2).samples_taken, 0u);
}

TEST_F(GroupFixture, DropHookNamesTheResolvedMember)
{
  // The F3 hook `<member>:<ordinal>` runs after the table
  // resolved the member; the lead's reader took gb's sample for edge 1.
  make();
  send(0, kTag, 0);
  send(1, kTag, 0);
  t.set_drop_sample_for_test(1, 1);
  uint32_t member = 99;
  bool dropped = false;
  t.on_group_sample(0, ga, 1, sample(1), &member, nullptr, nullptr, std::nullopt, &dropped);
  EXPECT_FALSE(dropped) << "ordinal 1 of member 0 is not the hook's";
  t.on_group_sample(0, gb, 1, sample(2), &member, nullptr, nullptr, std::nullopt, &dropped);
  EXPECT_TRUE(dropped) << "1:1 names gb's sample on member 1, taken by the lead's reader";
  EXPECT_EQ(member, 1u);
  EXPECT_EQ(t.counts(1).samples_taken, 0u) << "a dropped sample never reached the table";
}

TEST_F(GroupFixture, DropHookRunsAtAdoption)
{
  // A pooled sample meets the hook when its member adopts it.
  make(kD, 0, 1, Role::INGRESS);
  t.set_drop_sample_for_test(1, 1);
  clock = kTag + 1000000;
  uint32_t member = 99;
  bool dropped = false;
  ASSERT_EQ(
    t.on_group_sample(0, gb, 1, sample(7), &member, nullptr, nullptr, std::nullopt, &dropped),
    SampleOutcome::POOLED);
  EXPECT_FALSE(dropped) << "no member knows gb yet: the sample waits in the pool";
  EXPECT_TRUE(t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, kTag + kD, 0));
  EXPECT_EQ(t.retained(), 0u) << "edge 1 adopted gb's sample, and the hook 1:1 dropped it";
  EXPECT_EQ(t.counts(1).samples_taken, 0u);
  auto tok = t.pop_released(0, kTag + kD);
  ASSERT_TRUE(tok.has_value());
  EXPECT_FALSE(t.sample_ready(*tok));
}

TEST_F(GroupFixture, FullTableLeavesAnUnknownWriterUnresolvedOnTheLead)
{
  // With the process's retained samples at their bound and
  // nothing in the group's early pool to make room, a sample of a writer no
  // member knows is UNRESOLVED on the lead, not an OVERFLOW there.
  t.set_clock([this] {return clock;});
  t.add_edge(0, 7, kD, kT, -1, 0, 1, 0, Role::INGRESS);
  t.add_edge(1, 7, kD, kT, -1, 0, 1, 0, Role::INGRESS);
  t.add_edge(2, 8, kD, -1, -1, 0, 254, 0);  // 254 + 1 + 1 = the 256 process bound
  ASSERT_TRUE(t.set_fan_in(0, 0, 0));
  ASSERT_TRUE(t.set_fan_in(1, 0, 1));
  const Gid gc = gid(0xc);
  for (const Gid & g : {ga, gb, gc}) {
    t.register_gid(g);
  }
  for (uint64_t k = 1; k <= 254; ++k) {
    t.predict(gc, k, Origin::ADMITTED, {2}, true, kTag);
    t.commit(gc, k, true);
    ASSERT_EQ(t.on_sample(2, gc, k, sample(1)), SampleOutcome::RETAINED) << "sample " << k;
  }
  uint32_t member = 99;
  t.arrive_remote(0, {XRecord{ga, 1, kTag, kTag}}, kTag, kTag + kD, 0);  // true: a drain wake
  t.arrive_remote(1, {XRecord{gb, 1, kTag, kTag}}, kTag, kTag + kD, 0);
  ASSERT_EQ(t.on_group_sample(0, ga, 1, sample(2), &member), SampleOutcome::RETAINED);
  ASSERT_EQ(t.on_group_sample(0, gb, 1, sample(3), &member), SampleOutcome::RETAINED);
  ASSERT_EQ(t.retained(), 256u);
  EXPECT_EQ(t.on_group_sample(0, gid(0xd), 1, sample(4), &member), SampleOutcome::UNRESOLVED)
    << "the table is full of other samples and the pool holds no victim";
  EXPECT_EQ(member, 0u);
  EXPECT_EQ(t.counts(0).samples[SampleOutcome::OVERFLOW], 0u)
    << "only UNRESOLVED stays on the lead";
  EXPECT_EQ(t.counts(0).samples[SampleOutcome::UNRESOLVED], 1u);
}

TEST_F(GroupFixture, OrderViolationCounted)
{
  make();
  send(0, kTag + kD, 0);  // A1, released at kTag + 2 kD
  EXPECT_EQ(drain(kTag + 2 * kD), (Pops{{0, 1}}));
  // A premise breach: B's record of an earlier release arrives after A's pop.
  // The drain still delivers it, and counts the key that went back.
  EXPECT_TRUE(send(1, kTag, 0));
  EXPECT_EQ(drain(kTag + 2 * kD), (Pops{{1, 1}}));
  EXPECT_EQ(t.order_violations(0), 1u);
  t.close_epoch();
  EXPECT_NE(problems().find("order_violations group 0: 1"), std::string::npos) << problems();
}

TEST(GroupRoles, GroupRejectsMixedRoles)
{
  Table t{61};
  t.add_edge(0, 7, 5000000, -1, -1, 0, 0, 0, Role::LOCAL);
  t.add_edge(1, 7, 5000000, -1, -1, 0, 0, 0, Role::INGRESS);
  std::string why;
  EXPECT_TRUE(t.set_fan_in(0, 0, 0, &why)) << why;
  EXPECT_FALSE(t.set_fan_in(1, 0, 1, &why)) << "a group is all local or all ingress (P5)";
  EXPECT_NE(why.find("edge 1"), std::string::npos) << why;
  EXPECT_NE(why.find("edge 0"), std::string::npos) << why;
  EXPECT_EQ(t.group_members(0), (std::vector<uint32_t>{0}));
}

// --- Fast-mode federate, early sample -------------------------------------------

TEST(CorrFast, EarlySampleSurvivesAPhysicallyLateRecordInFastMode)
{
  // R2 brake_fusion, two federates on one host, `-f true` (WU runs T023350Z,
  // T023355Z, T023441Z). Fast mode skips the one-second start wait, so the
  // controller runs tag 0 and publishes /brake_cmd ordinal 1 about 27 ms of
  // physical time before the simulator's federate executes tag 0; the
  // simulator's ingress thread (alive since load) takes the sample in. The
  // record arrives at the drain tag start + 5 ms, which the simulator reaches
  // at once in fast mode: more than d + T = 21 ms of physical time after the
  // intake. The table judged the gap on the physical clock
  // (shed_early_locked), released the sample LATE, and the join then waited
  // for the cutoff start + 21 ms and ended TIMED_OUT (late:1, missing:1).
  // In fast mode the table must judge on the receiver's logical tag: the
  // record is at start + 5 ms, before the cutoff, and the sample was in the
  // table before the record.
  constexpr int64_t kStart = 1793241232677377065;  // simulator.jsonl "start"
  constexpr int64_t kDelay = 5000000;              // d_e
  constexpr int64_t kTimeout = 16000000;           // T_e
  constexpr int64_t kCutoff = kStart + kDelay + kTimeout;
  int64_t clock = 0;  // the receiver's tag before its start tag
  const Gid g = gid(1);
  Table x{56u};
  x.set_fast([] {return true;});
  x.set_clock([&clock] {return clock;});
  x.add_edge(
    0, 7, kDelay, kTimeout, 32000000, 2, 165, 0, ros2_lf_binding::corr::Role::INGRESS);
  ASSERT_EQ(x.on_sample(0, g, 1, sample(9)), SampleOutcome::RETAINED);
  clock = kStart + kDelay;  // the simulator drains /brake_cmd at start + 5 ms
  // The publisher's physical commit: one second (DELAY_START) and the 27 ms
  // startup skew before the receiver's start tag.
  std::vector<ros2_lf_binding::corr::XRecord> rec{{g, 1, kStart - 1027000000, kStart}};
  ASSERT_TRUE(x.arrive_remote(0, rec, kStart, clock, 0));
  const auto late = [&x] {
      const auto c = x.counts(0);
      const auto it = c.samples.find(SampleOutcome::LATE);
      return it == c.samples.end() ? 0u : it->second;
    };
  EXPECT_EQ(late(), 0u)
    << "fast mode: the early /brake_cmd sample was shed LATE when its record arrived, "
    "because the record came more than d + T = 21 ms later on the physical clock, "
    "although the receiver's logical tag start + 5 ms is before the cutoff start + 21 ms";
  auto tok = x.pop_released(0, clock);
  ASSERT_TRUE(tok.has_value());
  Sample out;
  const Outcome j = x.join(*tok, milliseconds(0), &out);
  EXPECT_EQ(j, Outcome::MATCHED)
    << "fast mode: the join ended " << outcome_msg(Outcome::MATCHED, j)
    << " at the cutoff start + 21 ms although the sample was in the table before its record";
  EXPECT_EQ(out.message ? payload_of(out) : -1, 9);
  EXPECT_EQ(x.counts(0).missing, 0u) << "the sample was not consumed: a missing outcome";
  EXPECT_LT(clock, kCutoff);
  x.close_epoch();
  auto r = x.reconcile();
  EXPECT_TRUE(r.ok) << (r.problems.empty() ? "" : r.problems.front());
}

// A same-tag edge releases its d = 0 record at the publication tag
// (t, m); a plain d = 0 edge keeps (t, m + 1).
TEST(CorrSameTag, ZeroDelayRecordReleasesAtItsPublicationTag)
{
  Table t{61};
  t.add_edge(0, 7, 0);  // same-tag
  t.add_edge(1, 8, 0);  // plain d = 0
  ASSERT_TRUE(t.set_same_tag(0));
  EXPECT_TRUE(t.same_tag(0));
  EXPECT_FALSE(t.same_tag(1));
  EXPECT_EQ(t.release_microstep(0, 3), 3u) << "same-tag key must be the publication microstep";
  EXPECT_EQ(t.release_microstep(1, 3), 4u) << "plain d = 0 key stays (t, m + 1)";
  const Gid g = gid(1);
  t.register_gid(g);
  t.predict(g, 1, Origin::ADMITTED, {0, 1});
  t.commit(g, 1, true);
  ASSERT_TRUE(t.arrive(0, 1, 1000, 3));
  ASSERT_TRUE(t.arrive(1, 1, 1000, 3));
  EXPECT_TRUE(t.pop_released(0, 1000, 3).has_value()) <<
    "same-tag record not due at its publication tag (1000, 3), it waits for (1000, 4)";
  EXPECT_FALSE(t.pop_released(1, 1000, 3).has_value()) << "plain d = 0 record due at (t, m)";
  EXPECT_TRUE(t.pop_released(1, 1000, 4).has_value());
}

TEST(CorrSameTag, RefusedOnSelfDelayedDeferredAndRemoteEdges)
{
  Table t{62};
  t.add_edge(0, 7, 0);
  t.add_edge(1, 8, 1000000);  // d > 0
  t.add_edge(2, 9, 0, 100000000);
  t.add_edge(3, 10, 0, -1, -1, 0, 0, 0, ros2_lf_binding::corr::Role::INGRESS);
  t.add_edge(4, 11, 0, -1, -1, 0, 0, 0, ros2_lf_binding::corr::Role::EGRESS);
  t.set_self_local(0);
  ASSERT_TRUE(t.set_deferred(2));
  for (uint32_t e = 0; e < 5; ++e) {
    EXPECT_FALSE(t.set_same_tag(e)) << "edge " << e << " accepted same-tag";
    EXPECT_FALSE(t.same_tag(e)) << "edge " << e;
  }
  EXPECT_FALSE(t.set_same_tag(9)) << "no such edge";
}

// A centralized d = 0 ingress runs over a plain
// zero-delay federated connection, so its records release at the publication
// tag (t, m); an `after 0` ingress keeps (t, m + 1).
TEST(CorrZeroLink, ZeroDelayIngressReleasesAtThePublicationTag)
{
  using ros2_lf_binding::corr::Role;
  Table t{63};
  t.add_edge(0, 7, 0, -1, -1, 0, 0, 0, Role::INGRESS);  // zero-delay link
  t.add_edge(1, 8, 0, -1, -1, 0, 0, 0, Role::INGRESS);  // `after 0` link
  ASSERT_TRUE(t.set_zero_link(0));
  EXPECT_TRUE(t.zero_link(0));
  EXPECT_FALSE(t.zero_link(1));
  EXPECT_EQ(t.release_microstep(0, 3), 3u) << "zero-link key must be the publication microstep";
  EXPECT_EQ(t.release_microstep(1, 3), 4u) << "an `after 0` key stays (t, m + 1)";
}

// A zero link is cross-federate and d = 0. The egress side takes it
// too: its stop accounting needs the landing tag (t, m).
TEST(CorrZeroLink, RefusedOnLocalAndDelayedEdges)
{
  using ros2_lf_binding::corr::Role;
  Table t{64};
  t.add_edge(0, 7, 0);  // local
  t.add_edge(1, 9, 1000000, -1, -1, 0, 0, 0, Role::INGRESS);  // d > 0
  t.add_edge(2, 8, 1000000, -1, -1, 0, 0, 0, Role::EGRESS);  // d > 0
  for (uint32_t e = 0; e < 3; ++e) {
    EXPECT_FALSE(t.set_zero_link(e)) << "edge " << e << " accepted a zero link";
    EXPECT_FALSE(t.zero_link(e)) << "edge " << e;
  }
  EXPECT_FALSE(t.set_zero_link(9)) << "no such edge";
  t.add_edge(3, 8, 0, -1, -1, 0, 0, 0, Role::EGRESS);
  EXPECT_TRUE(t.set_zero_link(3)) << "a d = 0 egress edge refused its zero link";
  EXPECT_TRUE(t.zero_link(3));
}

// ── Batch A2: history and listing limits ─────────────────
