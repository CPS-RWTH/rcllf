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

/// @file correspondence_join.cpp
/// @brief Publication correspondence state machine (D3-D7): join, sample
///        arrival, fan-in groups, epoch close and reconcile.

#include "correspondence.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "rcutils/logging.h"

#include "console_log.hpp"
#include "correspondence_internal.hpp"

namespace ros2_lf_binding
{
namespace corr
{

Outcome Table::join(
  const Token & token, std::chrono::milliseconds bound, Sample * out, uint64_t * retained_id)
{
  std::unique_lock<std::mutex> lk(mu_);
  if (token.epoch != epoch_ || token.edge >= edges_.size() ||
    token.instance != edges_[token.edge].instance ||
    token.generation != edges_[token.edge].generation)
  {
    ++rejected_tokens_;
    return Outcome::REJECTED;
  }
  ExpKey key{token.edge, token.gid, token.ordinal};
  auto it = exps_.find(key);
  if (it == exps_.end() || !it->second.token) {
    ++edges_[token.edge].counts.orphan_dispatches;
    return Outcome::REJECTED;
  }
  if (it->second.dispatched) {
    ++duplicate_tokens_;
    return Outcome::DUPLICATE;
  }
  it->second.dispatched = true;
  if (is_terminal(it->second.outcome)) {  // LOST or an early OVERFLOW
    note_missing_locked(key, it->second.outcome);
    return it->second.outcome;
  }
  auto ready = [&]() {
      auto x = exps_.find(key);
      return x == exps_.end() || x->second.has_sample || is_terminal(x->second.outcome) ||
             closed_;
    };
  const int64_t cutoff = it->second.cutoff;
  const bool deferred = edges_[token.edge].deferred;
  bool stop_hit = false;
  if (edges_[token.edge].local_now) {
    // Decided when the publish returned (settle_local), never a wait.
    // A sample neither retained nor settled here broke the premise as well.
    if (!ready()) {
      lose_local_locked(key, it->second, false);
      note_missing_locked(key, Outcome::LOST);
      return Outcome::LOST;
    }
  } else if (deferred) {
    // A deferred join never waits for its sample. LF runs it at the
    // cutoff tag and it decides from the table as it stands: a sample taken
    // in before the cutoff matches, also when the worker runs it late, and an
    // absent one times out. The expectation is then terminal, so a sample
    // that comes after the join is LATE, also should the join have run before
    // the cutoff on the table clock.
  } else if (!ready()) {
    const int64_t now = clock_();
    int64_t until = 0;
    if (cutoff != kNoCutoff) {
      // wait until the cutoff, never past it.
      // `now` is physical time in a real-time run (corr_rt::table_clock,
      // corr_runtime.cpp), so a join behind its tag by more than d + T
      // gives up here and reports the sample missing. In
      // the final brake_fusion configs (T 1000 ms, /radar/track 2000 ms) no
      // admitted edge comes near that in a no-loss run. The largest
      // physical lag of a matched sample was 11.2 ms idle and 55.4 ms under
      // stress-ng --cpu 4, one host and two hosts, on two x86 workstations
      // (final-design verification). On the Orins under the same load the
      // two-host layout fell behind its tags without bound (a profiling run): its
      // takes end here as NOT_READY and are reported, a capacity limit.
      // Only an ABSENT sample ends here. A sample taken before
      // its cutoff is ready whenever the join runs, and one not taken by now
      // can only be stamped after the cutoff, so it is lost either way.
      if (now > cutoff) {
        terminate_locked(key, it->second, Outcome::NOT_READY);
        note_missing_locked(key, Outcome::NOT_READY);
        return Outcome::NOT_READY;
      }
      until = cutoff + 1;
    } else {
      if (bound.count() <= 0) {
        // A join that does not wait gives the sample up for good (said
        // and counted like every other give-up).
        terminate_locked(key, it->second, Outcome::NOT_READY);
        note_missing_locked(key, Outcome::NOT_READY);
        return Outcome::NOT_READY;
      }
      until = now + std::chrono::duration_cast<std::chrono::nanoseconds>(bound).count();
    }
    // A stop request, also one made during the wait, bounds the wait
    // at the stop deadline. The join then ends pending at stop, not missing.
    joining_.insert(key);
    stop_hit = wait_until_locked(lk, until, ready);
    joining_.erase(key);
  }
  it = exps_.find(key);
  if (it == exps_.end()) {
    return Outcome::EPOCH_CLOSE;
  }
  Exp & x = it->second;
  // the stamp decides, not the moment of the join. A sample stamped
  // after the cutoff is never handed out (terminate_locked releases it),
  // unless a local self edge retained it as present.
  if (x.has_sample && (!late_for(edges_[key.edge], x.stamp, x.cutoff) || x.present)) {
    if (retained_id != nullptr) {
      *retained_id = x.retained_id;
    }
    *out = std::move(x.sample);
    x.sample = Sample{};
    x.has_sample = false;
    --edges_[key.edge].retained;
    --retained_total_;
    ++matched_samples_;
    terminate_locked(key, x, Outcome::MATCHED);
    return Outcome::MATCHED;
  }
  if (is_terminal(x.outcome)) {
    note_missing_locked(key, x.outcome);
    return x.outcome;
  }
  if (!closed_ && stop_hit) {
    // Below the stop tag, the sample still in flight at the stop
    // deadline. The program ended, not the cutoff: pending at stop, not missing.
    terminate_locked(key, x, Outcome::EPOCH_CLOSE);
    pending_at_stop_locked(key);
    return Outcome::EPOCH_CLOSE;
  }
  terminate_locked(key, x, closed_ ? Outcome::EPOCH_CLOSE : Outcome::TIMED_OUT);
  note_missing_locked(key, x.outcome);
  return x.outcome;
}

bool Table::wait_until_locked(
  std::unique_lock<std::mutex> & lk, int64_t until, const std::function<bool()> & ready)
{
  // One timed wait per deadline; a wait that times out ends the join on
  // that deadline even if the table clock (a test clock) did not advance.
  ++join_waits_;  // read by join_waits(): the join took the wait path
  for (;; ) {
    if (ready()) {
      return false;
    }
    const int64_t stop = stop_deadline_;
    const int64_t wake = std::min(until, stop);
    const int64_t now = clock_();
    if (now >= wake) {
      return stop < until;
    }
    const bool woke = cv_.wait_for(
      lk, std::chrono::nanoseconds(wake - now),
      [&]() {return ready() || stop_deadline_ != stop;});
    if (!woke) {
      return stop < until;  // timed out on the earlier of the two deadlines
    }
  }
}

void Table::pending_at_stop_locked(const ExpKey & key)
{
  Edge & e = edges_[key.edge];
  ++e.counts.pending_at_stop;
  if (e.pending.size() < kMissingListed) {
    e.pending.emplace_back(gid_hex(key.gid), key.ordinal);
  }
  Edge::Seen & s = e.seen[key.gid];
  s.wanted = std::max(s.wanted, key.ordinal);
}

std::vector<Table::PendingJoin> Table::note_stop_requested(int64_t bound_ns)
{
  std::lock_guard<std::mutex> lk(mu_);
  if (stop_deadline_ == kNoCutoff) {
    stop_deadline_ = clock_() + bound_ns;
  }
  std::vector<PendingJoin> out;
  for (const auto & k : joining_) {
    auto it = exps_.find(k);
    out.push_back(
      PendingJoin{k.edge, gid_hex(k.gid), k.ordinal,
        it != exps_.end() ? it->second.pub_tag : -1});
  }
  cv_.notify_all();
  return out;
}

size_t Table::drain_in_flight(int64_t bound_ns)
{
  std::unique_lock<std::mutex> lk(mu_);
  auto owed = [this]() {
      size_t n = 0;
      for (const auto & e : edges_) {
        for (const auto & s : e.seen) {
          n += s.second.wanted > s.second.sample ? 1 : 0;
        }
      }
      return n;
    };
  if (!closed_ && owed() > 0) {
    // One timed wait: on_sample and close_epoch notify; a timeout ends it.
    cv_.wait_for(
      lk, std::chrono::nanoseconds(bound_ns), [&]() {return closed_ || owed() == 0;});
  }
  return owed();
}

int64_t Table::cutoff(const Token & token) const
{
  std::lock_guard<std::mutex> lk(mu_);
  auto it = exps_.find(ExpKey{token.edge, token.gid, token.ordinal});
  return it == exps_.end() ? kNoCutoff : it->second.cutoff;
}

void Table::note_lag(uint32_t edge, int64_t tag_ns, int64_t lag_ns, const char * point)
{
  std::lock_guard<std::mutex> lk(mu_);
  if (edge >= edges_.size()) {
    return;
  }
  Edge & e = edges_[edge];
  if (lag_ns <= lag_limit_locked(e)) {
    return;
  }
  ++e.lag_exceeded;
  if (lag_ns > e.lag_worst_ns) {
    e.lag_worst_ns = lag_ns;
    e.lag_worst_tag = tag_ns;
    e.lag_worst_point = point;
  }
}

int64_t Table::max_lag_ns(uint32_t edge) const
{
  std::lock_guard<std::mutex> lk(mu_);
  return edge < edges_.size() ? lag_limit_locked(edges_[edge]) : kNoCutoff;
}

void Table::mark(const Token & token, Outcome outcome)
{
  std::lock_guard<std::mutex> lk(mu_);
  ExpKey key{token.edge, token.gid, token.ordinal};
  auto it = exps_.find(key);
  if (it != exps_.end()) {
    it->second.dispatched = true;
    terminate_locked(key, it->second, outcome);
  }
}

void Table::terminate_tardy(uint32_t edge, const std::vector<XRecord> & records)
{
  std::lock_guard<std::mutex> lk(mu_);
  for (const XRecord & r : records) {
    auto it = exps_.find(ExpKey{edge, r.gid, r.ordinal});
    if (it != exps_.end() && it->second.token) {
      it->second.tardy = true;
      terminate_locked(it->first, it->second, Outcome::LOST);
    }
  }
}

bool Table::is_tardy(const Token & token) const
{
  std::lock_guard<std::mutex> lk(mu_);
  auto it = exps_.find(ExpKey{token.edge, token.gid, token.ordinal});
  return it != exps_.end() && it->second.tardy;
}

int64_t Table::pub_tag(const Token & token) const
{
  std::lock_guard<std::mutex> lk(mu_);
  auto it = exps_.find(ExpKey{token.edge, token.gid, token.ordinal});
  return it == exps_.end() ? -1 : it->second.pub_tag;
}

void Table::note_reader_refused(
  uint32_t edge, const std::string & code, const std::string & detail)
{
  std::lock_guard<std::mutex> lk(mu_);
  if (edge < edges_.size()) {
    edges_[edge].reader_refused.push_back(code + ": " + detail);
  }
}

void Table::set_sub_rebind(uint32_t edge)
{
  std::lock_guard<std::mutex> lk(mu_);
  if (edge < edges_.size()) {
    edges_[edge].sub_rebind = true;
    // A pending reader's samples wait in DDS until it
    // is admitted, so a publish-time take is impossible. The edge keeps its
    // cutoff path.
    edges_[edge].local_now = false;
  }
}

void Table::note_reader_generation(uint32_t edge, uint32_t generation, int64_t created_tag)
{
  std::lock_guard<std::mutex> lk(mu_);
  if (edge < edges_.size()) {
    edges_[edge].reader_generation = generation;
    edges_[edge].reader_created = created_tag;
  }
}

void Table::note_reader_created(uint32_t edge, int64_t created_tag)
{
  std::lock_guard<std::mutex> lk(mu_);
  if (edge < edges_.size()) {
    auto & c = edges_[edge].reader_creations;
    c.insert(std::upper_bound(c.begin(), c.end(), created_tag), created_tag);
  }
}

std::optional<Outcome> Table::rebind_settle(const Token & token, bool bound)
{
  std::lock_guard<std::mutex> lk(mu_);
  if (token.edge >= edges_.size() || !edges_[token.edge].sub_rebind) {
    return std::nullopt;
  }
  const Edge & e = edges_[token.edge];
  const ExpKey key{token.edge, token.gid, token.ordinal};
  auto it = exps_.find(key);
  if (it == exps_.end()) {
    return std::nullopt;
  }
  Outcome o;
  if (!e.reader_refused.empty()) {
    o = Outcome::UNBOUND;  // the edge stopped, reconcile reports why
  } else if (!bound) {
    o = e.reader_generation >= 1 ? Outcome::READER_REPLACED : Outcome::UNBOUND;
  } else if (it->second.pub_tag != -1 && it->second.pub_tag <= e.reader_created) {
    // A lifecycle change at tag T takes effect after T, so a record of
    // tag <= the creation tag was published before this reader existed.
    o = e.reader_generation > 1 ? Outcome::READER_REPLACED : Outcome::UNBOUND;
  } else {
    return std::nullopt;
  }
  it->second.dispatched = true;
  terminate_locked(key, it->second, o);
  return it->second.outcome;
}

SampleOutcome Table::on_sample(
  uint32_t edge, const Gid & gid, uint64_t ordinal, Sample sample, uint64_t * retained_id,
  int64_t * stamp_ns, std::optional<int64_t> reader_created)
{
  std::lock_guard<std::mutex> lk(mu_);
  // stamped under the table lock, so the intake decision below and
  // a join deciding at the cutoff see one order.
  const int64_t stamp = clock_();
  if (stamp_ns != nullptr) {
    *stamp_ns = stamp;
  }
  const SampleOutcome o =
    on_sample_locked(edge, gid, ordinal, sample, stamp, retained_id, reader_created);
  cv_.notify_all();  // the drain at stop waits for a late sample too
  return o;
}

SampleOutcome Table::on_sample_locked(
  uint32_t edge, const Gid & gid, uint64_t ordinal, Sample & sample, int64_t stamp,
  uint64_t * retained_id, std::optional<int64_t> reader_created)
{
  if (edge >= edges_.size()) {
    return SampleOutcome::UNRESOLVED;
  }
  Edge & e = edges_[edge];
  ++e.counts.samples_taken;
  {
    // Whatever the sample's outcome, its writer has delivered this far.
    Edge::Seen & s = e.seen[gid];
    s.sample = std::max(s.sample, ordinal);
  }
  if (!e.sub_rebind) {
    reader_created.reset();
  }
  if (reader_created) {
    // The record belongs to the reader created last before its publish
    // tag. A reader created after this one and before that tag replaced this
    // one, whichever reader the table has bound yet, so the take order of the
    // two readers never decides the record. Before commit() made the
    // expectation the prediction has the tag; an ingress edge's early sample
    // has none yet and is judged when its record comes (drop_stale_locked).
    const ExpKey key{edge, gid, ordinal};
    auto x = exps_.find(key);
    int64_t pub_tag = x != exps_.end() ? x->second.pub_tag : -1;
    if (pub_tag == -1 && e.role != Role::INGRESS) {
      auto wi = writers_.find(gid);
      if (wi != writers_.end()) {
        auto pi = wi->second.pubs.find(ordinal);
        pub_tag = pi != wi->second.pubs.end() ? pi->second.tag : -1;
      }
    }
    if (stale_locked(e, reader_created, pub_tag)) {
      if (x == exps_.end() || !is_terminal(x->second.outcome)) {
        e.stale_taken.insert(key);
      }
      ++e.counts.samples[SampleOutcome::STALE_READER];
      return SampleOutcome::STALE_READER;
    }
  }
  if (e.role == Role::INGRESS) {
    SampleOutcome o = on_ingress_sample_locked(
      edge, gid, ordinal, sample, stamp, retained_id, reader_created);
    ++e.counts.samples[o];
    if (o == SampleOutcome::EPOCH_CLOSE) {
      note_epoch_close_locked(edge, gid, ordinal);
    }
    return o;
  }
  auto classify = [&]() -> SampleOutcome {
      if (closed_) {
        return SampleOutcome::EPOCH_CLOSE;
      }
      auto wi = writers_.find(gid);
      if (wi == writers_.end()) {
        return SampleOutcome::UNRESOLVED;
      }
      Writer & w = wi->second;
      if (ordinal > w.assigned || w.failed.count(ordinal) != 0) {
        ++identity_faults_;
        return SampleOutcome::REJECTED_IDENTITY;
      }
      if (ordinal <= w.floor) {
        return SampleOutcome::LATE;
      }
      auto pi = w.pubs.find(ordinal);
      if (pi == w.pubs.end()) {
        return SampleOutcome::LATE;
      }
      const Pub & p = pi->second;
      if (std::find(p.edges.begin(), p.edges.end(), edge) == p.edges.end()) {
        return SampleOutcome::UNSUPPORTED;
      }
      ExpKey key{edge, gid, ordinal};
      auto xi = exps_.find(key);
      if (xi == exps_.end() && p.state == PubState::ACCEPTED) {
        return SampleOutcome::LATE;  // committed, then tombstoned
      }
      if (xi != exps_.end()) {
        if (xi->second.outcome == Outcome::MATCHED || xi->second.has_sample) {
          return SampleOutcome::DUPLICATE;
        }
        if (is_terminal(xi->second.outcome)) {
          // Ended by the stop tag, not by a cutoff or a dispatch
          return xi->second.stop_closed ? SampleOutcome::EPOCH_CLOSE : SampleOutcome::LATE;
        }
      }
      // past the cutoff the sample is late. The expectation stays open
      // (or is created open by commit) and its dispatch delivers it missing.
      // Not on a local self edge. Its publication was predicted before
      // the write, so before this take, and the sample is here: the cutoff
      // bounds a wait for an absent sample, and this one needs no wait.
      const int64_t cut = cutoff_of(p, edge);
      const bool late = late_for(e, stamp, cut);  // strict on a deferred edge
      const bool present = late && (e.self_local || e.local_now);
      if (late && !present) {
        return SampleOutcome::LATE;
      }
      if (e.retained >= e.retain_cap || retained_total_ >= retain_total_cap_) {
        exps_[key].cutoff = cut;
        terminate_locked(key, exps_[key], Outcome::OVERFLOW);
        return SampleOutcome::OVERFLOW;
      }
      Exp & x = exps_[key];
      x.cutoff = cut;
      x.stamp = stamp;
      x.present = present;
      x.has_sample = true;
      x.reader_created = reader_created;
      x.retained_id = ++next_retained_id_;
      if (retained_id != nullptr) {
        *retained_id = x.retained_id;
      }
      x.sample = std::move(sample);
      ++e.retained;
      ++retained_total_;
      loss_gap_locked(edge, gid, ordinal);
      cv_.notify_all();
      return SampleOutcome::RETAINED;
    };
  SampleOutcome o = classify();
  ++e.counts.samples[o];
  if (o == SampleOutcome::EPOCH_CLOSE) {
    note_epoch_close_locked(edge, gid, ordinal);
  }
  return o;
}

SampleOutcome Table::on_ingress_sample_locked(
  uint32_t edge, const Gid & gid, uint64_t ordinal, Sample & sample, int64_t stamp,
  uint64_t * retained_id, std::optional<int64_t> reader_created)
{
  Edge & e = edges_[edge];
  if (closed_) {
    return SampleOutcome::EPOCH_CLOSE;
  }
  ExpKey key{edge, gid, ordinal};
  auto retain = [&](Exp & x) {
      x.stamp = stamp;
      x.has_sample = true;
      x.reader_created = reader_created;
      x.retained_id = ++next_retained_id_;
      if (retained_id != nullptr) {
        *retained_id = x.retained_id;
      }
      x.sample = std::move(sample);
      ++e.retained;
      ++retained_total_;
    };
  auto full = [&]() {
      return e.retained >= e.retain_cap || retained_total_ >= retain_total_cap_;
    };
  // R1-4: the expectation and the tombstones decide before the early path.
  auto xi = exps_.find(key);
  if (xi != exps_.end()) {
    Exp & x = xi->second;
    if (!x.token || x.outcome == Outcome::MATCHED || x.has_sample) {
      return SampleOutcome::DUPLICATE;
    }
    if (is_terminal(x.outcome)) {
      return x.stop_closed ? SampleOutcome::EPOCH_CLOSE : SampleOutcome::LATE;  // stop drain
    }
    if (late_for(e, stamp, x.cutoff)) {
      return SampleOutcome::LATE;  // the open expectation ends missing at its join
    }
    if (full()) {
      terminate_locked(key, x, Outcome::OVERFLOW);
      return SampleOutcome::OVERFLOW;
    }
    retain(x);
    loss_gap_locked(edge, gid, ordinal);
    cv_.notify_all();
    return SampleOutcome::RETAINED;
  }
  auto ri = e.remotes.find(gid);
  if (ri != e.remotes.end() && ordinal <= ri->second.high) {
    // Recorded and already gone from the ring: late. Below the highest
    // record and never recorded: a publication that made no record (refused
    // origin). The history is exact for the whole run, so an old gap
    // stays UNSUPPORTED however many records followed it.
    return ri->second.has(ordinal) ? SampleOutcome::LATE : SampleOutcome::UNSUPPORTED;
  }
  // D5: an early sample, its record is still on the way.
  if (full()) {
    // Make room by the oldest early sample of a writer that never sent a record.
    auto victim = exps_.end();
    for (auto it = exps_.lower_bound(ExpKey{edge, Gid{}, 0});
      it != exps_.end() && it->first.edge == edge; ++it)
    {
      if (!it->second.token && it->second.has_sample && e.remotes.count(it->first.gid) == 0 &&
        (victim == exps_.end() || it->second.retained_id < victim->second.retained_id))
      {
        victim = it;
      }
    }
    if (victim == exps_.end()) {
      return SampleOutcome::OVERFLOW;  // its record ends the expectation missing
    }
    release_early_locked(victim->first, victim->second, SampleOutcome::UNRESOLVED);
    exps_.erase(victim);
  }
  retain(exps_[key]);
  return SampleOutcome::RETAINED;
}

SampleOutcome Table::on_group_sample(
  uint32_t lead, const Gid & gid, uint64_t ordinal, Sample sample, uint32_t * member,
  uint64_t * retained_id, int64_t * stamp_ns, std::optional<int64_t> reader_created,
  bool * dropped)
{
  std::lock_guard<std::mutex> lk(mu_);
  const int64_t stamp = clock_();
  if (stamp_ns != nullptr) {
    *stamp_ns = stamp;
  }
  if (member != nullptr) {
    *member = lead;
  }
  if (dropped != nullptr) {
    *dropped = false;
  }
  uint32_t target = lead;
  Group * g = group_locked(lead);
  if (g != nullptr) {
    // The owner map holds each writer's member, from its
    // predicted edges (local) or the record that named it (ingress).
    auto oi = g->owner.find(gid);
    if (oi == g->owner.end()) {
      Edge & l = edges_[lead];
      auto unresolved = [&l] {
          ++l.counts.samples_taken;  // no member: the one outcome on the lead
          ++l.counts.samples[SampleOutcome::UNRESOLVED];
          return SampleOutcome::UNRESOLVED;
        };
      if (l.role != Role::INGRESS || closed_) {
        return unresolved();
      }
      // An ingress group learns a writer from its first record, which may
      // come after the sample: the sample waits in the group's early pool.
      auto & parked = g->pool[gid];
      if (parked.count(ordinal) != 0) {
        return unresolved();  // a second take of a parked sample
      }
      size_t cap = 0;
      for (uint32_t m : g->members) {
        cap += edges_[m].retain_cap;
      }
      if (g->pooled >= cap || retained_total_ >= retain_total_cap_) {
        // Make room by the oldest pooled sample, its writer unknown longest.
        const Gid * vg = nullptr;
        uint64_t vo = 0;
        int64_t vs = 0;
        for (const auto & [pg, by_ordinal] : g->pool) {
          for (const auto & [po, p] : by_ordinal) {
            if (vg == nullptr || p.stamp < vs) {
              vg = &pg;
              vo = po;
              vs = p.stamp;
            }
          }
        }
        if (vg == nullptr) {
          g->pool.erase(gid);
          return unresolved();  // the table is full of other edges' samples
        }
        const Gid victim = *vg;
        release_pooled_locked(lead, *g, victim, vo, SampleOutcome::UNRESOLVED);
      }
      Pooled & p = g->pool[gid][ordinal];
      p.sample = std::move(sample);
      p.stamp = stamp;
      p.reader_created = reader_created;
      ++g->pooled;
      ++retained_total_;
      return SampleOutcome::POOLED;
    }
    target = oi->second;
  }
  if (member != nullptr) {
    *member = target;
  }
  if (drop_sample_locked(target, ordinal)) {
    if (dropped != nullptr) {
      *dropped = true;
    }
    return SampleOutcome::UNRESOLVED;  // F3: lost in transport, never counted
  }
  return on_sample_locked(target, gid, ordinal, sample, stamp, retained_id, reader_created);
}

bool Table::drop_sample_locked(uint32_t edge, uint64_t ordinal) const
{
  return drop_sample_ordinal_ != 0 && ordinal == drop_sample_ordinal_ &&
         edge == drop_sample_edge_;
}

bool Table::set_fan_in(uint32_t edge, uint32_t lead, uint32_t rank, std::string * why)
{
  std::lock_guard<std::mutex> lk(mu_);
  auto refuse = [why](const std::string & m) {
      if (why != nullptr) {
        *why = m;
      }
      return false;
    };
  auto role = [](Role r) {
      return r == Role::LOCAL ? "local" : r == Role::INGRESS ? "ingress" : "egress";
    };
  const std::string G = "fan-in group " + std::to_string(lead) + ": edge " + std::to_string(edge);
  if (edge >= edges_.size() || lead >= edges_.size()) {
    return refuse(G + " or its lead is not registered");
  }
  Edge & e = edges_[edge];
  if (e.role == Role::EGRESS || e.role != edges_[lead].role) {
    return refuse(
      G + " is " + role(e.role) + ", edge " + std::to_string(lead) + " is " +
      role(edges_[lead].role) + "; a group is all local or all ingress");
  }
  if (e.lead != kNoLead && e.lead != lead) {
    return refuse(G + " is in the group of edge " + std::to_string(e.lead));
  }
  e.lead = lead;
  e.rank = rank;
  auto & members = groups_[lead].members;
  const auto at = std::lower_bound(members.begin(), members.end(), edge);
  if (at == members.end() || *at != edge) {
    members.insert(at, edge);
  }
  return true;
}

std::vector<uint32_t> Table::group_members(uint32_t edge) const
{
  std::lock_guard<std::mutex> lk(mu_);
  const Group * g = group_locked(edge);
  return g != nullptr ? g->members : std::vector<uint32_t>{edge};
}

uint64_t Table::order_violations(uint32_t edge) const
{
  std::lock_guard<std::mutex> lk(mu_);
  const Group * g = group_locked(edge);
  return g != nullptr ? g->order_violations : 0;
}

uint32_t Table::sample_edge(uint32_t edge, const Gid & gid) const
{
  std::lock_guard<std::mutex> lk(mu_);
  const Group * g = group_locked(edge);
  if (g == nullptr) {
    return edge;
  }
  auto it = g->owner.find(gid);
  return it != g->owner.end() ? it->second : edge;
}

Table::Group * Table::group_locked(uint32_t edge)
{
  return const_cast<Group *>(static_cast<const Table *>(this)->group_locked(edge));
}

const Table::Group * Table::group_locked(uint32_t edge) const
{
  if (edge >= edges_.size()) {
    return nullptr;
  }
  // The lead is a member too; it may be registered by its members alone.
  const uint32_t lead = edges_[edge].lead != kNoLead ? edges_[edge].lead : edge;
  auto it = groups_.find(lead);
  return it != groups_.end() && it->second.members.size() > 1 ? &it->second : nullptr;
}

uint32_t Table::wake_edge_locked(uint32_t edge) const
{
  if (group_locked(edge) == nullptr) {
    return edge;
  }
  return edges_[edge].lead != kNoLead ? edges_[edge].lead : edge;
}

void Table::claim_locked(uint32_t edge, const Gid & gid)
{
  Group * g = group_locked(edge);
  if (g == nullptr) {
    return;
  }
  const auto [oi, fresh] = g->owner.emplace(gid, edge);
  if (!fresh) {
    if (oi->second != edge) {
      ++identity_faults_;  // one writer on two members of one group
    }
    return;
  }
  auto pi = g->pool.find(gid);
  if (pi == g->pool.end()) {
    return;
  }
  std::map<uint64_t, Pooled> parked = std::move(pi->second);
  g->pool.erase(pi);
  for (auto & [ordinal, p] : parked) {
    --g->pooled;
    --retained_total_;
    if (drop_sample_locked(edge, ordinal)) {
      continue;  // F3: the hook meets a pooled sample at adoption
    }
    uint64_t rid = 0;
    const SampleOutcome o =
      on_sample_locked(edge, gid, ordinal, p.sample, p.stamp, &rid, p.reader_created);
    if (observer_ != nullptr) {
      observer_->on_pool_exit(
        edge, gid, ordinal, o, o == SampleOutcome::RETAINED ? rid : 0, p.stamp);
    }
  }
}

void Table::release_pooled_locked(
  uint32_t lead, Group & g, const Gid & gid, uint64_t ordinal, SampleOutcome outcome)
{
  auto pi = g.pool.find(gid);
  if (pi == g.pool.end()) {
    return;
  }
  auto oi = pi->second.find(ordinal);
  if (oi == pi->second.end()) {
    return;
  }
  const int64_t stamp = oi->second.stamp;
  pi->second.erase(oi);
  if (pi->second.empty()) {
    g.pool.erase(pi);
  }
  --g.pooled;
  --retained_total_;
  // Counted on the lead: no member ever named the writer.
  ++edges_[lead].counts.samples_taken;
  ++edges_[lead].counts.samples[outcome];
  if (outcome == SampleOutcome::EPOCH_CLOSE) {
    note_epoch_close_locked(lead, gid, ordinal);
  }
  if (observer_ != nullptr) {
    observer_->on_pool_exit(lead, gid, ordinal, outcome, 0, stamp);
  }
}

size_t Table::retained() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return retained_total_;
}

size_t Table::writer_history(const Gid & gid) const
{
  std::lock_guard<std::mutex> lk(mu_);
  auto it = writers_.find(gid);
  return it == writers_.end() ? 0 : it->second.pubs.size();
}

void Table::close_epoch(int64_t stop_time, uint32_t stop_micro)
{
  std::lock_guard<std::mutex> lk(mu_);
  if (closed_) {
    return;
  }
  closed_ = true;
  close_stop_time_ = stop_time;
  for (auto & e : edges_) {
    if (e.role != Role::EGRESS) {
      continue;
    }
    // The flush of time t runs at (t + 1 ns, 0). For t equal to the
    // stop time that is past the stop tag, so LF clears or refuses it. Its
    // records are retained at stop. The receiver could not take them either,
    // they would land at t + d, past the same stop tag. No reaction runs at a
    // time after the stop time, so a later record means a wrong stop time and
    // stays queued, where reconcile reports it.
    const auto cut = std::stable_partition(
      e.egress_queue.begin(), e.egress_queue.end(),
      [stop_time](const XRecord & r) {return r.tag != stop_time;});
    e.egress_at_stop += static_cast<uint64_t>(std::distance(cut, e.egress_queue.end()));
    e.egress_queue.erase(cut, e.egress_queue.end());
    // A record of t < stop time was flushed and sent, but it lands on
    // (t + d, 0). For t + d past the stop time LF drops it, on the sending
    // side (federate.c drops a message whose tag is after the stop tag) or
    // on the receiving side. The receiver never expects it, so it is at stop
    // and not sent.
    // One entry per message. Messages of one time t sent at different
    // microsteps land on (t + d, 0), (t + d, 1), ... in send order (the
    // receiver defers each colliding one a microstep, reactor-c patch 0002),
    // so the k-th of t = stop time - d is past a stop tag (stop time, s < k).
    int64_t prev = std::numeric_limits<int64_t>::min();
    uint32_t k = 0;
    for (const auto & [t, n] : e.sent_window) {
      k = t == prev ? k + 1 : 0;
      prev = t;
      if (t > stop_time - e.delay_ns || (t == stop_time - e.delay_ns && k > stop_micro)) {
        e.egress_sent -= n;
        e.egress_at_stop += n;
      }
    }
    // With d = 0 over `after 0` (decentralized) a record sent at (t, m)
    // lands on (t, m + 1). It is delivered when that is at or before the stop
    // tag (stop_time, stop_micro), else LF drops it and it is at stop. For a
    // timeout stop (T, 0) every record of the stop time T is at stop, as with
    // d > 0. Over a plain zero-delay link (zero_link, centralized) it lands on
    // (t, m) itself, so the records of a timeout stop tag (T, 0) are delivered.
    const uint32_t land_shift = e.zero_link ? 0 : 1;
    auto past_stop = [stop_time, stop_micro, land_shift](int64_t t, uint32_t m) {
        return t > stop_time || (t == stop_time && uint64_t{m} + land_shift > stop_micro);
      };
    for (const auto & [m, n] : e.zero_sent) {
      if (past_stop(e.sent_time, m)) {
        e.egress_sent -= n;
        e.egress_at_stop += n;
      }
    }
    // Late COMPLETE: the COMPLETE messages that land past the stop tag. The
    // receiver never sees them, so its last completion number is
    // completes_sent - completes_at_stop; a lower one is a trailing
    // CONTROL_FAILURE (rq2b_oracle.merge_reconciles compares both sides).
    {
      int64_t prev_t = std::numeric_limits<int64_t>::min();
      uint32_t k = 0;
      for (const auto & [t, m] : e.complete_msgs) {
        k = t == prev_t ? k + 1 : 0;
        prev_t = t;
        const bool past = e.delay_ns <= 0 ? past_stop(t, m) :
          (t > stop_time - e.delay_ns || (t == stop_time - e.delay_ns && k > stop_micro));
        e.completes_at_stop += past ? 1 : 0;
      }
    }
    for (int64_t t : e.refused_times) {
      if (t == stop_time) {
        --e.flushes_refused;
        ++e.flushes_at_stop;
      }
    }
  }
  for (auto & [lead, g] : groups_) {  // no member named these writers
    while (!g.pool.empty()) {
      const Gid gid = g.pool.begin()->first;
      release_pooled_locked(
        lead, g, gid, g.pool.begin()->second.begin()->first, SampleOutcome::UNRESOLVED);
    }
  }
  std::vector<ExpKey> keys;
  for (auto & kv : exps_) {
    keys.push_back(kv.first);
  }
  for (const auto & k : keys) {
    auto it = exps_.find(k);
    if (it == exps_.end()) {
      continue;
    }
    Exp & x = it->second;
    if (!x.token) {  // an early sample whose publish never committed
      if (x.has_sample) {
        Edge & ke = edges_[k.edge];
        // An ingress early sample of a writer that never sent a record.
        const bool unresolved = ke.role == Role::INGRESS && ke.remotes.count(k.gid) == 0;
        --edges_[k.edge].retained;
        --retained_total_;
        ++edges_[k.edge].counts.samples[
          unresolved ? SampleOutcome::UNRESOLVED : SampleOutcome::EPOCH_CLOSE];
        --edges_[k.edge].counts.samples[SampleOutcome::RETAINED];
        if (!unresolved) {
          note_epoch_close_locked(k.edge, k.gid, k.ordinal);
        }
      }
      exps_.erase(it);
      continue;
    }
    if (is_terminal(x.outcome)) {
      continue;
    }
    if (x.popped && !x.dispatched) {
      // Popped for a dispatch that never ran: the sample is released, the
      // outcome is left missing for reconcile to name.
      if (x.has_sample) {
        x.has_sample = false;
        x.sample = Sample{};
        --edges_[k.edge].retained;
        --retained_total_;
        ++edges_[k.edge].counts.samples[SampleOutcome::EPOCH_CLOSE];
        --edges_[k.edge].counts.samples[SampleOutcome::RETAINED];
        note_epoch_close_locked(k.edge, k.gid, k.ordinal);
      }
      continue;
    }
    if (x.has_sample) {
      ++edges_[k.edge].counts.samples[SampleOutcome::EPOCH_CLOSE];
      --edges_[k.edge].counts.samples[SampleOutcome::RETAINED];
      note_epoch_close_locked(k.edge, k.gid, k.ordinal);
    }
    {
      // Record the message time (the release tag the
      // carrier holds for this token) and the stop tag with the outcome.
      EpochClosed ec;
      ec.edge = k.edge;
      ec.q.token.gid = k.gid;
      ec.q.token.ordinal = k.ordinal;
      ec.q.token.edge = k.edge;
      ec.stop_time = stop_time;
      ec.stop_micro = stop_micro;
      for (const auto & q : edges_[k.edge].carrier) {
        if (q.token.gid == k.gid && q.token.ordinal == k.ordinal) {
          ec.q = q;
          ec.release_known = true;
          break;
        }
      }
      epoch_closed_.push_back(ec);
    }
    terminate_locked(k, x, Outcome::EPOCH_CLOSE);
  }
  const int64_t now = clock_();
  for (auto & e : edges_) {
    // a token whose release is more than L_e old was never drained in
    // time. Its outcome is EPOCH_CLOSE; the lag is a reconcile problem.
    const int64_t limit = lag_limit_locked(e);
    for (const auto & rt : e.carrier) {
      if (limit != kNoCutoff && now - rt.release_ns > limit) {
        ++e.undrained;
      }
    }
    for (const auto & rt : e.terminal) {  // already missing, judged like the carrier
      auto it = exps_.find(ExpKey{rt.token.edge, rt.token.gid, rt.token.ordinal});
      if (it != exps_.end()) {
        it->second.dispatched = true;
      }
      if (limit != kNoCutoff && now - rt.release_ns > limit) {
        ++e.undrained;
      }
    }
  }
  for (auto & e : edges_) {
    e.in_flight.clear();
    e.emitted = 0;
    e.carrier.clear();
    e.terminal.clear();
    e.wake_pending = false;
  }
  cv_.notify_all();
}

uint64_t Table::released_retained() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return released_retained_;
}

std::vector<Table::EpochClosed> Table::epoch_closed_entries() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return epoch_closed_;
}

uint64_t Table::epoch_close_terminals() const
{
  std::lock_guard<std::mutex> lk(mu_);
  uint64_t n = 0;
  for (const auto & e : edges_) {
    auto it = e.counts.outcomes.find(Outcome::EPOCH_CLOSE);
    n += it == e.counts.outcomes.end() ? 0 : it->second;
  }
  return n;
}

bool Table::closed() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return closed_;
}

EdgeCounts Table::counts(uint32_t edge) const
{
  std::lock_guard<std::mutex> lk(mu_);
  return edge < edges_.size() ? edges_[edge].counts : EdgeCounts{};
}

uint64_t Table::identity_faults() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return identity_faults_;
}

int64_t Table::stall_bound_ns(int64_t max_timer_period_ns) const
{
  if (max_timer_period_ns <= 0) {
    return -1;  // no timer: an idle federate stands still legitimately
  }
  const int64_t w = stall_window_ns();
  return w < 0 ? -1 : add_saturated(max_timer_period_ns, w);
}

int64_t Table::stall_window_ns() const
{
  std::lock_guard<std::mutex> lk(mu_);
  int64_t w = 0;
  int64_t lag = -1;
  bool any = false;
  for (const auto & e : edges_) {
    if (e.role != Role::INGRESS) {
      continue;
    }
    if (e.timeout_ns < 0) {
      return -1;  // infinite T: a healthy wait on this edge has no bound
    }
    any = true;
    // eps: the window D = S(a) + d + T + eps is counted on the sender's
    // clock, the watch on ours, so the declared offset bound widens it.
    w = add_saturated(
      w, add_saturated(
        add_saturated(std::max<int64_t>(0, e.delay_ns), e.timeout_ns),
        std::max<int64_t>(0, e.clock_bound_ns)));
    lag = std::max(lag, lag_limit_locked(e));
  }
  if (!any || lag >= kNoCutoff) {
    return -1;
  }
  return add_saturated(w, lag);
}

void Table::note_stall()
{
  std::lock_guard<std::mutex> lk(mu_);
  ++stalls_;
}

uint64_t Table::stalls() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return stalls_;
}

uint64_t Table::join_waits() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return join_waits_;
}

Report Table::reconcile() const
{
  std::lock_guard<std::mutex> lk(mu_);
  Report r;
  auto fail = [&r](const std::string & m) {
      r.ok = false;
      r.problems.push_back(m);
    };
  // The tags of the records still queued and the stop time they were cut
  // against, so a failing run names its cause.
  auto queued_tags = [this](const Edge & e) {
      if (e.egress_queue.empty()) {
        return std::string();
      }
      std::string t = " (tags";
      for (const XRecord & q : e.egress_queue) {
        t += " " + std::to_string(q.tag);
      }
      return t + ", stop time " + std::to_string(close_stop_time_) + ", last flush " +
             std::to_string(e.flush_time) + ", last sent " + std::to_string(e.sent_time) + ")";
    };
  if (publications_ != accepted_ + failed_) {
    fail(
      "publications " + std::to_string(publications_) + " != accepted " +
      std::to_string(accepted_) + " + failed " + std::to_string(failed_));
  }
  if (accepted_ != admitted_origin_ + refused_origin_ + untracked_) {
    fail(
      "accepted " + std::to_string(accepted_) + " != admitted origin " +
      std::to_string(admitted_origin_) + " + refused origin " + std::to_string(refused_origin_) +
      " + untracked " + std::to_string(untracked_));
  }
  for (const auto & kv : exps_) {
    if (kv.second.token && !is_terminal(kv.second.outcome)) {
      fail(
        "missing outcome: expectation (" + gid_hex(kv.first.gid) + ", " +
        std::to_string(kv.first.ordinal) + ", edge " + std::to_string(kv.first.edge) +
        ") has no terminal outcome");
    }
  }
  std::ostringstream js;
  js << "{\"event\":\"reconcile\",\"epoch\":" << epoch_ << ",\"publications\":" << publications_ <<
    ",\"accepted\":" << accepted_ << ",\"failed\":" << failed_ << ",\"admitted_origin\":" <<
    admitted_origin_ << ",\"refused_origin\":" << refused_origin_ << ",\"untracked\":" <<
    untracked_ << ",\"refused\":{";
  bool first = true;
  for (const auto & kv : refused_by_reason_) {
    js << (first ? "" : ",") << "\"" << origin_name(kv.first) << "\":" << kv.second;
    first = false;
  }
  js << "},\"edges\":[";
  size_t carrier = 0;
  for (size_t i = 0; i < edges_.size(); ++i) {
    const Edge & e = edges_[i];
    const std::string E = std::to_string(i);
    uint64_t terminal = 0;
    for (const auto & o : e.counts.outcomes) {
      terminal += o.second;
    }
    if (terminal != e.counts.expectations) {
      fail(
        "edge " + E + ": expectations " + std::to_string(e.counts.expectations) +
        " != terminal outcomes " + std::to_string(terminal));
    }
    if (e.counts.orphan_dispatches != 0) {
      fail(
        "false notification: " + std::to_string(e.counts.orphan_dispatches) +
        " dispatch attempts without expectation on edge " + E);
    }
    if (e.counts.count_mismatch != 0) {
      fail(
        "false notification: " + std::to_string(e.counts.count_mismatch) +
        " arrive records without expectation on edge " + E);
    }
    uint64_t sampled = 0;
    for (const auto & s : e.counts.samples) {
      sampled += s.second;
    }
    if (sampled != e.counts.samples_taken) {
      fail(
        "edge " + E + ": taken samples " + std::to_string(e.counts.samples_taken) +
        " != classified " + std::to_string(sampled));
    }
    if (e.lag_exceeded != 0) {
      fail(
        "worker_lag_exceeded edge " + E + ": " + std::to_string(e.lag_exceeded) +
        " drain measurement(s) above L = " + std::to_string(lag_limit_locked(e)) +
        " ns, worst lag " + std::to_string(e.lag_worst_ns) + " ns at tag " +
        std::to_string(e.lag_worst_tag) + " point=" + e.lag_worst_point);
    }
    if (e.undrained != 0) {
      fail(
        "worker_lag_exceeded edge " + E + ": " + std::to_string(e.undrained) +
        " undrained carrier token(s) older than release + L at close");
    }
    if (e.undelivered != 0) {
      fail(
        "missing_undelivered edge " + E + ": " + std::to_string(e.undelivered) +
        " missing token(s) never reached a dispatch");
    }
    if (e.burst_worst != 0) {
      fail(
        "burst_exceeded edge " + E + ": " + std::to_string(e.burst_worst) +
        " records in one reaction > B = " + std::to_string(e.burst));
    }
    if (e.flushes_refused != 0) {
      fail(
        "flush_refused edge " + E + ": " + std::to_string(e.flushes_refused) +
        " flush(es) not scheduled, their records were never sent");
    }
    if (e.role == Role::EGRESS &&
      (!e.egress_queue.empty() || e.egress_records != e.egress_sent + e.egress_at_stop))
    {
      const std::string at_stop =
        e.egress_at_stop ? " + " + std::to_string(e.egress_at_stop) + " at stop" : "";
      fail(
        "egress_unsent edge " + E + ": records " + std::to_string(e.egress_records) +
        " != sent " + std::to_string(e.egress_sent) + at_stop + ", " +
        std::to_string(e.egress_queue.size()) + " queued at close" + queued_tags(e));
    }
    if (e.pub_lag_exceeded != 0) {
      fail(
        "publisher_lag_exceeded edge " + E + ": " + std::to_string(e.pub_lag_exceeded) +
        " commit(s) above L = " + std::to_string(lag_limit_locked(e)) + " ns, worst lag " +
        std::to_string(e.pub_lag_worst_ns) + " ns at tag " + std::to_string(e.pub_lag_worst_tag));
    }
    if (!e.control_failures.empty()) {
      // A COMPLETE never arrived, so what that activation
      // published is unknown. Its records never arrived, so no expectation
      // claims that activation's samples.
      std::string seqs;
      for (size_t k = 0; k < e.control_failures.size() && k < 8; ++k) {
        seqs += (k ? "," : "") + std::to_string(e.control_failures[k]);
      }
      fail(
        "control_failure edge " + E + ": " + std::to_string(e.control_failure_count) +
        " activation(s) without a COMPLETE record (" + seqs + ")");
    }
    // The trailing COMPLETE check, in the process.
    // The sender's count of completion numbers landing by the stop tag
    // arrived after LF returned (note_complete_end); every one of them must
    // have arrived here, so a lower complete_high is a CONTROL_FAILURE at the
    // logical end. A missing count fails too, so a lost or stalled sender is
    // never a silent pass.
    if (e.complete_end_expected && !e.complete_end_seen) {
      fail(
        "complete_end_missing edge " + E + ": the sender's end-of-run COMPLETE count never "
        "arrived, so trailing activations without a COMPLETE record cannot be ruled out");
    } else if (e.complete_end_seen && e.complete_high < e.complete_end_due) {
      fail(
        "control_failure edge " + E + ": " +
        std::to_string(e.complete_end_due - e.complete_high) +
        " trailing activation(s) without a COMPLETE record (sender numbered " +
        std::to_string(e.complete_end_sent) + ", " +
        std::to_string(e.complete_end_sent - e.complete_end_due) +
        " past the stop tag, receiver's last " + std::to_string(e.complete_high) + ")");
    } else if (e.complete_end_seen && e.complete_high > e.complete_end_due) {
      fail(
        "complete_accounting edge " + E + ": receiver's last COMPLETE " +
        std::to_string(e.complete_high) + " above the " + std::to_string(e.complete_end_due) +
        " the sender says landed by the stop tag");
    }
    if (e.duplicate_completes != 0) {
      fail(
        "duplicate_complete edge " + E + ": " + std::to_string(e.duplicate_completes) +
        " COMPLETE record(s) not above the last one");
    }
    if (e.clock_skew != 0) {
      fail(
        "xfed_clock edge " + E + ": " + std::to_string(e.clock_skew) +
        " record(s) stamped after the receiver's physical time plus the clock bound");
    }
    for (const auto & why : e.reader_refused) {
      fail("reader_rebind_refused edge " + E + ": " + why);
    }
    if (e.counts.local_undelivered != 0) {
      fail(
        "local_undelivered edge " + E + ": " + std::to_string(e.counts.local_undelivered) +
        " sample(s) not in the local reader after their publish returned");
    }
    carrier += e.carrier.size() + e.terminal.size() + e.in_flight.size();
    r.missing_total += e.counts.missing;
    js << (i ? "," : "") << "{\"edge\":" << i << ",\"delay_ns\":" << e.delay_ns <<
      ",\"timeout_ns\":" << e.timeout_ns <<
      ",\"expectations\":" << e.counts.expectations << ",\"outcomes\":{";
    first = true;
    for (const auto & o : e.counts.outcomes) {
      js << (first ? "" : ",") << "\"" << outcome_name(o.first) << "\":" << o.second;
      first = false;
    }
    js << "},\"samples_taken\":" << e.counts.samples_taken << ",\"samples\":{";
    first = true;
    for (const auto & s : e.counts.samples) {
      js << (first ? "" : ",") << "\"" << sample_outcome_name(s.first) << "\":" << s.second;
      first = false;
    }
    // Every epoch_close sample by identity (see EdgeCounts)
    js << "},\"epoch_close_ids\":[";
    for (size_t m = 0; m < e.counts.epoch_close_ids.size(); ++m) {
      js << (m ? "," : "") << "{\"gid\":\"" << e.counts.epoch_close_ids[m].first <<
        "\",\"ordinal\":" << e.counts.epoch_close_ids[m].second << "}";
    }
    js << "]";
    if (e.counts.epoch_close_ids_truncated) {
      js << ",\"epoch_close_ids_truncated\":true";
    }
    js << ",\"orphan_dispatches\":" << e.counts.orphan_dispatches << ",\"missing_total\":" <<
      e.counts.missing << ",\"missing\":[";
    for (size_t m = 0; m < e.missing.size(); ++m) {
      js << (m ? "," : "") << "{\"gid\":\"" << e.missing[m].first << "\",\"ordinal\":" <<
        e.missing[m].second << "}";
    }
    // The list names at most kMissingListed keys, missing_total counts all.
    js << "],\"missing_truncated\":" << (e.counts.missing > e.missing.size() ? "true" : "false");
    // Joins the stop deadline ended (not missing), and the writers whose
    // newest missing or pending ordinal had no sample when the epoch closed.
    size_t owed = 0;
    for (const auto & s : e.seen) {
      owed += s.second.wanted > s.second.sample ? 1 : 0;
    }
    js << ",\"pending_at_stop\":" << e.counts.pending_at_stop << ",\"pending\":[";
    for (size_t m = 0; m < e.pending.size(); ++m) {
      js << (m ? "," : "") << "{\"gid\":\"" << e.pending[m].first << "\",\"ordinal\":" <<
        e.pending[m].second << "}";
    }
    js << "],\"pending_truncated\":" <<
      (e.counts.pending_at_stop > e.pending.size() ? "true" : "false") <<
      ",\"owed_at_close\":" << owed;
    if (e.local_now) {
      js << ",\"local_now\":true,\"cutoff\":\"none\",\"local_undelivered\":" <<
        e.counts.local_undelivered << ",\"local_undelivered_planted\":" <<
        e.counts.local_undelivered_planted;
    }
    if (e.sub_rebind || e.reader_generation != 0 || !e.reader_refused.empty()) {
      js << ",\"reader_generation\":" << e.reader_generation << ",\"readers_refused\":" <<
        e.reader_refused.size() << ",\"lost_discovery_gap\":" << e.counts.lost_discovery_gap;
    }
    if (e.role == Role::EGRESS) {
      js << ",\"role\":\"egress\",\"egress_records\":" << e.egress_records <<
        ",\"egress_sent\":" << e.egress_sent << ",\"egress_unsent\":" << e.egress_queue.size() <<
        ",\"egress_at_stop\":" << e.egress_at_stop <<
        ",\"flushes_at_stop\":" << e.flushes_at_stop <<
        ",\"publisher_lag_exceeded\":" << e.pub_lag_exceeded <<
        ",\"completes_sent\":" << e.complete_sent <<
        ",\"completes_at_stop\":" << e.completes_at_stop;
    } else if (e.role == Role::INGRESS) {
      js << ",\"role\":\"ingress\",\"duplicate_records\":" << e.duplicate_records <<
        ",\"clock_skew\":" << e.clock_skew <<
        ",\"completes\":" << e.completes <<
        ",\"control_failures\":" << e.control_failure_count <<
        ",\"complete_high\":" << e.complete_high;
      if (e.complete_end_expected) {
        js << ",\"complete_end\":" << (e.complete_end_seen ? "true" : "false") <<
          ",\"complete_end_due\":" << e.complete_end_due;
      }
    }
    js << "}";
  }
  if (retained_total_ != 0) {
    fail("retained " + std::to_string(retained_total_) + " samples at close");
  }
  if (stalls_ != 0) {
    fail(
      "control_failure stall: logical time stood still past the stall bound " +
      std::to_string(stalls_) + " time(s), an upstream federate stopped advancing");
  }
  if (carrier != 0) {
    fail("carrier occupancy " + std::to_string(carrier) + " at close");
  }
  if (identity_faults_ != 0) {
    fail("identity fault: " + std::to_string(identity_faults_));
  }
  for (const auto & [lead, g] : groups_) {
    if (g.order_violations != 0) {
      fail(
        "order_violations group " + std::to_string(lead) + ": " +
        std::to_string(g.order_violations) + " pop(s) below an earlier key of the group");
    }
  }
  js << "],\"stalls\":" << stalls_ << ",\"retained\":" << retained_total_ <<
    ",\"carrier\":" << carrier <<
    ",\"identity_faults\":" << identity_faults_ << ",\"duplicate_tokens\":" << duplicate_tokens_ <<
    ",\"rejected_tokens\":" << rejected_tokens_;
  // Only a run with a fan-in group carries the key.
  first = true;
  for (const auto & [lead, g] : groups_) {
    if (g.members.size() < 2) {
      continue;
    }
    js << (first ? ",\"groups\":[" : ",") << "{\"lead\":" << lead << ",\"members\":[";
    for (size_t m = 0; m < g.members.size(); ++m) {
      js << (m ? "," : "") << g.members[m];
    }
    js << "],\"order_violations\":" << g.order_violations << "}";
    first = false;
  }
  // `reconciled` is the accounting verdict (Report::ok) alone,
  // the same meaning as the exit code and the `run_end.reconciled` trace
  // field; `missing_total` is the separate fault count beside it.
  js << (first ? "" : "]") << ",\"missing_total\":" << r.missing_total <<
    ",\"reconciled\":" << (r.ok ? "true" : "false") << "}";
  r.summary = js.str();
  return r;
}

}  // namespace corr
}  // namespace ros2_lf_binding
