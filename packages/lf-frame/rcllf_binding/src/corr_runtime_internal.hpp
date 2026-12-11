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

/// @file corr_runtime_internal.hpp
/// @brief State and helpers the corr_runtime*.cpp files share. Not installed.

#ifndef CORR_RUNTIME_INTERNAL_HPP_
#define CORR_RUNTIME_INTERNAL_HPP_

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "corr_runtime.hpp"
#include "ingress.hpp"
#include "per_subscription.hpp"
#include "rcl/node.h"
#include "rclcpp/rclcpp.hpp"
#include "rcllf_binding/corr_table_api.h"
#include "semantic_trace.hpp"

namespace rcllf_binding
{
// Defined in corr_runtime.cpp. The inline namespace keeps the unqualified
// names these files used in the anonymous namespace of the one former file.
inline namespace corr_rt_detail
{
using corr::Gid;
using corr::Origin;
using corr::Outcome;

struct Slot
{
  Gid gid{};
  bool gid_ok = false;
  std::string node_fqn;
  std::string topic;
  bool volatile_durability = true;
  bool best_effort = false;  ///< actual reliability at rcl_publisher_init
  bool internal = false;     ///< the node's own rcl or rclcpp publisher
  std::atomic<uint64_t> assigned{0};
  std::mutex m;
  bool tracked = false;
  std::map<int, std::vector<uint32_t>> edges_by_rid;
  std::atomic<bool> warn_pending{false};
  bool warned = false;
  std::atomic<uint64_t> no_context{0};         ///< no-context publishes, tracked or not (m5)
  std::atomic<uint32_t> refusal_pending{0};    ///< bit per Origin to warn once (m2)
  uint32_t refusal_warned = 0;
  // rcllf trace state. `traced` flips under `m` at trace_begin.
  std::atomic<bool> traced{false};
  uint64_t first_traced_ordinal = 0;
  std::atomic<uint64_t> backlog_refused{0};  ///< tracked, refused origin, before begin
  std::atomic<uint64_t> c_accepted{0}, c_failed{0}, c_nested{0}, c_unsupported{0};
  std::atomic<uint64_t> c_no_context{0}, c_undeclared{0}, c_not_admitted{0};
  std::atomic<uint64_t> c_untracked{0};      ///< publishes on an untracked slot
};

struct EdgeRt
{
  CorrEdgeSpec spec;
  rclcpp::SubscriptionBase::SharedPtr sub;
  // The local end's node, for the startup peer check only. Not owned, so
  // the node registry stays its last owner and the rmw context can be
  // finalized at shutdown.
  std::weak_ptr<rclcpp::node_interfaces::NodeBaseInterface> node;
  std::string resolved;
  bool closed = false;
  // A `sub_rebind` edge: its current reader, held weakly so the node
  // stays its owner, the reader generation and whether a reader was refused.
  std::weak_ptr<rclcpp::SubscriptionBase> reader;
  uint32_t reader_gen = 0;
  bool reader_refused = false;
  // A next reader bound while `reader` still lived, and the tag
  // (time, microstep) it was deferred at. Settled by retry_deferred_reader.
  std::weak_ptr<rclcpp::SubscriptionBase> pending_reader;
  std::optional<std::pair<int64_t, uint32_t>> deferred_at;
};

struct LegacyEdge
{
  std::string topic, pub_key, sub_key, reason;
  std::string sub_topic, sub_reliability;  ///< empty: no value
  int sub_depth = -1;                      ///< -1: no value
  bool ingress = false;                    ///< listed by the publisher's federate
};

/// One analyzed publisher, for the startup RCLLF-H000 line.
struct PublisherQos
{
  std::string key, topic, reliability;  ///< reliability empty: no value
};

/// The publisher end of an edge whose publishing node is a lifecycle node.
struct RebindPub
{
  std::string node_fqn, topic;
  uint32_t edge = 0;
  std::vector<int> rids;
};

/// Leaked singleton: valid before main, during static destruction, forever.
struct State
{
  std::mutex reg_mu;
  std::unordered_map<const void *, std::shared_ptr<Slot>> slots;
  std::vector<EdgeRt> edges;          // index = edge id
  std::vector<LegacyEdge> legacy;
  std::vector<PublisherQos> publisher_qos;
  std::unique_ptr<corr::Table> table;
  std::atomic<bool> closed{false};
  std::atomic<uint32_t> deferred_readers{0};  ///< edges with a deferred reader
  std::atomic<uint64_t> after_close{0};
  std::atomic<uint64_t> nested{0};
  bool started = false;
  bool reconciled = false;
  bool reconcile_ok = true;
  int64_t close_stop_time = -1;  ///< stop tag time an edge close saw, -1 none
  uint32_t close_stop_micro = 0;  ///< microstep of that stop tag
  uint64_t drain_delay_ordinal = 0;  ///< test hook: delay the last drain of this ordinal
  int64_t drain_delay_ms = 0;
  std::mutex missing_mu;             ///< logical missed count per subscription
  /// Per live subscription, so a reader at a reused address starts at 0.
  PerSubscription<int32_t> missing_count;
  /// Logical deadline misses per subscription, a missing record's and
  /// a silent window's. Kept apart from missing_count, the lost messages the
  /// message_lost handler counts, as DDS keeps the two totals apart.
  PerSubscription<int32_t> deadline_count;
  std::atomic<uint64_t> next_dispatch{0};  ///< dispatch_id, per epoch
  bool trace_begun = false;
  std::atomic<bool> lf_start_traced{false};  ///< lf_start emitted this epoch
  /// The KEEP_LAST depth an admitted edge's reader gets at least; 0 off.
  size_t reader_depth = corr::kRetainPerEdge;
  /// User depth of each deepened reader, by (binding key, resolved
  /// topic, creation rank on that topic).
  std::map<std::tuple<std::string, std::string, size_t>, size_t> deepened;
  /// User reliability (an rmw_qos_reliability_policy_e) of each admitted
  /// reader the binding made BEST_EFFORT, keyed like `deepened`.
  std::map<std::tuple<std::string, std::string, size_t>, int> relaxed;
  /// Subscriptions created so far per (binding key, resolved topic).
  std::map<std::pair<std::string, std::string>, size_t> sub_inits;
  /// Binding key of each rcl node created inside a construction scope,
  /// so a subscription the node creates on another thread finds its key.
  std::unordered_map<const void *, std::string> construct_nodes;
  /// Publisher end of each `pub_rebind` edge. A publisher its lifecycle
  /// node creates later on the topic is bound when created (gate on_init).
  std::vector<RebindPub> rebind;
  /// LF tag each subscription was created at, by rcl_subscription_t:
  /// INT64_MIN before LF ran, nullopt off an LF worker after it started (no
  /// tag orders that creation against the publishes).
  std::unordered_map<const void *, std::optional<int64_t>> sub_created;
  std::optional<bool> lf_running_for_test;  ///< test override
};

extern "C" int64_t lf_time_physical(void);

void fill_gid(uint8_t * dst, const Gid & gid);

void trace_corr(const std::string & json);

/// Observer: expectation and terminal events from inside corr::Table.
class TraceObserver final : public corr::Observer
{
public:
  void on_expectation(const corr::Token & t) override
  {
    rcllf_tp_expectation e{};
    fill_gid(e.gid, t.gid);
    e.ordinal = t.ordinal;
    e.edge = t.edge;
    e.instance = t.instance;
    e.generation = t.generation;
    semtrace::expectation(e);
  }
  void on_terminal(uint32_t edge, const Gid & gid, uint64_t ordinal, corr::Outcome o) override
  {
    rcllf_tp_terminal e{};
    fill_gid(e.gid, gid);
    e.ordinal = ordinal;
    e.edge = edge;
    e.outcome = static_cast<uint8_t>(o);
    semtrace::terminal(e);
  }
  void on_pool_exit(
    uint32_t edge, const Gid & gid, uint64_t ordinal, corr::SampleOutcome o,
    uint64_t retained_id, int64_t stamp) override
  {
    // A sample that waited in its fan-in group's early pool is traced
    // once, when it leaves: on its member, or on the lead when none claimed it.
    rcllf_tp_sample ev{};
    ev.edge = edge;
    fill_gid(ev.gid, gid);
    ev.ordinal = ordinal;
    ev.outcome = static_cast<uint8_t>(o);
    ev.retained_id = retained_id;
    ev.arrival_physical_ns = stamp;
    semtrace::sample(ev);
    trace_corr(
      "{\"event\":\"corr\",\"kind\":\"sample\",\"edge\":" + std::to_string(edge) +
      ",\"gid\":\"" + corr::gid_hex(gid) + "\",\"ordinal\":" + std::to_string(ordinal) +
      ",\"outcome\":\"" + corr::sample_outcome_name(o) + "\",\"pooled\":true}");
  }
};

/// The topic of the end-of-run COMPLETE counts.
constexpr const char * kCorrEndTopic = "/rcllf/corr_end";

rclcpp::Logger corr_logger();
TraceObserver & trace_observer();
uint64_t random_epoch();
State & state();
std::string type_name_of(const void * type_support);
bool internal_publisher(const std::string & topic, const std::string & type);
std::shared_ptr<Slot> slot_for(const void * publisher, bool create);
void bind_slot(Slot & slot, uint32_t edge, const std::vector<int> & rids);
std::string tag_json();
std::string resolve_rcl(const rcl_node_t * node, const char * local);
size_t edge_reader_depth(const CorrEdgeSpec & spec, size_t fallback);
std::size_t analyzed_twins(int sub_rid, const rcl_node_t * node);
std::optional<size_t> edge_sub_rank(const CorrEdgeSpec & spec, const rcl_node_t * node);
}  // namespace corr_rt_detail

namespace corr_rt
{
// corr_runtime.cpp
bool keep_admitted_reader_reliable();
// corr_runtime_epoch.cpp
bool local_delivery_lock();
void run_after_publish_hook();
size_t take_and_settle_local(
  const Gid & gid, uint64_t ordinal, IngressRole::LocalTake & held);
// corr_test_hooks.cpp
bool drop_complete_for_test(uint32_t edge, uint64_t seq);
#ifdef RCLLF_CORR_TEST_HOOKS
/// True when a test hook took the ingress sample (dropped, or queued for later).
bool test_hook_intercept(
  uint32_t edge, const Gid & gid, uint64_t ordinal, const std::shared_ptr<void> & message,
  const rclcpp::MessageInfo & info);
#endif
#ifdef RCLLF_CORR_TEST_HOOKS
void test_skip_predict(const Gid & gid, uint64_t ordinal, std::vector<uint32_t> * edges);
#else
inline void test_skip_predict(const Gid &, uint64_t, std::vector<uint32_t> *) {}
#endif
}  // namespace corr_rt
}  // namespace rcllf_binding

#endif  // CORR_RUNTIME_INTERNAL_HPP_
