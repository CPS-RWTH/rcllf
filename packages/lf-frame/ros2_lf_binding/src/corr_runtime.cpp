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

/// @file corr_runtime.cpp
/// @brief Correspondence runtime: gate hooks, startup stage,
///        emit/arrive/drain C API, ingress sample hook, epoch close.

#include "corr_runtime.hpp"

#include <dlfcn.h>
#include <link.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "bna_runtime.hpp"
#include "corr_runtime_internal.hpp"
#include "handle_table.hpp"
#include "ingress.hpp"
#include "input_period.hpp"
#include "match_warmup.hpp"
#include "output_deadline.hpp"
#include "pair_match.hpp"
#include "plant_record.hpp"
#include "per_subscription.hpp"
#include "rcl/error_handling.h"
#include "rcl/graph.h"
#include "rcl/node.h"
#include "rcl/publisher.h"
#include "rcl/subscription.h"
#include "rid_table.hpp"
#include "ros2_lf_msgs/msg/corr_end.hpp"
#include "silence_deadline.hpp"
#include "tag_log.hpp"
#include "tf2_ingress.hpp"
#include "rmw/qos_profiles.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/type_description/type_description__struct.h"
#include "rmw/rmw.h"
#include "ros2_lf_binding/corr_table_api.h"
#include "ros2_lf_binding/node_registry.h"
#include "ros2_lf_binding/publication_gate_api.h"
#include "ros2_lf_binding/ros2_lf_binding.h"
#include "ros2_lf_binding/rcllf_trace_schema.h"
#include "semantic_trace.hpp"
#include "take_mode.hpp"
#include "thread_role.hpp"
#include "time_source.hpp"
#include "user_callback_gate.hpp"

namespace ros2_lf_binding
{

extern "C" int64_t lf_time_physical(void);

namespace corr_rt
{
namespace
{
std::atomic<bool> g_federated{false};
}  // namespace

void set_federated(bool federated) {g_federated.store(federated);}

bool federated() {return g_federated.load(std::memory_order_relaxed);}

bool fast_federate() {return g_federated.load(std::memory_order_relaxed) && lf_fast();}

int64_t table_clock()
{
  // A sample a fast federate stamps before its start tag reads
  // the tag reactor-c holds then (0, then the launch time), never above
  // the start tag, so it cannot be judged after a cutoff.
  if (fast_federate()) {
    return std::max<int64_t>(0, lf_current_tag().first);
  }
  return lf_time_physical();
}
}  // namespace corr_rt

inline namespace corr_rt_detail
{
rclcpp::Logger corr_logger() {return rclcpp::get_logger("ros2_lf_binding.corr");}

void fill_gid(uint8_t * dst, const Gid & gid) {std::memcpy(dst, gid.data(), RCLLF_TRACE_GID_LEN);}

TraceObserver & trace_observer()
{
  static TraceObserver * o = new TraceObserver();
  return *o;
}

uint64_t random_epoch()
{
  std::random_device rd;
  return (static_cast<uint64_t>(rd()) << 32) ^ rd() ^
         static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
}

State & state()
{
  static State * s = [] {
      auto * st = new State();
      st->table = std::make_unique<corr::Table>(random_epoch());
      st->table->set_observer(&trace_observer());
      st->table->set_clock(corr_rt::table_clock);  // the clock of the cutoff and the lag
      st->table->set_fast(corr_rt::fast_federate);
      return st;
    }();
  return *s;
}

bool read_gid(const void * publisher, Gid * out)
{
  auto * p = static_cast<const rcl_publisher_t *>(publisher);
  const rmw_publisher_t * rmw = rcl_publisher_get_rmw_handle(p);
  if (rmw == nullptr) {
    return false;
  }
  rmw_gid_t gid;
  if (rmw_get_gid_for_publisher(rmw, &gid) != RMW_RET_OK) {
    return false;
  }
  out->fill(0);
  std::memcpy(out->data(), gid.data, std::min(sizeof(gid.data), out->size()));
  return true;
}

/// The message type name ("pkg/msg/Type") of a type support handle, else "".
std::string type_name_of(const void * type_support)
{
  const auto * ts = static_cast<const rosidl_message_type_support_t *>(type_support);
  if (ts == nullptr || ts->get_type_description_func == nullptr) {
    return "";
  }
  const auto * d = ts->get_type_description_func(ts);
  if (d == nullptr || d->type_description.type_name.data == nullptr) {
    return "";
  }
  return std::string(d->type_description.type_name.data, d->type_description.type_name.size);
}

/// A publisher rcl or rclcpp creates for the node itself, told
/// apart from a user publisher by its topic and message type. An unknown type
/// never matches, so such a publisher is judged as a user one.

bool internal_publisher(const std::string & topic, const std::string & type)
{
  auto ends_with = [](const std::string & s, const char * tail) {
      const size_t n = std::strlen(tail);
      return s.size() >= n && s.compare(s.size() - n, n, tail) == 0;
    };
  return (topic == "/rosout" && type == "rcl_interfaces/msg/Log") ||
         (topic == "/parameter_events" && type == "rcl_interfaces/msg/ParameterEvent") ||
         (ends_with(topic, "/transition_event") &&
         type == "lifecycle_msgs/msg/TransitionEvent") ||
         (ends_with(topic, "/_action/feedback") && type.find("/action/") != std::string::npos &&
         ends_with(type, "_FeedbackMessage")) ||
         (ends_with(topic, "/_action/status") && type == "action_msgs/msg/GoalStatusArray") ||
         // The binding's own end-of-run COMPLETE count
         (topic == kCorrEndTopic && type == "ros2_lf_msgs/msg/CorrEnd");
}

std::shared_ptr<Slot> slot_for(const void * publisher, bool create)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  auto it = st.slots.find(publisher);
  if (it != st.slots.end()) {
    return it->second;
  }
  if (!create) {
    return nullptr;
  }
  auto slot = std::make_shared<Slot>();
  slot->gid_ok = read_gid(publisher, &slot->gid);
  const char * topic =
    rcl_publisher_get_topic_name(static_cast<const rcl_publisher_t *>(publisher));
  slot->topic = topic ? topic : "";
  st.slots.emplace(publisher, slot);
  if (slot->gid_ok) {
    st.table->register_gid(slot->gid);
  }
  return slot;
}

/// Tracks `slot` for edge `edge` published by `rids`. Idempotent, so startup
/// and a concurrent gate on_init may both bind one publisher.
void bind_slot(Slot & slot, uint32_t edge, const std::vector<int> & rids)
{
  std::lock_guard<std::mutex> slk(slot.m);
  slot.tracked = true;
  if (slot.no_context.load() > 0) {  // published before startup (m5)
    slot.warn_pending.store(true);
  }
  for (int rid : rids) {  // every publishing reaction
    auto & ids = slot.edges_by_rid[rid];
    if (std::find(ids.begin(), ids.end(), edge) == ids.end()) {
      ids.push_back(edge);
    }
  }
}

/// A publisher found by publishers_of, its durability read under `slot->m`.
struct PubView
{
  std::shared_ptr<Slot> slot;
  bool volatile_durability = true;
};

/// Publishers of `fqn` on `topic`. The gate on_init writes the node name and
/// durability of a slot under `slot->m` only, so each is read under it. A
/// nested publish takes reg_mu while its outer publish holds `slot->m`, so the
/// reads run after reg_mu is released, never inside it. A `pub_rebind` edge
/// records its publisher end in the reg_mu section that copies the slots: a
/// slot inserted later, or one whose name is read before on_init wrote it,
/// meets that record when its on_init scans `rebind`.
std::vector<PubView> publishers_of(
  const std::string & fqn, const std::string & topic, const CorrEdgeSpec & spec)
{
  State & st = state();
  std::vector<std::shared_ptr<Slot>> all;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    all.reserve(st.slots.size());
    for (auto & kv : st.slots) {
      all.push_back(kv.second);
    }
    if (spec.pub_rebind) {
      st.rebind.push_back({fqn, topic, static_cast<uint32_t>(spec.edge_id), spec.pub_rids});
    }
  }
  std::vector<PubView> pubs;
  for (auto & slot : all) {
    std::lock_guard<std::mutex> slk(slot->m);
    if (slot->node_fqn == fqn && slot->topic == topic) {
      pubs.push_back({slot, slot->volatile_durability});
    }
  }
  return pubs;
}

void trace_corr(const std::string & json)
{
  if (trace_callbacks_enabled()) {
    RCLCPP_INFO(rclcpp::get_logger("ros2_lf_binding.trace"), "%s", json.c_str());
  }
}

std::string tag_json()
{
  const auto e = lf_elapsed_tag();
  return "\"elapsed\":" + std::to_string(e.first) + ",\"microstep\":" + std::to_string(e.second);
}

/// The fully resolved (expanded and remapped) name of `local` for `node`, or "".
std::string resolve_for(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node, const std::string & local)
{
  char * out = nullptr;
  rcl_allocator_t alloc = rcl_get_default_allocator();
  if (rcl_node_resolve_name(
      node->get_rcl_node_handle(), local.c_str(), alloc, false, false, &out) != RCL_RET_OK)
  {
    rcl_reset_error();
    return "";
  }
  std::string r(out);
  alloc.deallocate(out, alloc.state);
  return r;
}

/// resolve_for on a raw rcl node, before rclcpp wraps it.
std::string resolve_rcl(const rcl_node_t * node, const char * local)
{
  char * out = nullptr;
  rcl_allocator_t alloc = rcl_get_default_allocator();
  if (rcl_node_resolve_name(node, local, alloc, false, false, &out) != RCL_RET_OK) {
    rcl_reset_error();
    return "";
  }
  std::string r(out);
  alloc.deallocate(out, alloc.state);
  return r;
}

/// The reader depth an admitted edge wants; 0 when deepening is off.
size_t edge_reader_depth(const CorrEdgeSpec & spec, size_t fallback)
{
  if (fallback == 0) {
    return 0;
  }
  return spec.reader_depth > 0 ? spec.reader_depth : fallback;
}

/// Where subscription reaction *sub_rid* stands among its twins, the
/// subscriptions its node creates on the same topic.
/// Twins are the node's subscription RIDs whose topic *node* resolves
/// (namespace expansion and remaps) to the same name, so two subscriptions
/// declared on different names and remapped onto one topic are twins.
/// RidEntry::node_class is the per-instance binding key, so two instances of
/// one class never add up. This is the one creation-order identity: startup
/// selection (twin_rank) and the publication gate's deepening (edge_sub_rank)
/// both read it.
struct TwinOrder
{
  std::size_t rank = 0;  // twins with a smaller creation index
  std::size_t twins = 0;  // *sub_rid* included
  bool indexed = true;  // every twin has a creation index
  bool one_group = true;  // every twin sits in *sub_rid*'s analyzed callback group
};

std::optional<TwinOrder> twin_order(int sub_rid, const rcl_node_t * node)
{
  const auto & entries = get_rid_entries();
  const RidEntry * own = nullptr;
  for (const auto & r : entries) {
    if (r.reaction_id == sub_rid && r.kind == "sub") {
      own = &r;
    }
  }
  if (own == nullptr) {
    return std::nullopt;
  }
  const std::string topic = resolve_rcl(node, own->topic.c_str());
  if (topic.empty()) {
    return std::nullopt;
  }
  TwinOrder o;
  for (const auto & r : entries) {
    if (r.kind != "sub" || r.node_class != own->node_class ||
      (r.topic != own->topic && resolve_rcl(node, r.topic.c_str()) != topic))
    {
      continue;
    }
    ++o.twins;
    if (r.creation_index < 0 || own->creation_index < 0) {
      o.indexed = false;
    } else if (r.creation_index < own->creation_index) {
      ++o.rank;
    }
    if (r.group_index != own->group_index) {
      o.one_group = false;
    }
  }
  return o;
}

/// Number of twins the analysis gives *sub_rid*, itself included; zero when
/// *sub_rid* is not a registered subscription RID.
std::size_t analyzed_twins(int sub_rid, const rcl_node_t * node)
{
  const auto o = twin_order(sub_rid, node);
  return o ? o->twins : 0;
}

/// Rank of subscription reaction *sub_rid* among its twins at startup.
///
/// The analyzer gives every subscription RID a creation index (its position
/// among the node's subscriptions, in creation order) and a callback group
/// index. A callback group lists its subscriptions in creation order, the same
/// rule match_handles() relies on, so within one group the twin with the
/// k-th smallest creation index is the k-th handle the group lists. The rank
/// is that k. It is defined only when every twin RID has a creation index,
/// all twins share one analyzed group, the node's matching handles sit in one
/// callback group (*handle_groups* == 1) and there are as many twin RIDs as
/// handles (*handles*). Otherwise the result is empty and the caller refuses
/// instead of guessing. Twins in different groups are not ordered by group
/// listing, see handle_matching.hpp.
std::optional<std::size_t> twin_rank(
  int sub_rid, const rcl_node_t * node, std::size_t handles, std::size_t handle_groups)
{
  const auto o = twin_order(sub_rid, node);
  if (!o || !o->indexed || !o->one_group || handle_groups != 1 || o->twins != handles) {
    return std::nullopt;
  }
  return o->rank;
}

/// The creation rank of the edge's subscription among its twins, the
/// reader the publication gate deepens. A lone subscription is rank 0. Without
/// a creation index for every twin the rank is unknown: no reader is deepened
/// and startup refuses the edge.
std::optional<size_t> edge_sub_rank(const CorrEdgeSpec & spec, const rcl_node_t * node)
{
  const auto o = twin_order(spec.sub_rid, node);
  if (!o || (!o->indexed && o->twins > 1)) {
    return std::nullopt;
  }
  return o->rank;
}
}  // namespace corr_rt_detail

void register_corr_edge(CorrEdgeSpec spec)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (spec.edge_id < 0) {
    return;
  }
  if (st.edges.size() <= static_cast<size_t>(spec.edge_id)) {
    st.edges.resize(spec.edge_id + 1);
  }
  st.edges[spec.edge_id].spec = std::move(spec);
}

std::vector<CorrEdgeSpec> registered_corr_edges()
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  std::vector<CorrEdgeSpec> out;
  out.reserve(st.edges.size());
  for (const auto & e : st.edges) {
    out.push_back(e.spec);
  }
  return out;
}

void set_corr_edge_deferred(int edge_id)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (edge_id >= 0 && static_cast<size_t>(edge_id) < st.edges.size()) {
    st.edges[edge_id].spec.deferred = true;
  }
}

void set_corr_edge_same_tag(int edge_id)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (edge_id >= 0 && static_cast<size_t>(edge_id) < st.edges.size()) {
    st.edges[edge_id].spec.same_tag = true;
  }
}

void set_corr_edge_tardy_drop(int edge_id)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (edge_id >= 0 && static_cast<size_t>(edge_id) < st.edges.size()) {
    st.edges[edge_id].spec.tardy_drop = true;
  }
}

void set_corr_edge_zero_link(int edge_id)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (edge_id >= 0 && static_cast<size_t>(edge_id) < st.edges.size()) {
    st.edges[edge_id].spec.zero_link = true;
  }
}

void set_corr_edge_control_stop(int edge_id)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (edge_id >= 0 && static_cast<size_t>(edge_id) < st.edges.size()) {
    st.edges[edge_id].spec.control_stop = true;
  }
}

void set_corr_edge_fan_in(int edge_id, int lead, uint32_t rank)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (edge_id >= 0 && static_cast<size_t>(edge_id) < st.edges.size()) {
    st.edges[edge_id].spec.group_lead = lead;
    st.edges[edge_id].spec.fan_in_rank = rank;
  }
}

void register_corr_legacy_edge(
  const std::string & topic, const std::string & pub_key, const std::string & sub_key,
  const std::string & reason, const std::string & sub_topic,
  const std::string & sub_reliability, int sub_depth)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  st.legacy.push_back({topic, pub_key, sub_key, reason, sub_topic, sub_reliability, sub_depth});
}

void register_corr_legacy_ingress(
  const std::string & topic, const std::string & pub_key, const std::string & sub_key,
  const std::string & reason, const std::string & sub_topic,
  const std::string & sub_reliability, int sub_depth)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  st.legacy.push_back(
    {topic, pub_key, sub_key, reason, sub_topic, sub_reliability, sub_depth, true});
}

void register_publisher_qos(
  const std::string & key, const std::string & topic, const std::string & reliability)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  st.publisher_qos.push_back({key, topic, reliability});
}

namespace corr_rt
{

std::vector<std::string> ros_node_names(const std::string & key)
{
  std::vector<std::string> names;
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  for (const auto & [node, node_key] : st.construct_nodes) {
    if (node_key != key) {
      continue;
    }
    const char * fqn = rcl_node_get_fully_qualified_name(static_cast<const rcl_node_t *>(node));
    if (fqn != nullptr) {
      names.emplace_back(fqn);
    }
  }
  std::sort(names.begin(), names.end());
  return names;
}

corr::Table & table() {return *state().table;}

size_t admitted_edge_count()
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  return st.edges.size();
}

void announce_test_hooks();  // defined with the hooks below
/// The RCLLF_TEST_XCORR_DROP_COMPLETE hook, false when compiled out.
bool drop_complete_for_test(uint32_t edge, uint64_t seq);

/// The publisher side of a cross-federate edge. The subscriber, its
/// reader depth and its ingress run in the peer federate.
std::optional<StartupFailure> startup_egress(
  EdgeRt & e, const std::string & what, const NodeResolver & resolve)
{
  State & st = state();
  const int id = e.spec.edge_id;
  auto fail = [id](const std::string & c, const std::string & d) {
      return std::optional<StartupFailure>(StartupFailure{id, c, d});
    };
  if (e.spec.sub_rid >= 0) {
    return fail("subscriber_rid", "an egress edge has a subscription RID " + what);
  }
  auto pub_node = resolve(e.spec.pub_key);
  if (!pub_node) {
    return fail("endpoint", "node not loaded " + what);
  }
  e.node = pub_node;
  if (pub_node->get_use_intra_process_default()) {
    return fail("intra_process", "use_intra_process_comms is on " + what);
  }
  e.resolved = resolve_for(pub_node, e.spec.pub_topic);
  if (e.resolved.empty()) {
    return fail("endpoint", "cannot resolve '" + e.spec.pub_topic + "' " + what);
  }
  const std::string pub_fqn = pub_node->get_fully_qualified_name();
  const auto pubs = publishers_of(pub_fqn, e.resolved, e.spec);
  // A lifecycle node may create its publisher after startup.
  if (pubs.size() > 1 || (pubs.empty() && !e.spec.pub_rebind)) {
    return fail(
      "endpoint", std::to_string(pubs.size()) + " publishers of " + pub_fqn + " on '" +
      e.resolved + "' " + what);
  }
  if (!pubs.empty() && !pubs.front().volatile_durability) {
    return fail("durability", "the publisher is not VOLATILE " + what);
  }
  if (!pubs.empty()) {
    bind_slot(*pubs.front().slot, static_cast<uint32_t>(id), e.spec.pub_rids);
  }
  // T_e of the edge sets the default publisher lag bound L_e = 2 T_e (R1-1).
  const int64_t timeout_ns = e.spec.timeout_ns >= 0 ? e.spec.timeout_ns :
    take_timeout_ms_env().value_or(100) * 1000000;
  st.table->add_edge(
    static_cast<uint32_t>(id), 0, e.spec.delay_ns, timeout_ns, e.spec.max_lag_ns,
    e.spec.burst, 0, 0, corr::Role::EGRESS);
  // Generation sets it on a centralized d = 0 link (no `after`); the stop
  // accounting then counts a message of the stop tag as delivered.
  if (e.spec.zero_link && !st.table->set_zero_link(static_cast<uint32_t>(id))) {
    return fail("zero_link", "a zero-delay link needs d = 0 " + what);
  }
  RCLCPP_INFO(
    corr_logger(),
    "rcllf corr: admitted egress edge %d (global %d) %s -> %s on '%s' (d = %lld ns, L = %lld ns)",
    id, e.spec.global_id, e.spec.pub_key.c_str(), e.spec.peer_node.c_str(), e.resolved.c_str(),
    static_cast<long long>(e.spec.delay_ns),  // NOLINT(runtime/int)
    static_cast<long long>(st.table->max_lag_ns(static_cast<uint32_t>(id))));  // NOLINT
  return std::nullopt;
}

namespace
{

// The startup QoS hazards on a reader's effective QoS (after scenario
// overlays and ROS parameters). A line fires only where the effective value
// differs from what the analysis saw, since lf-generate already reported the
// analyzed one. Both are warnings, as in the static check, and never refuse.
bool startup_h001(bool best_effort, const std::string & analyzed)
{
  return best_effort && analyzed != "best_effort";
}

bool startup_h002(bool keep_last, size_t depth, int analyzed)
{
  return keep_last && depth == 1 && analyzed != 1;
}

std::string analyzed_reliability_text(const std::string & r)
{
  return r.empty() ? std::string("no reliability") : "'" + r + "'";
}

/// The name of an rmw reliability policy the user asked for, as
/// the admitted line reports it. Only an explicit RELIABLE counts as reliable.
const char * reliability_policy_text(int policy)
{
  switch (policy) {
    case RMW_QOS_POLICY_RELIABILITY_RELIABLE: return "reliable";
    case RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT: return "best effort";
    case RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT: return "system default";
    case RMW_QOS_POLICY_RELIABILITY_BEST_AVAILABLE: return "best available";
    default: return "unknown";
  }
}

std::string analyzed_depth_text(int d)
{
  return d < 0 ? std::string("no depth") : "depth " + std::to_string(d);
}

/// RCLLF-H002 on every reader of a legacy edge. A subscribing node
/// that is not in this process (another federate) is checked by its own
/// process, so it is skipped here. The readers of one node on one topic are
/// checked once, against what the analysis saw on any of them: twin
/// subscriptions cannot be told apart by topic name. RCLLF-H001 is checked
/// per subscription at bind time instead (check_subscription_qos).
void check_legacy_qos(
  const LegacyEdge & l, const std::vector<LegacyEdge> & all, const NodeResolver & resolve,
  std::set<std::pair<std::string, std::string>> & checked)
{
  auto node = resolve(l.sub_key);
  if (!node) {
    return;
  }
  auto topic_of = [&](const LegacyEdge & e) {
      return resolve_for(node, e.sub_topic.empty() ? e.topic : e.sub_topic);
    };
  const std::string want = topic_of(l);
  if (want.empty() || !checked.insert({l.sub_key, want}).second) {
    return;
  }
  int analyzed_depth = l.sub_depth;
  for (const auto & m : all) {
    if (m.sub_key == l.sub_key && topic_of(m) == want && m.sub_depth == 1) {
      analyzed_depth = 1;
    }
  }
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  node->for_each_callback_group([&](rclcpp::CallbackGroup::SharedPtr group) {
      group->find_subscription_ptrs_if([&](const rclcpp::SubscriptionBase::SharedPtr & sp) {
        if (want == sp->get_topic_name()) {
          subs.push_back(sp);
        }
        return false;
      });
    });
  for (const auto & sp : subs) {
    const rclcpp::QoS q = sp->get_actual_qos();
    if (startup_h002(
        q.history() == rclcpp::HistoryPolicy::KeepLast, q.depth(), analyzed_depth))
    {
      RCLCPP_WARN(
        corr_logger(),
        "rcllf corr: RCLLF-H002 legacy edge %s -> %s on '%s': the reader of node '%s' keeps "
        "depth 1, the analysis saw %s. A burst of publishes between two reactions keeps only "
        "the most recent sample; deepen the subscription or analyze the effective QoS",
        l.pub_key.c_str(), l.sub_key.c_str(), want.c_str(), node->get_fully_qualified_name(),
        analyzed_depth_text(analyzed_depth).c_str());
    }
  }
}

/// RCLLF-H000 on the effective reliability of every publisher handle
/// whose node and topic carry an analyzed publisher without a reliability.
/// Twin publishers of one node on one topic cannot be told apart, so with a
/// mix of known and unknown rows every handle of the pair is logged and the
/// line counts the unknown ones. A pair with no handle at startup (created
/// later, for example by a lifecycle transition) gets one line saying so.
/// The node's own rcl and rclcpp publishers (/rosout, /parameter_events,
/// lifecycle and action topics) are never taken for an analyzed one.
void check_publisher_qos(const std::vector<PublisherQos> & rows, const NodeResolver & resolve)
{
  State & st = state();
  std::map<std::pair<std::string, std::string>, std::pair<size_t, size_t>> pairs;
  for (const auto & r : rows) {
    auto & n = pairs[{r.key, r.topic}];
    ++n.first;
    n.second += r.reliability.empty() ? 1 : 0;
  }
  for (const auto & [kt, n] : pairs) {
    if (n.second == 0) {
      continue;
    }
    auto node = resolve(kt.first);
    if (!node) {
      continue;
    }
    const std::string fqn = node->get_fully_qualified_name();
    const std::string resolved = resolve_for(node, kt.second);
    std::vector<std::shared_ptr<Slot>> slots;
    {
      std::lock_guard<std::mutex> lk(st.reg_mu);
      for (const auto & kv : st.slots) {
        slots.push_back(kv.second);
      }
    }
    // The gate writes the slot fields under slot->m, never under reg_mu.
    std::vector<bool> best_effort;
    for (const auto & s : slots) {
      std::lock_guard<std::mutex> lk(s->m);
      if (!s->internal && s->node_fqn == fqn && s->topic == resolved) {
        best_effort.push_back(s->best_effort);
      }
    }
    const std::string which = n.first == 1 ? std::string("the analysis saw no reliability") :
      "the analysis saw no reliability on " + std::to_string(n.second) + " of the " +
      std::to_string(n.first) + " publishers of the node on this topic";
    if (best_effort.empty()) {
      RCLCPP_INFO(
        corr_logger(),
        "rcllf corr: RCLLF-H000 publisher of node '%s' on '%s': %s, and no such publisher exists "
        "at startup, so its effective reliability is not checked", fqn.c_str(),
        resolved.c_str(), which.c_str());
    }
    for (bool be : best_effort) {
      RCLCPP_INFO(
        corr_logger(),
        "rcllf corr: RCLLF-H000 publisher of node '%s' on '%s': %s, the publisher runs %s",
        fqn.c_str(), resolved.c_str(), which.c_str(), be ? "best effort" : "reliable");
    }
  }
}

}  // namespace

/// RCLLF_ADMITTED_READER_RELIABLE=1 keeps the user's RELIABLE reader on
/// an admitted edge (comparison runs); the default makes it best effort.
bool keep_admitted_reader_reliable()
{
  const char * keep = std::getenv("RCLLF_ADMITTED_READER_RELIABLE");
  return keep != nullptr && std::strcmp(keep, "1") == 0;
}

void check_subscription_qos(const RidEntry & entry, const rclcpp::SubscriptionBase & sub)
{
  State & st = state();
  const std::string resolved = sub.get_topic_name();
  std::vector<std::string> pubs;
  std::string legacy_pubs;
  bool admitted_reader = false;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    for (const auto & e : st.edges) {
      admitted_reader = admitted_reader ||
        (!e.spec.pub_key.empty() && e.spec.role != CorrEdgeRole::kEgress &&
        e.spec.sub_rid == entry.reaction_id);
    }
    for (const auto & l : st.legacy) {
      const std::string & t = l.sub_topic.empty() ? l.topic : l.sub_topic;
      // Twins read one publisher through a row each, it is named once.
      if (l.sub_key == entry.node_class && (t == entry.topic || t == resolved) &&
        std::find(pubs.begin(), pubs.end(), l.pub_key) == pubs.end())
      {
        pubs.push_back(l.pub_key);
      }
    }
  }
  for (const auto & p : pubs) {
    legacy_pubs += (legacy_pubs.empty() ? "" : ", ") + p;
  }
  const bool best_effort =
    sub.get_actual_qos().reliability() == rclcpp::ReliabilityPolicy::BestEffort;
  if (entry.sub_reliability.empty()) {
    RCLCPP_INFO(
      corr_logger(),
      "rcllf corr: RCLLF-H000 subscription RID %d (%s::%s) on '%s': the analysis saw no "
      "reliability, the subscription runs %s", entry.reaction_id,
      entry.node_class.c_str(), entry.callback_name.c_str(), resolved.c_str(),
      best_effort ? "best effort" : "reliable");
  }
  // An admitted reader gets its RCLLF-H001 line from startup(), naming the edge.
  if (admitted_reader || !startup_h001(best_effort, entry.sub_reliability)) {
    return;
  }
  const std::string where = legacy_pubs.empty() ?
    std::string("It is no edge's reader (an input from outside the analyzed graph), so DDS may "
    "drop a sample unseen") :
    "It reads the legacy edge from " + legacy_pubs + ", which reports a sample DDS drops only "
    "when a later take of an unfiltered reader sees the gap, never a trailing one";
  RCLCPP_WARN(
    corr_logger(),
    "rcllf corr: RCLLF-H001 subscription RID %d (%s::%s) on '%s' runs best effort, the "
    "analysis saw %s. %s; make the subscription reliable or analyze the effective QoS",
    entry.reaction_id, entry.node_class.c_str(), entry.callback_name.c_str(), resolved.c_str(),
    analyzed_reliability_text(entry.sub_reliability).c_str(), where.c_str());
}

namespace
{
/// The readers this writer has matched, 0 once it is gone.
/// reg_mu is held across the count, as in publisher_match_counts.
size_t writer_match_count(const std::shared_ptr<Slot> & slot)
{
  if (!slot) {
    return 0;
  }
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  for (const auto & kv : st.slots) {
    if (kv.second != slot) {
      continue;
    }
    size_t n = 0;
    if (rcl_publisher_get_subscription_count(
        static_cast<const rcl_publisher_t *>(kv.first), &n) != RCL_RET_OK)
    {
      rcl_reset_error();
      n = 0;
    }
    return n;
  }
  return 0;
}

/// Whether this writer and `reader` (of
/// `reader_node`) are proven matched to each other (pair_match::check).
/// Unknown (nullopt) once either is gone. reg_mu is held as in
/// writer_match_count.
pair_match::Verdict writer_pair_match(
  const std::shared_ptr<Slot> & slot, const std::shared_ptr<rclcpp::SubscriptionBase> & reader,
  const std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> & reader_node)
{
  if (!slot || !reader || !reader_node) {
    return {std::nullopt, "the writer, the reader or the reader's node is gone"};
  }
  const auto ctx = reader_node->get_context();
  const rcl_context_t * reader_ctx = ctx ? ctx->get_rcl_context().get() : nullptr;
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  for (const auto & kv : st.slots) {
    if (kv.second == slot) {
      return pair_match::check(
        static_cast<const rcl_publisher_t *>(kv.first), reader->get_subscription_handle().get(),
        reader_node->get_rcl_node_handle(), reader_ctx,
        &reader->get_message_type_support_handle(), reader->get_topic_name());
    }
  }
  return {std::nullopt, "the writer is no longer registered"};
}

/// ROS2_LF_DISCOVERY_TIMEOUT_MS as runtime.cpp's discovery_timeout_ms reads
/// it (default 5000). A value <= 0 makes the local match one check.
int64_t local_discovery_timeout_ms()
{
  int64_t timeout_ms = 5000;
  if (const char * t = std::getenv("ROS2_LF_DISCOVERY_TIMEOUT_MS")) {
    try {
      timeout_ms = std::stoll(t);
    } catch (...) {
    }
  }
  return timeout_ms;
}
}  // namespace

std::optional<StartupFailure> startup(const NodeResolver & resolve)
{
  State & st = state();
  std::vector<EdgeRt> edges;
  std::vector<LegacyEdge> legacy;
  std::vector<PublisherQos> publisher_qos;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    edges = st.edges;
    legacy = st.legacy;
    publisher_qos = st.publisher_qos;
  }
  check_publisher_qos(publisher_qos, resolve);
  std::set<std::pair<std::string, std::string>> qos_checked;
  size_t listed = 0;
  for (const auto & l : legacy) {
    if (!l.ingress) {
      ++listed;
      RCLCPP_INFO(
        corr_logger(), "rcllf corr: legacy edge %s %s -> %s: %s", l.topic.c_str(),
        l.pub_key.c_str(), l.sub_key.c_str(), l.reason.c_str());
    }
    check_legacy_qos(l, legacy, resolve, qos_checked);
  }
  if (edges.empty()) {
    return std::nullopt;
  }
  auto fail = [](int e, const std::string & c, const std::string & d) {
      return std::optional<StartupFailure>(StartupFailure{e, c, d});
    };
  // D1.1: RMW identity. D1.2: publication mode by configuration.
  const char * rmw_id = rmw_get_implementation_identifier();
  if (rmw_id == nullptr || std::strcmp(rmw_id, "rmw_fastrtps_cpp") != 0) {
    return fail(
      0, "rmw_implementation", std::string("'") + (rmw_id ? rmw_id : "?") +
      "' is not rmw_fastrtps_cpp");
  }
  if (const char * m = std::getenv("RMW_FASTRTPS_PUBLICATION_MODE")) {
    if (std::strcmp(m, "SYNCHRONOUS") != 0) {
      return fail(0, "publication_mode", std::string("RMW_FASTRTPS_PUBLICATION_MODE=") + m);
    }
  }
  for (const char * var :
    {"FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
      "RMW_FASTRTPS_USE_QOS_FROM_XML"})
  {
    if (const char * v = std::getenv(var)) {
      return fail(0, "xml_profile", std::string(var) + "=" + v);
    }
  }
  for (const char * f : {"DEFAULT_FASTRTPS_PROFILES.xml", "DEFAULT_FASTDDS_PROFILES.xml"}) {
    if (access(f, F_OK) == 0) {
      return fail(0, "xml_profile", std::string(f) + " in the working directory");
    }
  }
  // D1.5: the gate preempts every gated symbol.
  using SymFn = void * (*)(const char *);
  auto gate_symbol = reinterpret_cast<SymFn>(dlsym(RTLD_DEFAULT, "rcllf_gate_symbol"));
  if (gate_symbol == nullptr) {
    return fail(0, "gate_self_check", "publication_gate.cpp is not linked into the executable");
  }
  for (const char * sym :
    {"rcl_publish", "rcl_publish_serialized_message", "rcl_publish_loaned_message",
      "rcl_publisher_fini", "rcl_publisher_init", "rcl_subscription_init", "rcl_node_init",
      "rcl_node_fini"})
  {
    if (dlsym(RTLD_DEFAULT, sym) != gate_symbol(sym)) {
      return fail(0, "gate_self_check", std::string("gate not on the ") + sym + " path");
    }
  }
  announce_test_hooks();
#ifdef RCLLF_CORR_TEST_HOOKS
  // These three older hooks inject faults, so like the edge hooks they
  // exist only in a -DRCLLF_CORR_TEST_HOOKS=ON build; an ordinary build logs
  // that a set one is compiled out (announce_test_hooks).
  if (const char * d = std::getenv("RCLLF_TEST_CORR_DROP_TOKEN")) {
    st.table->set_drop_token_for_test(std::strtoull(d, nullptr, 10));
  }
  if (const char * d = std::getenv("RCLLF_TEST_CORR_DROP_SAMPLE")) {
    // "<ordinal>" drops on edge 0, "<edge>:<ordinal>" on that edge. The
    // table applies it on the member it resolves the sample to.
    const char * colon = std::strchr(d, ':');
    st.table->set_drop_sample_for_test(
      colon ? static_cast<uint32_t>(std::strtoul(d, nullptr, 10)) : 0,
      std::strtoull(colon ? colon + 1 : d, nullptr, 10));
  }
  // lag test hook: "<ordinal>:<ms>" sleeps before the completion
  // measurement of the drain that pops `ordinal` and leaves every carrier empty.
  if (const char * d = std::getenv("RCLLF_TEST_CORR_DRAIN_DELAY")) {
    char * rest = nullptr;
    st.drain_delay_ordinal = std::strtoull(d, &rest, 10);
    st.drain_delay_ms = (rest != nullptr && *rest == ':') ? std::strtoll(rest + 1, nullptr, 10) : 0;
  }
#endif  // RCLLF_CORR_TEST_HOOKS
  // The members of a fan-in group fill one reader, so their bursts add
  // up. The group's reader is admitted once, on its lead, after every member
  // joined the group, so ingress routes each sample by its writer from the
  // first take on.
  std::map<int, uint64_t> group_burst;
  for (const auto & e : edges) {
    if (e.spec.group_lead >= 0) {
      group_burst[e.spec.group_lead] += e.spec.burst;
    }
  }
  std::vector<std::pair<int, rclcpp::SubscriptionBase::SharedPtr>> group_readers;
  // The local_now edges whose reader and writer must match
  // before tag 0, and the first such edge, for the failure.
  std::vector<match_warmup::LocalEdge> local_edges;
  int first_local = -1;

  for (auto & e : edges) {
    const int id = e.spec.edge_id;
    const std::string what = "(" + e.spec.pub_key + " -> " + e.spec.sub_key + " on '" +
      e.spec.sub_topic + "')";
    // An egress edge has only its publisher here, an ingress edge only
    // its subscriber. The other end is checked by its own federate.
    const bool egress = e.spec.role == CorrEdgeRole::kEgress;
    const bool ingress = e.spec.role == CorrEdgeRole::kIngress;
    if (ingress) {
      if (!e.spec.pub_rids.empty()) {
        return fail(id, "publisher_rids", "an ingress edge has publishing RIDs " + what);
      }
    } else {
      std::set<int> rids(e.spec.pub_rids.begin(), e.spec.pub_rids.end());
      if (rids.empty() || rids.size() != e.spec.pub_rids.size()) {
        return fail(
          id, "publisher_rids",
          std::to_string(e.spec.pub_rids.size()) + " publishing RIDs, " +
          std::to_string(rids.size()) + " distinct " + what);
      }
    }
    if (egress && e.spec.deferred) {
      // The deferred join belongs to the ingress row of the subscriber's
      // federate, generation never sets it on the publisher's egress row.
      return fail(id, "join_deferred", "'join: deferred' on an egress edge " + what);
    }
    if (egress) {
      auto f = startup_egress(e, what, resolve);
      if (f) {
        return f;
      }
      continue;
    }
    auto sub_node = resolve(e.spec.sub_key);
    auto pub_node = ingress ? sub_node : resolve(e.spec.pub_key);
    if (!sub_node || !pub_node) {
      return fail(id, "endpoint", "node not loaded " + what);
    }
    // D1.3: intra-process off on both nodes.
    if (sub_node->get_use_intra_process_default() || pub_node->get_use_intra_process_default()) {
      return fail(id, "intra_process", "use_intra_process_comms is on " + what);
    }
    // Review m3: resolve the node-local name the way rcl does for this node
    // (namespace expansion and remaps) and compare exactly.
    const std::string want = resolve_for(sub_node, e.spec.sub_topic);
    if (want.empty()) {
      return fail(id, "endpoint", "cannot resolve '" + e.spec.sub_topic + "' " + what);
    }
    // A lifecycle subscription made or reset in a hook is a deferred
    // binding. Its reader is checked and admitted when its RID binds it
    // (on_subscription_bound), each new reader again.
    const bool deferred = e.spec.sub_rebind;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
    std::set<const rclcpp::CallbackGroup *> sub_groups;
    if (!deferred) {
      sub_node->for_each_callback_group([&](rclcpp::CallbackGroup::SharedPtr group) {
          group->find_subscription_ptrs_if([&](const rclcpp::SubscriptionBase::SharedPtr & sp) {
            if (want == sp->get_topic_name()) {
              subs.push_back(sp);
              sub_groups.insert(group.get());
            }
            return false;
        });
      });
    }
    // Twin subscriptions on one topic get one edge
    // each. This runs before ros2_lf_bind_node, so the handle table is still
    // empty, and the edge's subscription handle is picked by twin_rank().
    // The analyzed twin count must equal the run-time match count even when
    // one subscription matches, or every twin edge would take that handle.
    const rcl_node_t * sub_rcl = sub_node->get_rcl_node_handle();
    const std::size_t analyzed = analyzed_twins(e.spec.sub_rid, sub_rcl);
    if (!deferred && (subs.size() > 1 || analyzed > 1)) {
      if (analyzed != subs.size()) {
        return fail(
          id, "endpoint", "the analysis found " + std::to_string(analyzed) +
          " subscriptions of the node on this topic and " + std::to_string(subs.size()) +
          " match at run time " + what);
      }
      const auto rank = twin_rank(e.spec.sub_rid, sub_rcl, subs.size(), sub_groups.size());
      if (!rank) {
        return fail(
          id, "endpoint", std::to_string(subs.size()) +
          " subscriptions match and the twin's creation index does not single one out " + what);
      }
      subs = {subs[*rank]};
    }
    if (!deferred && subs.size() != 1) {
      return fail(
        id, "endpoint", std::to_string(subs.size()) + " subscriptions match " + what);
    }
    e.sub = deferred ? nullptr : subs.front();
    e.resolved = deferred ? want : e.sub->get_topic_name();
    e.node = sub_node;
    // Review m4: an intra-process subscription gets its messages from the
    // intra-process manager, never from the DDS reader ingress takes from.
    if (!deferred && e.sub->get_intra_process_waitable() != nullptr) {
      return fail(id, "intra_process", "the subscription uses intra-process delivery " + what);
    }
    const std::string pub_fqn = pub_node->get_fully_qualified_name();
    std::vector<PubView> pubs;
    if (!ingress) {
      pubs = publishers_of(pub_fqn, e.resolved, e.spec);
    }
    // A lifecycle node may create its publisher after startup.
    if (!ingress && (pubs.size() > 1 || (pubs.empty() && !e.spec.pub_rebind))) {
      return fail(
        id, "endpoint", std::to_string(pubs.size()) + " publishers of " + pub_fqn + " on '" +
        e.resolved + "' " + what);
    }
    // D1.4: VOLATILE on both endpoints (R10).
    if ((!pubs.empty() && !pubs.front().volatile_durability) ||
      (!deferred && e.sub->get_actual_qos().durability() != rclcpp::DurabilityPolicy::Volatile))
    {
      return fail(id, "durability", "an endpoint is not VOLATILE " + what);
    }
    // The reader depth DDS actually gave (rcl_subscription_get_actual_qos),
    // against the user's request. Below kRetainPerEdge a writer that publishes
    // again before ingress takes overwrites a sample in DDS, so startup refuses.
    const rclcpp::QoS actual = deferred ? rclcpp::QoS(1) : e.sub->get_actual_qos();
    const bool keep_last = !deferred && actual.history() == rclcpp::HistoryPolicy::KeepLast;
    size_t user_depth = actual.depth();
    size_t want_depth = 0;
    // The reliability the user asked for; the binding made the reader
    // best effort when `relaxed` holds the user's value. Only an explicit
    // RELIABLE counts as reliable for RCLLF-H001 (review): SYSTEM_DEFAULT or
    // an unknown policy is reported by name, never as "user reliable".
    bool user_best_effort = actual.reliability() == rclcpp::ReliabilityPolicy::BestEffort;
    bool relaxed = false;
    int user_reliability = RMW_QOS_POLICY_RELIABILITY_UNKNOWN;
    std::optional<size_t> rank;
    {
      std::lock_guard<std::mutex> lk(st.reg_mu);
      rank = edge_sub_rank(e.spec, sub_node->get_rcl_node_handle());
      auto it = rank ? st.deepened.find({e.spec.sub_key, e.resolved, *rank}) : st.deepened.end();
      if (it != st.deepened.end()) {
        user_depth = it->second;
      }
      auto rit = rank ? st.relaxed.find({e.spec.sub_key, e.resolved, *rank}) : st.relaxed.end();
      if (rit != st.relaxed.end()) {
        relaxed = true;
        user_reliability = rit->second;
        user_best_effort = user_reliability != RMW_QOS_POLICY_RELIABILITY_RELIABLE;
      }
      want_depth = edge_reader_depth(e.spec, st.reader_depth);
    }
    if (!rank) {
      RCLCPP_FATAL(
        corr_logger(),
        "rcllf corr: edge %d subscription RID %d of node '%s' (%s) on '%s' has no creation "
        "index in the RID table, so rcllf cannot tell which of the node's subscriptions on the "
        "topic the edge names and deepens none; regenerate with colcon lf-generate. Refusing "
        "to start",
        id, e.spec.sub_rid, sub_node->get_fully_qualified_name(), e.spec.sub_key.c_str(),
        e.resolved.c_str());
      return fail(id, "creation_index", "no creation index for subscription RID " +
               std::to_string(e.spec.sub_rid) + " " + what);
    }
    if (keep_last && actual.depth() < want_depth) {
      RCLCPP_FATAL(
        corr_logger(),
        "rcllf corr: edge %d reader of node '%s' (%s) on '%s' keeps %zu sample(s), fewer than "
        "%zu: a writer that publishes again before ingress takes would overwrite the earlier "
        "sample, which then ends LOST. The subscription was created outside the node's "
        "construction scope and its node; refusing to start",
        id, sub_node->get_fully_qualified_name(), e.spec.sub_key.c_str(), e.resolved.c_str(),
        actual.depth(), want_depth);
      return fail(
        id, "reader_depth", "reader depth " + std::to_string(actual.depth()) + " below " +
        std::to_string(want_depth) + " " + what);
    }
    // The reader of a cross-federate (ingress) edge must run best
    // effort. rcllf_gate_sub_qos relaxes a reader a construction scope
    // created; one created elsewhere keeps the user's RELIABLE, under which
    // one lost sample withholds every later sample behind the sequence gap
    // for the writer's history depth. A same-federate edge keeps the user's
    // reliability: its loss never blocks a join across the federation link,
    // so DDS retransmission still buys it something.
    if (ingress && !deferred && !relaxed && !keep_admitted_reader_reliable() &&
      actual.reliability() == rclcpp::ReliabilityPolicy::Reliable)
    {
      RCLCPP_FATAL(
        corr_logger(),
        "rcllf corr: ingress edge %d reader of node '%s' (%s) on '%s' runs RELIABLE: one lost "
        "sample would withhold every later sample behind the gap until the writer's history "
        "evicts it. The subscription was created outside the node's "
        "construction scope and its node; RCLLF_ADMITTED_READER_RELIABLE=1 keeps it; refusing "
        "to start",
        id, sub_node->get_fully_qualified_name(), e.spec.sub_key.c_str(), e.resolved.c_str());
      return fail(id, "reader_reliability", "reader RELIABLE outside a construction scope " + what);
    }
    // One invocation's burst must fit the reader (lf-generate refuses it
    // too, so only a hand-written or stale registration reaches this).
    const bool grouped = e.spec.group_lead >= 0;
    const uint64_t burst = grouped ? group_burst[e.spec.group_lead] : e.spec.burst;
    if (want_depth > 0 && burst > want_depth) {
      return fail(
        id, "reader_depth", std::string(grouped ? "fan-in group burst " : "burst ") +
        std::to_string(burst) + " above reader depth " + std::to_string(want_depth) + " " + what);
    }
    if (!pubs.empty()) {
      bind_slot(*pubs.front().slot, static_cast<uint32_t>(id), e.spec.pub_rids);
    }
    // T_e of the edge. Until S2 fills the spec it is the take
    // timeout the subscription's dispatch already uses.
    int64_t timeout_ns = e.spec.timeout_ns;
    if (timeout_ns < 0) {
      int64_t ms = 100;
      if (e.spec.sub_rid >= 0 && static_cast<size_t>(e.spec.sub_rid) < g_handle_table.size()) {
        ms = g_handle_table[e.spec.sub_rid].take_timeout_ms;
      }
      timeout_ns = take_timeout_ms_env().value_or(ms) * 1000000;
    }
    st.table->add_edge(
      static_cast<uint32_t>(id), static_cast<uint32_t>(e.spec.sub_rid), e.spec.delay_ns,
      timeout_ns, e.spec.max_lag_ns, e.spec.burst, e.spec.retain, e.spec.carrier,
      ingress ? corr::Role::INGRESS : corr::Role::LOCAL);
    if (grouped) {
      // The lead is the group's lowest edge id, so it is registered
      // first. Every member names the lead's subscription.
      const int lead = e.spec.group_lead;
      const CorrEdgeSpec * ls =
        static_cast<size_t>(lead) < edges.size() ? &edges[lead].spec : nullptr;
      std::string why;
      if (deferred) {
        why = "a fan-in group member's reader is made in a lifecycle hook";
      } else if (ls == nullptr || ls->group_lead != lead || ls->sub_key != e.spec.sub_key ||
        ls->sub_rid != e.spec.sub_rid || ls->sub_topic != e.spec.sub_topic)
      {
        why = "fan-in group " + std::to_string(lead) + ": edge " + std::to_string(id) +
          " does not name the lead's subscription";
      } else {
        st.table->set_fan_in(
          static_cast<uint32_t>(id), static_cast<uint32_t>(lead), e.spec.fan_in_rank, &why);
      }
      if (!why.empty()) {
        return fail(id, "fan_in", why + " " + what);
      }
    }
    if (deferred) {
      st.table->set_sub_rebind(static_cast<uint32_t>(id));
    }
    if (!ingress && !deferred) {
      // Writer and reader share this process, and a SYNCHRONOUS
      // publish puts the sample in the reader before rcl_publish returns. The
      // publication takes it there (rcllf_gate_post), so the edge is decided
      // when the publish returns and has no cutoff. A self edge is one.
      st.table->set_local_now(static_cast<uint32_t>(id));
      if (!pubs.empty()) {
        // A lifecycle writer made after startup is not waited for here.
        // pubs.front() is the edge's only writer: more than one publisher of
        // the node on the topic refused startup above ("endpoint"), and a
        // second writer into the same reader is an edge of its own (a fan-in
        // member) with its own entry here.
        std::weak_ptr<rclcpp::SubscriptionBase> reader = e.sub;
        std::weak_ptr<Slot> writer = pubs.front().slot;
        local_edges.push_back(
          {e.resolved, e.sub.get(), pubs.front().slot.get(),
            [reader]() {
              auto r = reader.lock();
              return r ? r->get_publisher_count() : size_t{0};
            },
            [writer]() {return writer_match_count(writer.lock());},
            [writer, reader, reader_node = e.node]() {
              return writer_pair_match(writer.lock(), reader.lock(), reader_node.lock());
            }});
        if (first_local < 0) {
          first_local = id;
        }
      }
      RCLCPP_INFO(
        corr_logger(), "rcllf corr: edge %d is local, decided when its publish returns, no "
        "cutoff", id);
    } else if (!ingress) {
      // A rebind reader's samples wait in DDS until its
      // admission, so the publish cannot take them. Today's cutoff path stays.
      RCLCPP_WARN(
        corr_logger(), "rcllf corr: edge %d is a local sub_rebind edge: it keeps the cutoff "
        "t + d + T and is not LF-faithful", id);
    }
    if (e.spec.deferred && !st.table->set_deferred(static_cast<uint32_t>(id))) {
      // Generation refuses these, a hand-written header must not turn
      // the opt-in silently into a blocking join.
      return fail(
        id, "join_deferred",
        "'join: deferred' on a local edge is not supported, a local edge is decided at "
        "publish " + what);
    }
    if (e.spec.same_tag && !st.table->set_same_tag(static_cast<uint32_t>(id))) {
      // Generation sets it on in-process d = 0 edges of two nodes only;
      // elsewhere the drain is woken a microstep later and the key would lie.
      return fail(
        id, "same_tag",
            "same-tag delivery needs an in-process d = 0 immediate-join edge of two nodes " + what);
    }
    if (ingress) {
      // The receiver judges under the declared bound on the offset of
      // the publisher's clock, which must stay below T_e.
      const XfedClockBound bound = xfed_clock_bound();
      const std::string problem = !bound.problem.empty() ? bound.problem :
        xfed_bound_problem(bound.eps_ns, timeout_ns);
      if (!problem.empty()) {
        return fail(id, "clock_bound", problem + " " + what);
      }
      st.table->set_clock_bound(static_cast<uint32_t>(id), bound.eps_ns);
      // A centralized d = 0 ingress runs over a plain zero-delay
      // federated connection (generation emits no `after`), so its records
      // arrive and release at the publication tag (t, m). A decentralized one
      // (tardy_drop) keeps `after 0` and (t, m + 1).
      if (e.spec.delay_ns == 0 && !e.spec.tardy_drop) {
        st.table->set_zero_link(static_cast<uint32_t>(id));
      }
      if (bound.declared) {
        RCLCPP_INFO(
          corr_logger(), "rcllf corr: ingress edge %d judges under clock bound eps = %lld ns",
          id, static_cast<long long>(bound.eps_ns));  // NOLINT
      }
    }
    if (deferred) {
      RCLCPP_INFO(
        corr_logger(),
        "rcllf corr: admitted %sedge %d %s -> %s on '%s' with a deferred reader: the lifecycle "
        "node makes or resets the subscription in a hook, each reader is checked when it is "
        "bound", ingress ? "ingress " : "", id, e.spec.pub_key.c_str(),
        e.spec.sub_key.c_str(), e.resolved.c_str());
      continue;
    }
    if (grouped) {
      if (e.spec.group_lead == id) {
        group_readers.emplace_back(id, e.sub);
      }
    } else if (!IngressRole::instance().admit_corr_subscription(static_cast<uint32_t>(id), e.sub)) {
      return fail(id, "ingress", "ingress could not admit the subscription " + what);
    }
    // RCLLF-H001 on the effective QoS. A scenario overlay or a ROS
    // parameter can make the reader best effort after the analysis saw
    // another reliability. H001 warns and never refuses (an analyzed
    // best-effort edge was already noted by lf-generate).
    if (startup_h001(user_best_effort, e.spec.sub_reliability)) {
      const std::string seen = analyzed_reliability_text(e.spec.sub_reliability);
      RCLCPP_WARN(
        corr_logger(),
        "rcllf corr: RCLLF-H001 admitted edge %d %s -> %s on '%s': the reader of node '%s' "
        "runs best effort, the analysis saw %s. DDS may drop a sample, which then ends as a "
        "missing outcome; make the subscription reliable or analyze the effective QoS",
        id, e.spec.pub_key.c_str(), e.spec.sub_key.c_str(), e.resolved.c_str(),
        sub_node->get_fully_qualified_name(), seen.c_str());
    }
    // RCLLF-H002 on the depth the user asked for. The binding deepened
    // the reader, so this warns like the static H002 on an admitted edge.
    if (startup_h002(keep_last, user_depth, e.spec.sub_depth)) {
      RCLCPP_WARN(
        corr_logger(),
        "rcllf corr: RCLLF-H002 admitted edge %d %s -> %s on '%s': the reader of node '%s' "
        "asks for depth 1, the analysis saw %s. rcllf keeps %zu sample(s) in the reader, a "
        "sample overwritten beyond that ends as a missing outcome; deepen the subscription or "
        "analyze the effective QoS",
        id, e.spec.pub_key.c_str(), e.spec.sub_key.c_str(), e.resolved.c_str(),
        sub_node->get_fully_qualified_name(), analyzed_depth_text(e.spec.sub_depth).c_str(),
        actual.depth());
    }
    const std::string depth_text = (keep_last ?
      "reader depth " + std::to_string(actual.depth()) + ", user " + std::to_string(user_depth) :
      std::string("reader keep all")) +
      (deferred ? "" : relaxed ?
      ", reader best effort, user " + std::string(reliability_policy_text(user_reliability)) :
      actual.reliability() == rclcpp::ReliabilityPolicy::BestEffort ? ", reader best effort" :
      ", reader reliable");
    RCLCPP_INFO(
      corr_logger(),
      "rcllf corr: admitted %sedge %d %s -> %s on '%s' (d = %lld ns, T = %lld ns, L = %lld ns, "
      "B = %u, retain = %u, carrier = %u, %s, join %s)",
      ingress ? "ingress " : "", id, e.spec.pub_key.c_str(), e.spec.sub_key.c_str(),
      e.resolved.c_str(),
      static_cast<long long>(e.spec.delay_ns), static_cast<long long>(timeout_ns),  // NOLINT
      static_cast<long long>(st.table->max_lag_ns(static_cast<uint32_t>(id))),  // NOLINT
      e.spec.burst, e.spec.retain, e.spec.carrier, depth_text.c_str(),
      st.table->deferred(static_cast<uint32_t>(id)) ? "deferred" : "blocking");
    if (grouped) {
      RCLCPP_INFO(
        corr_logger(), "rcllf corr: edge %d has rank %u in the fan-in group of edge %d: one "
        "reader, one drain, one delivery order", id, e.spec.fan_in_rank,
        e.spec.group_lead);
    }
  }
  for (const auto & [id, sub] : group_readers) {
    std::vector<uint32_t> group;  // the reader serves every member
    for (size_t m = 0; m < edges.size(); ++m) {
      if (edges[m].spec.group_lead == id) {
        group.push_back(static_cast<uint32_t>(m));
      }
    }
    if (!IngressRole::instance().admit_corr_subscription(
        static_cast<uint32_t>(id), sub, std::move(group)))
    {
      return fail(
        id, "ingress", "ingress could not admit the reader of fan-in group " + std::to_string(id));
    }
  }
  if (!local_edges.empty()) {
    // A publish before its local reader matched the writer
    // leaves no sample to take, which ends local_undelivered (exit 3). So the
    // start waits for every local match, under the discovery budget.
    // As the cross-process warm-up (runtime.cpp): MATCH_WARMUP overrides DISCOVERY.
    const int64_t timeout_ms = match_warmup::timeout_ms_from_env(local_discovery_timeout_ms());
    const auto targets = match_warmup::local_edge_targets(local_edges);
    const auto outcomes = match_warmup::wait(targets, std::chrono::milliseconds(
          std::max<int64_t>(timeout_ms, 0)));
    if (!match_warmup::log_outcomes(outcomes, "local_edges", timeout_ms)) {
      return fail(
        first_local, "local_unmatched",
        match_warmup::unready_message(outcomes, "local_edges", timeout_ms));
    }
  }
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    st.edges = edges;
    st.started = true;
  }
  trace_corr(
    "{\"event\":\"corr\",\"kind\":\"startup\",\"run_epoch\":" +
    std::to_string(st.table->epoch()) + ",\"edges\":" + std::to_string(edges.size()) +
    ",\"legacy\":" + std::to_string(listed) + "}");
  RCLCPP_INFO(
    corr_logger(), "rcllf corr: run_epoch %llu, %zu admitted edge(s), %zu legacy edge(s)",
    static_cast<unsigned long long>(st.table->epoch()), edges.size(),  // NOLINT(runtime/int)
    listed);
  print_pending_warnings();
  return std::nullopt;
}

void startup_or_exit(const NodeResolver & resolve)
{
  auto f = startup(resolve);
  if (!f) {
    return;
  }
  State & st = state();
  std::string who = "edge " + std::to_string(f->edge);
  if (f->edge >= 0 && static_cast<size_t>(f->edge) < st.edges.size()) {
    const auto & s = st.edges[f->edge].spec;
    who += " (" + s.pub_key + " -> " + s.sub_key + " on '" + s.sub_topic + "')";
  }
  RCLCPP_ERROR(
    corr_logger(), "rcllf corr: startup refused admitted %s: check %s: %s. An admitted edge "
    "never falls back to the legacy path", who.c_str(), f->check.c_str(),
    f->detail.c_str());
  std::fflush(stdout);
  std::fflush(stderr);
  std::_Exit(1);
}

}  // namespace corr_rt
}  // namespace ros2_lf_binding
