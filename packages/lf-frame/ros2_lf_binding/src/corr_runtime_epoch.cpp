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

/// @file corr_runtime_epoch.cpp
/// @brief Correspondence runtime: fault test hooks, ingress sample hook,
///        stop drain, epoch close, reader binding and the run trace.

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
namespace corr_rt
{

// Fault hooks for the injection oracle, keyed by (edge, ordinal).
// Compiled only with -DRCLLF_CORR_TEST_HOOKS=ON. Each hook appends its own
// actions to RCLLF_TEST_CORR_HOOK_LOG (JSON lines).
//   RCLLF_TEST_CORR_DROP=<edge>:<ord>[,<ord>...][;...]       lose the sample at ingress
//   RCLLF_TEST_CORR_DELAY=<edge>:<ord>[,...]@<ms>[;...]      hand it to the table <ms> later
//   RCLLF_TEST_CORR_SKIP_PREDICT=<edge>:<ord>[,...][;...]    predict no expectation for it
//   RCLLF_TEST_XCORR_DROP_COMPLETE=<edge>:<seq>[,...][;...]  egress: do not send the COMPLETE
//                                    message number <seq> of <edge>
// The older hooks RCLLF_TEST_CORR_DROP_TOKEN, _DROP_SAMPLE and _DRAIN_DELAY
// (read in startup()) are compiled only with the option too.
#ifndef RCLLF_CORR_TEST_HOOKS
void announce_test_hooks()
{
  for (const char * var :
    {"RCLLF_TEST_CORR_DROP", "RCLLF_TEST_CORR_DELAY", "RCLLF_TEST_CORR_SKIP_PREDICT",
      "RCLLF_TEST_XCORR_DROP_COMPLETE", "RCLLF_TEST_CORR_DROP_TOKEN",
      "RCLLF_TEST_CORR_DROP_SAMPLE", "RCLLF_TEST_CORR_DRAIN_DELAY"})
  {
    const char * v = std::getenv(var);
    if (v != nullptr && *v != '\0') {
      RCLCPP_ERROR(
        corr_logger(), "rcllf corr: %s is set but the test hooks are compiled out "
        "(build ros2_lf_binding with -DRCLLF_CORR_TEST_HOOKS=ON): no fault is injected", var);
    }
  }
}

bool drop_complete_for_test(uint32_t, uint64_t)
{
  return false;
}
#else
namespace
{
using HookKeys = std::map<std::pair<uint32_t, uint64_t>, int64_t>;

HookKeys parse_hook_keys(const char * var)
{
  HookKeys out;
  const char * env = std::getenv(var);
  std::string rest = env != nullptr ? env : "";
  while (!rest.empty()) {
    const size_t semi = rest.find(';');
    std::string rule = rest.substr(0, semi);
    rest = semi == std::string::npos ? "" : rest.substr(semi + 1);
    int64_t ms = 0;
    const size_t at = rule.find('@');
    if (at != std::string::npos) {
      ms = std::strtoll(rule.c_str() + at + 1, nullptr, 10);
      rule = rule.substr(0, at);
    }
    const size_t colon = rule.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    const auto edge = static_cast<uint32_t>(std::strtoul(rule.c_str(), nullptr, 10));
    std::string ords = rule.substr(colon + 1);
    size_t pos = 0;
    while (pos < ords.size()) {
      const size_t comma = ords.find(',', pos);
      const std::string one = ords.substr(pos, comma == std::string::npos ? comma : comma - pos);
      if (!one.empty()) {
        out[{edge, std::strtoull(one.c_str(), nullptr, 10)}] = ms;
      }
      pos = comma == std::string::npos ? ords.size() : comma + 1;
    }
  }
  return out;
}

struct TestHooks
{
  HookKeys drop, delay, skip;
  std::string log;
  bool any = false;
};

const TestHooks & test_hooks()
{
  static const TestHooks h = [] {
      TestHooks t;
      t.drop = parse_hook_keys("RCLLF_TEST_CORR_DROP");
      t.delay = parse_hook_keys("RCLLF_TEST_CORR_DELAY");
      t.skip = parse_hook_keys("RCLLF_TEST_CORR_SKIP_PREDICT");
      const char * log = std::getenv("RCLLF_TEST_CORR_HOOK_LOG");
      t.log = log != nullptr ? log : "";
      t.any = !t.drop.empty() || !t.delay.empty() || !t.skip.empty();
      return t;
    }();
  return h;
}

void hook_log(const char * what, uint32_t edge, const Gid & gid, uint64_t ordinal, int64_t ms)
{
  const auto & h = test_hooks();
  if (h.log.empty()) {
    return;
  }
  static std::mutex mu;
  std::lock_guard<std::mutex> lk(mu);
  std::ofstream f(h.log, std::ios::app);
  f << "{\"hook\":\"" << what << "\",\"edge\":" << edge << ",\"gid\":\"" << corr::gid_hex(gid) <<
    "\",\"ordinal\":" << ordinal << ",\"delay_ms\":" << ms << ",\"physical_ns\":" <<
    lf_time_physical() << "}\n";
}

thread_local bool t_redelivery = false;
}  // namespace

/// True when a test hook took the sample (dropped, or queued for a delayed delivery).
bool test_hook_intercept(
  uint32_t edge, const Gid & gid, uint64_t ordinal, const std::shared_ptr<void> & message,
  const rclcpp::MessageInfo & info)
{
  const auto & h = test_hooks();
  if (!h.any || t_redelivery) {
    return false;
  }
  if (h.drop.count({edge, ordinal}) != 0) {
    hook_log("drop", edge, gid, ordinal, 0);
    return true;
  }
  auto it = h.delay.find({edge, ordinal});
  if (it == h.delay.end()) {
    return false;
  }
  const int64_t ms = it->second;
  hook_log("delay", edge, gid, ordinal, ms);
  std::thread(
    [edge, message, info, ms]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));
      t_redelivery = true;
      on_sample(edge, message, info);
    }).detach();
  return true;
}

/// Removes every edge whose (edge, ordinal) key is listed in RCLLF_TEST_CORR_SKIP_PREDICT.
void test_skip_predict(const Gid & gid, uint64_t ordinal, std::vector<uint32_t> * edges)
{
  const auto & h = test_hooks();
  if (h.skip.empty()) {
    return;
  }
  for (auto it = edges->begin(); it != edges->end(); ) {
    if (h.skip.count({*it, ordinal}) != 0) {
      hook_log("skip_predict", *it, gid, ordinal, 0);
      it = edges->erase(it);
    } else {
      ++it;
    }
  }
}

void announce_test_hooks()
{
  const auto & h = test_hooks();
  std::string older;  // the older hooks set in this run
  for (const char * var :
    {"RCLLF_TEST_CORR_DROP_TOKEN", "RCLLF_TEST_CORR_DROP_SAMPLE", "RCLLF_TEST_CORR_DRAIN_DELAY"})
  {
    const char * v = std::getenv(var);
    if (v != nullptr && *v != '\0') {
      older += std::string(older.empty() ? "" : ", ") + var;
    }
  }
  if (!h.any && older.empty()) {
    return;
  }
  RCLCPP_WARN(
    corr_logger(), "rcllf corr: TEST FAULT HOOKS ACTIVE: %zu drop, %zu delay, %zu skip_predict "
    "key(s)%s%s. This run injects faults on purpose and is not a measurement run.",
    h.drop.size(), h.delay.size(), h.skip.size(), older.empty() ? "" : "; set: ",
    older.c_str());
}

bool drop_complete_for_test(uint32_t edge, uint64_t seq)
{
  static const HookKeys keys = parse_hook_keys("RCLLF_TEST_XCORR_DROP_COMPLETE");
  if (keys.count({edge, seq}) == 0) {
    return false;
  }
  RCLCPP_WARN(
    corr_logger(), "rcllf corr: TEST FAULT HOOK: COMPLETE %llu of egress edge %u not sent",
    static_cast<unsigned long long>(seq), edge);  // NOLINT(runtime/int)
  return true;
}
#endif  // RCLLF_CORR_TEST_HOOKS

namespace
{
thread_local bool t_defer_warnings = false;
/// Set by the publish-time take: the edges whose sample a test hook took.
thread_local std::set<uint32_t> * t_planted = nullptr;
std::atomic<bool> g_local_delivery_lock{true};
std::mutex g_local_skip_mu;
std::set<uint32_t> g_local_skip;
std::atomic<bool> g_local_skip_any{false};
std::mutex g_after_publish_mu;
std::function<void()> g_after_publish_hook;
std::atomic<bool> g_after_publish_any{false};

void flush_warnings()
{
  if (!t_defer_warnings) {
    print_pending_warnings();
  }
}

bool local_skip(uint32_t edge)
{
  if (!g_local_skip_any.load(std::memory_order_acquire)) {
    return false;
  }
  std::lock_guard<std::mutex> lk(g_local_skip_mu);
  return g_local_skip.count(edge) != 0;
}
}  // namespace

WarningsDeferred::WarningsDeferred()
: prev_(t_defer_warnings)
{
  t_defer_warnings = true;
}

WarningsDeferred::~WarningsDeferred()
{
  t_defer_warnings = prev_;
}

void set_local_delivery_lock_for_test(bool on)
{
  g_local_delivery_lock.store(on, std::memory_order_release);
}

void set_local_take_skip_for_test(std::set<uint32_t> edges)
{
  std::lock_guard<std::mutex> lk(g_local_skip_mu);
  g_local_skip = std::move(edges);
  g_local_skip_any.store(!g_local_skip.empty(), std::memory_order_release);
}

void set_local_after_publish_hook_for_test(std::function<void()> hook)
{
  std::lock_guard<std::mutex> lk(g_after_publish_mu);
  g_after_publish_hook = std::move(hook);
  g_after_publish_any.store(static_cast<bool>(g_after_publish_hook), std::memory_order_release);
}

/// Runs and clears the one-shot hook of set_local_after_publish_hook_for_test.
void run_after_publish_hook()
{
  if (!g_after_publish_any.load(std::memory_order_acquire)) {
    return;
  }
  std::function<void()> hook;
  {
    std::lock_guard<std::mutex> lk(g_after_publish_mu);
    hook.swap(g_after_publish_hook);
    g_after_publish_any.store(false, std::memory_order_release);
  }
  if (hook) {
    hook();
  }
}

bool local_delivery_lock()
{
  return g_local_delivery_lock.load(std::memory_order_acquire);
}

/// The publish-time take of `edges` with `held` locked, then
/// Table::settle_local. Returns the expectations it settled as LOST.
size_t take_and_settle_local(
  const Gid & gid, uint64_t ordinal, IngressRole::LocalTake & held)
{
  std::set<uint32_t> planted;
  t_planted = &planted;
  IngressRole::instance().take_local_held(
    held, [&gid, ordinal](uint32_t reader_edge) {
      return !state().table->local_open(gid, ordinal, reader_edge);
    });
  t_planted = nullptr;
  return state().table->settle_local(gid, ordinal, planted);
}

void on_sample(
  uint32_t edge, std::shared_ptr<void> message, const rclcpp::MessageInfo & info,
  std::optional<int64_t> reader_created)
{
  State & st = state();
  const rmw_message_info_t & mi = info.get_rmw_message_info();
  Gid gid{};
  std::memcpy(gid.data(), mi.publisher_gid.data, std::min(sizeof(mi.publisher_gid.data),
    gid.size()));
  const uint64_t ordinal = mi.publication_sequence_number;
#ifdef RCLLF_CORR_TEST_HOOKS
  // A fan-in group's one reader is admitted on its lead, `edge`. The S4
  // hooks act before the table takes the sample, so they key on the member
  // the table knows for the writer now; an early sample of an ingress group,
  // whose writer no record named yet, keys on the lead.
  if (test_hook_intercept(st.table->sample_edge(edge, gid), gid, ordinal, message, info)) {
    if (t_planted != nullptr) {
      t_planted->insert(st.table->sample_edge(edge, gid));  // planted, not a defect
    }
    return;  // test hook: dropped or delayed
  }
#endif
  if (t_planted != nullptr && local_skip(st.table->sample_edge(edge, gid))) {
    return;  // test seam: a real undelivered sample, never planted
  }
  auto sample = corr::Sample{std::move(message), std::make_shared<rclcpp::MessageInfo>(info)};
  uint64_t retained_id = 0;
  // The table resolves a group's sample by writer GID to
  // its member, `at`, counts it there and applies the F3 hook to it.
  uint32_t at = edge;
  bool dropped = false;
  const auto o = st.table->on_group_sample(
    edge, gid, ordinal, std::move(sample), &at, &retained_id, nullptr, reader_created, &dropped);
  if (dropped) {
    if (t_planted != nullptr) {
      t_planted->insert(at);  // planted, not a defect
    }
    return;  // test hook F3: the sample is lost in transport
  }
  if (o == corr::SampleOutcome::POOLED) {
    // No member knows the writer yet: the sample is traced when it leaves
    // the group's early pool (TraceObserver::on_pool_exit).
    flush_warnings();
    return;
  }
  {
    rcllf_tp_sample ev{};
    ev.edge = at;
    fill_gid(ev.gid, gid);
    ev.ordinal = ordinal;
    ev.outcome = static_cast<uint8_t>(o);
    ev.retained_id = retained_id;
    ev.arrival_physical_ns = lf_time_physical();
    semtrace::sample(ev);
  }
  if (o == corr::SampleOutcome::UNRESOLVED) {
    static std::mutex mu;
    static std::set<Gid, corr::GidLess> warned;
    bool first = false;
    {
      std::lock_guard<std::mutex> lk(mu);
      first = warned.insert(gid).second;
    }
    if (first) {
      RCLCPP_WARN(
        corr_logger(), "rcllf corr: edge %u took a sample from writer %s, unknown to this "
        "process (external writer, another process or a previous run): released as unresolved, "
        "never dispatched", at, corr::gid_hex(gid).c_str());
    }
  }
  trace_corr(
    "{\"event\":\"corr\",\"kind\":\"sample\",\"edge\":" + std::to_string(at) + ",\"gid\":\"" +
    corr::gid_hex(gid) + "\",\"ordinal\":" + std::to_string(ordinal) + ",\"outcome\":\"" +
    corr::sample_outcome_name(o) + "\"}");
  flush_warnings();
}

void print_pending_warnings()
{
  State & st = state();
  std::vector<std::shared_ptr<Slot>> slots;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    for (auto & kv : st.slots) {
      if (kv.second->warn_pending.load(std::memory_order_relaxed)) {
        slots.push_back(kv.second);
      }
    }
  }
  {
    std::vector<std::shared_ptr<Slot>> refused;
    {
      std::lock_guard<std::mutex> lk(st.reg_mu);
      for (auto & kv : st.slots) {
        if (kv.second->refusal_pending.load(std::memory_order_relaxed) != 0) {
          refused.push_back(kv.second);
        }
      }
    }
    for (auto & s : refused) {
      const uint32_t bits = s->refusal_pending.exchange(0);
      for (Origin o : {Origin::UNDECLARED_EFFECT, Origin::UNSUPPORTED_API}) {
        const uint32_t bit = 1u << static_cast<unsigned>(o);
        if ((bits & bit) != 0 && (s->refusal_warned & bit) == 0) {
          s->refusal_warned |= bit;
          RCLCPP_WARN(
            corr_logger(), "rcllf corr: %s published on '%s' with origin %s: no expectation, "
            "its samples are released as unsupported", s->node_fqn.c_str(),
            s->topic.c_str(), corr::origin_name(o));
        }
      }
    }
  }
  for (auto & s : slots) {
    if (s->warn_pending.exchange(false) && !s->warned) {
      s->warned = true;
      RCLCPP_WARN(
        corr_logger(), "rcllf corr: %s published on '%s' outside an LF reaction (no_context): "
        "that sample does not reach the local LF subscriber", s->node_fqn.c_str(),
        s->topic.c_str());
    }
  }
}

namespace
{
/// How bind_reader treats a reader whose predecessor still lives.
enum class Settle {kBind, kRetry, kFinal};
void bind_reader(int rid, const rclcpp::SubscriptionBase::SharedPtr & sub, Settle mode);
std::vector<std::pair<int, rclcpp::SubscriptionBase::SharedPtr>> deferred_readers(int rid);
}  // namespace

void note_stop_requested(int64_t bound_ms)
{
  State & st = state();
  if (!st.table) {
    return;
  }
  const auto pending = st.table->note_stop_requested(bound_ms * 1000000);
  std::string listed;
  for (size_t i = 0; i < pending.size() && i < 8; ++i) {
    listed += std::string(i ? "; " : ": ") + "edge " + std::to_string(pending[i].edge) +
      " gid " + pending[i].gid + " ordinal " + std::to_string(pending[i].ordinal) +
      " tag " + std::to_string(pending[i].pub_tag);
  }
  RCLCPP_INFO(
    corr_logger(),
    "rcllf corr: LF stop requested with %zu join(s) pending; each ends within %lld ms, "
    "pending at stop if its sample is still in flight%s",
    pending.size(), static_cast<long long>(bound_ms), listed.c_str());  // NOLINT(runtime/int)
}

namespace
{
/// One pass over the admitted readers on the calling thread: take what
/// each holds, up to `max_per_reader`, into the table. No lock of the ingress
/// thread's is needed: it has stopped before the drain (and would hold the
/// same subscription's take lock otherwise).
size_t take_in_flight_once(size_t max_per_reader)
{
  State & st = state();
  struct Reader
  {
    uint32_t edge;
    rclcpp::SubscriptionBase::SharedPtr sub;
    std::optional<int64_t> created;
  };
  std::vector<Reader> readers;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    for (const auto & e : st.edges) {
      // A fan-in group's one reader is admitted on its lead and serves
      // every member; a member edge has no reader of its own to take from.
      if (e.spec.role == CorrEdgeRole::kEgress ||
        (e.spec.group_lead >= 0 && e.spec.group_lead != e.spec.edge_id))
      {
        continue;
      }
      const uint32_t edge = static_cast<uint32_t>(e.spec.edge_id);
      if (e.sub) {
        readers.push_back({edge, e.sub, std::nullopt});
        continue;
      }
      // A sub_rebind edge's reader, with the creation tag its take carries.
      if (auto reader = e.reader.lock()) {
        std::optional<int64_t> created;
        auto it = st.sub_created.find(reader->get_subscription_handle().get());
        if (it != st.sub_created.end() && it->second) {
          created = *it->second;
        }
        readers.push_back({edge, std::move(reader), created});
      }
    }
  }
  size_t taken_total = 0;
  for (const auto & r : readers) {
    for (size_t n = 0; n < max_per_reader; ++n) {
      std::shared_ptr<void> msg = r.sub->create_message();
      rclcpp::MessageInfo info;
      bool taken = false;
      try {
        taken = r.sub->take_type_erased(msg.get(), info);
      } catch (const std::exception & e) {
        RCLCPP_WARN(corr_logger(), "rcllf corr: stop drain take failed: %s", e.what());
      }
      if (!taken) {
        break;
      }
      ++taken_total;
      on_sample(r.edge, std::move(msg), info, r.created);
    }
  }
  return taken_total;
}
}  // namespace

size_t drain_in_flight(int64_t bound_ms)
{
  State & st = state();
  if (!st.table) {
    return 0;
  }
  const auto t0 = std::chrono::steady_clock::now();
  const auto deadline = t0 + std::chrono::milliseconds(bound_ms);
  // Nobody else takes now. The old wait on the table alone ended at its
  // bound with every sample published just below the stop tag still in the
  // readers (counted never arrived, not late). Poll the readers until nothing
  // is owed or the bound passes; a poll that took nothing waits 1 ms.
  constexpr int64_t kPollNs = 1000000;
  size_t taken = 0;
  size_t owed = st.table->drain_in_flight(0);
  while (owed > 0) {
    const size_t n = take_in_flight_once(IngressRole::kCorrDrainTakeMax);
    taken += n;
    const int64_t left = std::chrono::duration_cast<std::chrono::nanoseconds>(
      deadline - std::chrono::steady_clock::now()).count();
    if (left <= 0) {
      owed = st.table->drain_in_flight(0);
      break;
    }
    owed = st.table->drain_in_flight(n > 0 ? 0 : std::min(kPollNs, left));
  }
  const auto took = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0).count();
  RCLCPP_INFO(
    corr_logger(),
    "rcllf corr: stop drain waited %lld ms (bound %lld ms) for samples in flight; "
    "%zu writer(s) still owe one; %zu sample(s) taken by the drain",
    static_cast<long long>(took), static_cast<long long>(bound_ms),  // NOLINT(runtime/int)
    owed, taken);
  return owed;
}

EgressDrain drain_egress(int64_t bound_ms)
{
  State & st = state();
  const auto t0 = std::chrono::steady_clock::now();
  const auto deadline = t0 + std::chrono::milliseconds(bound_ms);
  EgressDrain r;
  // reg_mu is held across the waits: rcllf_gate_on_fini takes it to drop a
  // slot before the real rcl_publisher_fini runs, so no tracked key here is
  // freed. An untracked key is never dereferenced: rcl's rosout publisher is
  // initialized in a stack temporary and copied into rcl's map, so its key
  // dangles from the start and its fini never reaches the gate.
  std::lock_guard<std::mutex> lk(st.reg_mu);
  for (const auto & kv : st.slots) {
    bool eligible = false;
    {
      std::lock_guard<std::mutex> slk(kv.second->m);
      // nothing is acknowledged on a best-effort writer
      eligible = kv.second->tracked && !kv.second->best_effort && !kv.second->internal;
    }
    if (!eligible) {
      continue;
    }
    const auto * pub = static_cast<const rcl_publisher_t *>(kv.first);
    if (!rcl_publisher_is_valid(pub)) {
      rcl_reset_error();
      continue;
    }
    const auto left = std::chrono::duration_cast<std::chrono::nanoseconds>(
      deadline - std::chrono::steady_clock::now()).count();
    const rcl_ret_t ret = rcl_publisher_wait_for_all_acked(pub, std::max<int64_t>(0, left));
    ++r.waited;
    if (ret == RCL_RET_TIMEOUT) {
      ++r.unacked;
    } else if (ret != RCL_RET_OK) {
      rcl_reset_error();
    }
  }
  const auto took = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0).count();
  RCLCPP_INFO(
    corr_logger(),
    "rcllf corr: stop drain waited %lld ms (bound %lld ms) for %zu reliable publisher(s) "
    "to be acknowledged; %zu not acknowledged",
    static_cast<long long>(took), static_cast<long long>(bound_ms),  // NOLINT(runtime/int)
    r.waited, r.unacked);
  return r;
}

namespace
{
/// The end-of-run COMPLETE counts of the cross-
/// federate edges. A COMPLETE lost after the receiver's last one leaves no
/// sequence gap; only the sender knows how many it numbered. After LF returned
/// the sender publishes, per egress edge, how many land by the stop tag, and
/// the receiver's own reconcile compares them with what arrived. DDS is the
/// only channel left then (LF has stopped), and it reaches a peer on another
/// host too. Reliable and transient local, so a reader that matches late
/// still gets every count; KEEP_ALL, so no count of a process with several
/// egress edges replaces another.
struct EndChannel
{
  std::mutex mu;
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<ros2_lf_msgs::msg::CorrEnd>::SharedPtr pub;
  rclcpp::Subscription<ros2_lf_msgs::msg::CorrEnd>::SharedPtr sub;
  std::map<int, uint32_t> ingress_of_global;  ///< global edge id -> table edge
  std::map<uint32_t, int> global_of_egress;   ///< table edge -> global edge id
};

EndChannel & end_channel()
{
  // Never destroyed, like state(). ros2_lf_runtime_shutdown runs as an exit
  // handler, and this channel is first built at the peer check, after that
  // handler was registered. A function-local static would get its destructor
  // registered later, so exit (LIFO) would destroy the subscription before the
  // shutdown takes from it: SIGSEGV in rcl_take on every federate with an
  // ingress edge (seen as crashes on a workstation). complete_end_release frees
  // the ROS entities while the context still exists.
  static EndChannel * c = new EndChannel();
  return *c;
}

rclcpp::QoS end_qos()
{
  return rclcpp::QoS(rclcpp::KeepAll()).reliable().transient_local();
}
}  // namespace

void complete_end_channel_init()
{
  State & st = state();
  EndChannel & c = end_channel();
  std::lock_guard<std::mutex> lk(c.mu);
  if (c.node) {
    return;
  }
  {
    std::lock_guard<std::mutex> rlk(st.reg_mu);
    for (const auto & e : st.edges) {
      if (e.spec.role == CorrEdgeRole::kEgress) {
        c.global_of_egress[static_cast<uint32_t>(e.spec.edge_id)] = e.spec.global_id;
      } else if (e.spec.role == CorrEdgeRole::kIngress) {
        c.ingress_of_global[e.spec.global_id] = static_cast<uint32_t>(e.spec.edge_id);
      }
    }
  }
  if (c.global_of_egress.empty() && c.ingress_of_global.empty()) {
    return;
  }
  // One node per process; the epoch keeps two federates' names apart.
  c.node = rclcpp::Node::make_shared("rcllf_corr_end_" + std::to_string(st.table->epoch()));
  if (!c.global_of_egress.empty()) {
    c.pub = c.node->create_publisher<ros2_lf_msgs::msg::CorrEnd>(kCorrEndTopic, end_qos());
  }
  if (!c.ingress_of_global.empty()) {
    // Taken by polling at the close (complete_end_wait), never by an executor.
    c.sub = c.node->create_subscription<ros2_lf_msgs::msg::CorrEnd>(
      kCorrEndTopic, end_qos(), [](ros2_lf_msgs::msg::CorrEnd::ConstSharedPtr) {});
    for (const auto & kv : c.ingress_of_global) {
      st.table->expect_complete_end(kv.second);
    }
  }
}

namespace
{
/// After close_epoch: publish this process's counts.
void complete_end_publish()
{
  State & st = state();
  EndChannel & c = end_channel();
  std::lock_guard<std::mutex> lk(c.mu);
  if (!c.pub) {
    return;
  }
  // rclcpp drops a publish on a shut-down context without an error, so
  // "sent" would be claimed for a count no peer can get. Say so instead; each
  // peer then reports complete_end_missing for these edges.
  const bool live = c.node->get_node_base_interface()->get_context()->is_valid();
  for (const auto & end : st.table->complete_ends()) {
    const auto it = c.global_of_egress.find(end.edge);
    if (it == c.global_of_egress.end()) {
      continue;
    }
    ros2_lf_msgs::msg::CorrEnd m;
    m.sender_epoch = st.table->epoch();
    m.global_edge = it->second;
    m.completes_sent = end.sent;
    m.completes_due = end.due;
    if (!live) {
      RCLCPP_ERROR(
        corr_logger(),
        "rcllf corr: complete_end NOT sent edge %u (global %d): the ROS context was already "
        "shut down, so the peer cannot get this count", end.edge, it->second);
      continue;
    }
    c.pub->publish(m);
    RCLCPP_INFO(
      corr_logger(), "rcllf corr: complete_end sent edge %u (global %d): %llu due of %llu sent",
      end.edge, it->second, static_cast<unsigned long long>(end.due),  // NOLINT(runtime/int)
      static_cast<unsigned long long>(end.sent));  // NOLINT(runtime/int)
  }
}

/// Take the peers' counts until every ingress edge has one or `bound_ms`
/// passed. One that never comes fails the reconcile (complete_end_missing).
void complete_end_wait(int64_t bound_ms)
{
  State & st = state();
  EndChannel & c = end_channel();
  std::lock_guard<std::mutex> lk(c.mu);
  if (!c.sub) {
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  const auto deadline = t0 + std::chrono::milliseconds(std::max<int64_t>(0, bound_ms));
  // A poll that took nothing sleeps 1 ms: the wait ends within 1 ms of the
  // last count, and an idle wait costs at most bound_ms polls.
  constexpr auto kPoll = std::chrono::milliseconds(1);
  while (true) {
    ros2_lf_msgs::msg::CorrEnd m;
    rclcpp::MessageInfo info;
    bool took = false;
    while (c.sub->take(m, info)) {
      took = true;
      const auto it = c.ingress_of_global.find(m.global_edge);
      if (it == c.ingress_of_global.end()) {
        continue;  // an edge this process does not receive
      }
      st.table->note_complete_end(corr::Table::CompleteEnd{it->second, m.completes_due,
          m.completes_sent});
      RCLCPP_INFO(
        corr_logger(),
        "rcllf corr: complete_end received edge %u (global %d) from epoch %llu: %llu due",
        it->second, m.global_edge,
        static_cast<unsigned long long>(m.sender_epoch),  // NOLINT(runtime/int)
        static_cast<unsigned long long>(m.completes_due));  // NOLINT(runtime/int)
    }
    if (st.table->complete_ends_missing().empty() ||
      std::chrono::steady_clock::now() >= deadline)
    {
      break;
    }
    if (!took) {
      std::this_thread::sleep_for(kPoll);
    }
  }
  const auto took_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0).count();
  RCLCPP_INFO(
    corr_logger(),
    "rcllf corr: complete_end waited %lld ms (bound %lld ms), %zu edge(s) without a count",
    static_cast<long long>(took_ms), static_cast<long long>(bound_ms),  // NOLINT(runtime/int)
    st.table->complete_ends_missing().size());
}
}  // namespace

void complete_end_ack(int64_t bound_ms)
{
  EndChannel & c = end_channel();
  std::lock_guard<std::mutex> lk(c.mu);
  if (!c.pub) {
    return;
  }
  // The peer waits for this count; a process that exits before its readers
  // acknowledged it could take it with it.
  // On a shut-down context rcl refuses the wait and rclcpp throws
  // RCLError ("publisher's context is invalid"); uncaught in this exit
  // handler it aborted the process. The count is then lost, reported here.
  bool acked = false;
  const char * why = "";
  if (!c.node->get_node_base_interface()->get_context()->is_valid()) {
    why = " (the ROS context was already shut down)";
  } else {
    try {
      acked = c.pub->wait_for_all_acked(
        std::chrono::milliseconds(std::max<int64_t>(0, bound_ms)));
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(corr_logger(), "rcllf corr: complete_end acknowledgement wait: %s", ex.what());
      why = " (the wait failed)";
    }
  }
  RCLCPP_INFO(
    corr_logger(), "rcllf corr: complete_end %s within %lld ms%s",
    acked ? "acknowledged" : "NOT acknowledged",
    static_cast<long long>(bound_ms), why);  // NOLINT(runtime/int)
}

void complete_end_release()
{
  EndChannel & c = end_channel();
  std::lock_guard<std::mutex> lk(c.mu);
  c.sub.reset();
  c.pub.reset();
  c.node.reset();
}

bool close_and_reconcile(int64_t end_wait_ms)
{
  State & st = state();
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    if (st.reconciled) {
      return st.reconcile_ok;
    }
    st.reconciled = true;
  }
  // A reader still deferred at close whose predecessor still
  // lives is a twin of it, refused. One whose predecessor is gone had no
  // record drained since (each drain retries), so nothing depends on it.
  for (const auto & d : deferred_readers(-1)) {
    bind_reader(d.first, d.second, Settle::kFinal);
  }
  const uint64_t released0 = st.table->released_retained();
  const uint64_t closed0 = st.table->epoch_close_terminals();
  // Egress records of the stop tag's time are retained at stop. Outside
  // an LF program (tests) no stop tag is known and nothing is cut. The
  // reconcile runs after LF returned, so the stop tag an edge close read at
  // the stop tag is used first.
  int64_t stop_time = -1;
  uint32_t stop_micro = 0;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    stop_time = st.close_stop_time;
    stop_micro = st.close_stop_micro;
  }
  if (stop_time < 0) {
    std::tie(stop_time, stop_micro) = lf_stop_tag();
  }
  st.table->close_epoch(
    stop_time >= 0 ? stop_time : std::numeric_limits<int64_t>::max(), stop_micro);
  st.closed.store(true);
  // One trace line per expectation the close ended
  // EPOCH_CLOSE, with its message time (release tag) and the stop tag, so a
  // checker counts it declared only when the run records both. A token in no
  // carrier has no known release tag: its line carries no release fields.
  {
    const int64_t start = lf_start_tag().first;
    for (const auto & ec : st.table->epoch_closed_entries()) {
      std::string rel;
      if (ec.release_known) {
        rel = ",\"release_elapsed\":" + std::to_string(ec.q.release_ns - start) +
          ",\"release_microstep\":" + std::to_string(ec.q.release_micro);
      }
      std::string stop;
      if (ec.stop_time >= 0 && ec.stop_time != std::numeric_limits<int64_t>::max()) {
        stop = ",\"stop_elapsed\":" + std::to_string(ec.stop_time - start) +
          ",\"stop_microstep\":" + std::to_string(ec.stop_micro);
      }
      trace_corr(
        "{\"event\":\"corr\",\"kind\":\"epoch_close\",\"edge\":" + std::to_string(ec.edge) +
        ",\"gid\":\"" + corr::gid_hex(ec.q.token.gid) + "\",\"ordinal\":" +
        std::to_string(ec.q.token.ordinal) + ",\"outcome\":\"EPOCH_CLOSE\"" + rel + stop + "}");
    }
  }
  // Exchange the end-of-run COMPLETE counts before
  // the reconcile, so a trailing CONTROL_FAILURE fails this process.
  complete_end_publish();
  complete_end_wait(end_wait_ms);
  {
    rcllf_tp_cleanup ev{};
    ev.released_retained = st.table->released_retained() - released0;
    ev.carrier_records_closed = st.table->epoch_close_terminals() - closed0;
    ev.reason = RCLLF_CLEANUP_EPOCH_CLOSE;
    semtrace::cleanup(ev);
  }
  // Untracked publishes per topic, read with the reconcile and
  // logged after it, so a run check can compare them with what it observed.
  std::map<std::string, uint64_t> untracked_by_topic;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    for (auto & kv : st.slots) {
      if (const uint64_t n = kv.second->c_untracked.load()) {
        untracked_by_topic[kv.second->topic] += n;
      }
    }
  }
  auto r = st.table->reconcile();
  st.reconcile_ok = r.ok;
  RCLCPP_INFO(corr_logger(), "rcllf corr: %s", r.summary.c_str());
  std::string by_topic = "{";
  for (const auto & kv : untracked_by_topic) {
    by_topic += (by_topic.size() > 1 ? ",\"" : "\"") + kv.first + "\":" + std::to_string(kv.second);
  }
  RCLCPP_INFO(corr_logger(), "rcllf corr: untracked_by_topic %s}", by_topic.c_str());
  for (const auto & p : r.problems) {
    RCLCPP_ERROR(corr_logger(), "rcllf corr: reconcile: %s", p.c_str());
  }
  if (!r.ok) {
    RCLCPP_ERROR(corr_logger(), "rcllf corr: invariant broken, the process exits nonzero");
  }
  return r.ok;
}

bool reconcile_failed()
{
  State & st = state();
  return st.reconciled && !st.reconcile_ok;
}

namespace
{
void clear_deferred_locked(State & st, EdgeRt & e)
{
  if (e.deferred_at) {
    st.deferred_readers.fetch_sub(1);
  }
  e.pending_reader.reset();
  e.deferred_at.reset();
}

void bind_reader(int rid, const rclcpp::SubscriptionBase::SharedPtr & sub, Settle mode)
{
  if (!sub) {
    return;
  }
  State & st = state();
  struct Verdict
  {
    uint32_t edge = 0;
    uint32_t gen = 0;
    int64_t created = std::numeric_limits<int64_t>::min();
    std::string code, detail, what;
    bool deferred = false;
  };
  std::vector<Verdict> verdicts;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    if (!st.started || st.closed.load()) {
      return;
    }
    const void * handle = sub->get_subscription_handle().get();
    auto created = st.sub_created.find(handle);
    const std::pair<int64_t, uint32_t> now = lf_current_tag();
    for (auto & e : st.edges) {
      if (!e.spec.sub_rebind || e.spec.sub_rid != rid ||
        e.spec.role == CorrEdgeRole::kEgress || e.reader_refused)
      {
        continue;
      }
      if (!e.reader.expired() && e.reader.lock() == sub) {
        continue;  // this generation is admitted already
      }
      if (mode != Settle::kBind && !e.deferred_at) {
        continue;  // settled since
      }
      Verdict v;
      v.edge = static_cast<uint32_t>(e.spec.edge_id);
      v.what = "(" + e.spec.pub_key + " -> " + e.spec.sub_key + " on '" + e.resolved + "')";
      const bool untagged = created != st.sub_created.end() && !created->second;
      v.created = created == st.sub_created.end() || untagged ?
        std::numeric_limits<int64_t>::min() : *created->second;
      auto node = e.node.lock();
      // Bind only a proven identity. No mechanism ties a callback
      // to its handle, so a node with twin subscriptions on the topic is refused.
      // While the reader this one replaces lives, `sub_ = create_subscription`
      // in a hook (the old one goes at the assignment) and a twin created next
      // to it look the same, so the check waits until the old one is released.
      // Every reaction of a tag ends before the next tag, so a hook running on
      // another worker has assigned by then: a later tag that still sees the
      // old reader sees a twin. The tag is compared whole, so the next
      // microstep is already a later tag.
      const bool replaced = e.reader.lock() != nullptr;
      if (replaced) {
        const bool later = e.deferred_at && now > *e.deferred_at;
        // Two candidates pending at once: neither can be proven the RID's.
        auto pending = e.pending_reader.lock();
        const bool second = pending && pending != sub;
        if (mode == Settle::kFinal || later || second) {
          v.code = "rebind_identity";
          v.detail = second ?
            "a second new reader came while the first still waits for the one it replaces, "
            "so rcllf cannot prove which one the RID names " + v.what :
            "the reader it replaces is still alive at a later tag, so the new one is "
            "a twin of it and rcllf cannot prove which one the RID names " + v.what;
          clear_deferred_locked(st, e);
          e.reader_refused = true;
          e.reader.reset();
          verdicts.push_back(std::move(v));
          continue;
        }
        if (!e.deferred_at) {
          st.deferred_readers.fetch_add(1);
          e.deferred_at = now;
          v.deferred = true;
          verdicts.push_back(std::move(v));
        }
        e.pending_reader = sub;
        continue;
      }
      clear_deferred_locked(st, e);
      if (mode == Settle::kFinal) {
        continue;  // the old reader is gone and no drain came since
      }
      size_t live = 0;
      bool is_sub = false;
      if (node) {
        node->for_each_callback_group([&](rclcpp::CallbackGroup::SharedPtr group) {
            group->find_subscription_ptrs_if([&](const rclcpp::SubscriptionBase::SharedPtr & sp) {
              if (e.resolved == sp->get_topic_name()) {
                ++live;
                is_sub = is_sub || sp == sub;
              }
              return false;
            });
          });
      }
      const size_t analyzed = node ? analyzed_twins(rid, node->get_rcl_node_handle()) : 0;
      // An ingress reader skipped the startup peer check, so it
      // meets its peer here (type, QoS) when the peer is present.
      const std::string peer = node && e.spec.role == CorrEdgeRole::kIngress ?
        xfed_bind_peer_problem(node->get_rcl_node_handle(), e.resolved, e.spec.peer_node, false) :
        "";
      const rclcpp::QoS actual = sub->get_actual_qos();
      const size_t want_depth = edge_reader_depth(e.spec, st.reader_depth);
      if (!node || e.resolved != sub->get_topic_name()) {
        v.code = "rebind_identity";
        v.detail = "the reader is on '" + std::string(sub->get_topic_name()) + "' " + v.what;
      } else if (analyzed != 1 || live != 1 || !is_sub) {
        v.code = "rebind_identity";
        v.detail = "the analysis found " + std::to_string(analyzed) + " and the node holds " +
          std::to_string(live) + " subscription(s) on the topic; rcllf cannot prove which one "
          "the RID names " + v.what;
      } else if (!peer.empty()) {
        v.code = "peer_check";
        v.detail = peer + " " + v.what;
      } else if (untagged) {
        v.code = "rebind_untagged";
        v.detail = "the reader was created off an LF worker while LF ran, so no tag orders "
          "it against the publishes " + v.what;
      } else if (sub->get_intra_process_waitable() != nullptr) {
        v.code = "intra_process";
        v.detail = "the subscription uses intra-process delivery " + v.what;
      } else if (actual.durability() != rclcpp::DurabilityPolicy::Volatile) {
        v.code = "durability";
        v.detail = "the reader is not VOLATILE " + v.what;
      } else if (actual.history() == rclcpp::HistoryPolicy::KeepLast &&
        actual.depth() < want_depth)
      {
        v.code = "reader_depth";
        v.detail = "reader depth " + std::to_string(actual.depth()) + " below " +
          std::to_string(want_depth) + " " + v.what;
      } else if (want_depth > 0 && e.spec.burst > want_depth) {
        v.code = "reader_depth";
        v.detail = "burst " + std::to_string(e.spec.burst) + " above reader depth " +
          std::to_string(want_depth) + " " + v.what;
      }
      if (v.code.empty()) {
        e.reader = sub;
        v.gen = ++e.reader_gen;
      } else {
        e.reader_refused = true;
        e.reader.reset();
      }
      verdicts.push_back(std::move(v));
    }
  }
  // Ingress and the table outside reg_mu: on_sample takes it on the ingress thread.
  for (const auto & v : verdicts) {
    if (v.deferred) {
      RCLCPP_INFO(
        corr_logger(), "rcllf corr: edge %u defers its new reader %s: the reader it replaces "
        "is still alive, so it is checked once that one is released", v.edge,
        v.what.c_str());
      continue;
    }
    if (!v.code.empty()) {
      RCLCPP_ERROR(
        corr_logger(), "rcllf corr: edge %u refused its new reader, %s: %s. The edge stops, "
        "its records end UNBOUND and reconcile fails", v.edge, v.code.c_str(),
        v.detail.c_str());
      st.table->note_reader_refused(v.edge, v.code, v.detail);
      IngressRole::instance().retire_corr_reader(v.edge);
      trace_corr(
        "{\"event\":\"corr\",\"kind\":\"reader_refused\",\"edge\":" +
        std::to_string(v.edge) + ",\"code\":\"" + v.code + "\"}");
      continue;
    }
    // The creation tag first, so no sample of the new reader meets the old one.
    st.table->note_reader_generation(v.edge, v.gen, v.created);
    const bool admitted = IngressRole::instance().replace_corr_reader(v.edge, sub, v.created);
    if (!admitted) {
      RCLCPP_ERROR(
        corr_logger(), "rcllf corr: edge %u: ingress could not admit reader generation %u %s; "
        "the edge stops", v.edge, v.gen, v.what.c_str());
      st.table->note_reader_refused(v.edge, "ingress", "ingress could not admit the reader");
      {
        std::lock_guard<std::mutex> lk(st.reg_mu);
        if (v.edge < st.edges.size()) {
          st.edges[v.edge].reader_refused = true;
          st.edges[v.edge].reader.reset();
        }
      }
      // The stopped edge takes no more through the reader it had (review).
      IngressRole::instance().retire_corr_reader(v.edge);
      trace_corr(
        "{\"event\":\"corr\",\"kind\":\"reader_refused\",\"edge\":" +
        std::to_string(v.edge) + ",\"code\":\"ingress\"}");
      continue;
    }
    const bool before_lf = v.created == std::numeric_limits<int64_t>::min();
    const std::string when = before_lf ? std::string("before LF ran") :
      "at tag " + std::to_string(v.created);
    RCLCPP_INFO(
      corr_logger(), "rcllf corr: edge %u admitted reader generation %u %s, created %s",
      v.edge, v.gen, v.what.c_str(), when.c_str());
    trace_corr(
      "{\"event\":\"corr\",\"kind\":\"reader_bound\",\"edge\":" + std::to_string(v.edge) +
      ",\"generation\":" + std::to_string(v.gen) + ",\"created\":" +
      (before_lf ? std::string("null") : std::to_string(v.created)) + "}");
  }
}

/// The deferred readers to settle, (RID, reader) per edge. Those
/// the node dropped too are forgotten.
std::vector<std::pair<int, rclcpp::SubscriptionBase::SharedPtr>> deferred_readers(int rid)
{
  State & st = state();
  std::vector<std::pair<int, rclcpp::SubscriptionBase::SharedPtr>> out;
  if (st.deferred_readers.load() == 0) {
    return out;
  }
  std::lock_guard<std::mutex> lk(st.reg_mu);
  for (auto & e : st.edges) {
    if (!e.deferred_at || (rid >= 0 && e.spec.sub_rid != rid)) {
      continue;
    }
    if (auto sub = e.pending_reader.lock()) {
      out.emplace_back(e.spec.sub_rid, std::move(sub));
    } else {
      clear_deferred_locked(st, e);
    }
  }
  return out;
}
}  // namespace

void on_subscription_bound(int rid, const rclcpp::SubscriptionBase::SharedPtr & sub)
{
  bind_reader(rid, sub, Settle::kBind);
}

bool deferred_reader_pending()
{
  return state().deferred_readers.load() != 0;
}

void retry_deferred_reader(int rid)
{
  for (const auto & d : deferred_readers(rid)) {
    bind_reader(d.first, d.second, Settle::kRetry);
  }
}

void release_subscriptions()
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  for (auto & e : st.edges) {
    e.sub.reset();
  }
}

void reset_for_test()
{
  // The ingress thread calls on_sample on the table replaced below and
  // keeps every subscription earlier tests admitted. Join it and forget them.
  IngressRole::instance().reset_for_test();
  set_federated(false);
  silence_deadline::reset_for_test();  // edge ids restart with the table
  State & st = state();
  // An edge may hold the last reference to a node. Its rosout publisher's fini
  // enters the gate, which takes reg_mu, so the edges die after the lock.
  decltype(st.edges) dropped;
  std::lock_guard<std::mutex> lk(st.reg_mu);
  dropped.swap(st.edges);
  st.legacy.clear();
  st.publisher_qos.clear();
  st.rebind.clear();
  for (auto & kv : st.slots) {
    kv.second->tracked = false;
    kv.second->edges_by_rid.clear();
  }
  st.table = std::make_unique<corr::Table>(random_epoch());
  st.table->set_observer(&trace_observer());
  st.table->set_clock(table_clock);
  st.table->set_fast(fast_federate);
  st.trace_begun = false;
  st.lf_start_traced.store(false);
  st.next_dispatch.store(0);
  for (auto & kv : st.slots) {
    kv.second->traced.store(false);
    kv.second->first_traced_ordinal = 0;
    for (auto * c : {&kv.second->backlog_refused, &kv.second->c_accepted, &kv.second->c_failed,
        &kv.second->c_nested, &kv.second->c_unsupported, &kv.second->c_no_context,
        &kv.second->c_undeclared, &kv.second->c_not_admitted, &kv.second->c_untracked})
    {
      c->store(0);
    }
  }
  for (auto & kv : st.slots) {
    if (kv.second->gid_ok) {
      st.table->register_gid(kv.second->gid);
    }
  }
  st.closed.store(false);
  st.started = false;
  st.reconciled = false;
  st.reconcile_ok = true;
  st.close_stop_time = -1;
  st.close_stop_micro = 0;
  st.deepened.clear();
  st.relaxed.clear();
  st.sub_inits.clear();
  st.construct_nodes.clear();
  st.sub_created.clear();
  st.lf_running_for_test.reset();
}

uint64_t after_close_publishes() {return state().after_close.load();}

void set_reader_depth_for_test(size_t depth)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  st.reader_depth = depth;
  st.deepened.clear();
  st.relaxed.clear();
  st.sub_inits.clear();
}

void set_drop_sample_for_test(uint32_t edge, uint64_t ordinal)
{
  // The table is replaced only by reset_for_test, so no lock guards the
  // pointer; the table locks its own state.
  state().table->set_drop_sample_for_test(edge, ordinal);
}

void set_lf_running_for_test(std::optional<bool> running)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  st.lf_running_for_test = running;
}

size_t sub_inits_for_test(const std::string & key, const std::string & resolved)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  auto it = st.sub_inits.find({key, resolved});
  return it == st.sub_inits.end() ? 0 : it->second;
}

const rclcpp::SubscriptionBase * edge_subscription_for_test(size_t id)
{
  State & st = state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  return id < st.edges.size() ? st.edges[id].sub.get() : nullptr;
}

namespace
{

struct ClockTriple
{
  int64_t mono = 0, real = 0, lf = 0, gap = 0;
};

int64_t ts_ns(const timespec & t)
{
  return static_cast<int64_t>(t.tv_sec) * 1000000000LL + t.tv_nsec;
}

ClockTriple read_clocks()
{
  timespec a{}, b{}, c{};
  ClockTriple t;
  clock_gettime(CLOCK_MONOTONIC, &a);
  clock_gettime(CLOCK_REALTIME, &b);
  t.lf = lf_time_physical();
  clock_gettime(CLOCK_MONOTONIC, &c);
  t.mono = ts_ns(a);
  t.real = ts_ns(b);
  t.gap = ts_ns(c) - ts_ns(a);
  return t;
}

std::string read_line(const char * path)
{
  std::ifstream f(path);
  std::string s;
  std::getline(f, s);
  return s;
}

/// Parent PID chain of this process, parent first, space separated, up to PID 1
/// or the first PID whose /proc/<pid>/stat cannot be read.
std::string ancestry_chain()
{
  std::string out;
  int64_t p = static_cast<int64_t>(getppid());
  for (int depth = 0; p > 0 && depth < 64; ++depth) {
    out += (out.empty() ? "" : " ") + std::to_string(p);
    if (p == 1) {
      break;
    }
    const std::string stat = read_line(("/proc/" + std::to_string(p) + "/stat").c_str());
    const auto rp = stat.rfind(')');
    if (rp == std::string::npos || rp + 4 >= stat.size()) {
      break;
    }
    // After ") ": the state character, a space, then the parent PID.
    const char * first = stat.data() + rp + 4;
    const char * last = stat.data() + stat.size();
    int64_t parent = 0;
    if (std::from_chars(first, last, parent).ec != std::errc{}) {
      break;
    }
    p = parent;
  }
  return out;
}

/// RCLLF_RUN_TOKEN of this process's environment, read once, or "".
const std::string & run_token()
{
  static const std::string token = [] {
      const char * v = std::getenv("RCLLF_RUN_TOKEN");
      return std::string(v != nullptr ? v : "");
    }();
  return token;
}

/// GNU build-id of the main executable, hex, or "".
std::string exe_build_id()
{
  std::string out;
  dl_iterate_phdr(
    [](struct dl_phdr_info * info, size_t, void * data) -> int {
      auto * o = static_cast<std::string *>(data);
      for (int i = 0; i < info->dlpi_phnum; ++i) {
        const auto & ph = info->dlpi_phdr[i];
        if (ph.p_type != PT_NOTE) {
          continue;
        }
        const char * p = reinterpret_cast<const char *>(info->dlpi_addr + ph.p_vaddr);
        const char * end = p + ph.p_memsz;
        while (p + sizeof(ElfW(Nhdr)) <= end) {
          const auto * n = reinterpret_cast<const ElfW(Nhdr) *>(p);
          const char * name = p + sizeof(ElfW(Nhdr));
          const char * desc = name + ((n->n_namesz + 3) & ~3u);
          if (n->n_type == NT_GNU_BUILD_ID && n->n_namesz == 4 && std::memcmp(name, "GNU",
                4) == 0)
          {
            static const char * kHex = "0123456789abcdef";
            for (uint32_t k = 0; k < n->n_descsz; ++k) {
              const auto byte = static_cast<unsigned char>(desc[k]);
              o->push_back(kHex[byte >> 4]);
              o->push_back(kHex[byte & 15]);
            }
            return 1;
          }
          p = desc + ((n->n_descsz + 3) & ~3u);
        }
      }
      return 1;  // only the first object (the executable)
    }, &out);
  return out;
}

}  // namespace

}  // namespace corr_rt
}  // namespace ros2_lf_binding

/// Build facts the generator emits into the executable. Weak, so a
/// binary without them (hand-written, older generator) links and reports
/// manifest_mismatch instead of failing.
extern "C" __attribute__((weak)) const char * const rcllf_trace_build_info[3];

namespace ros2_lf_binding
{
namespace corr_rt
{

void trace_begin()
{
  State & st = state();
  std::vector<std::shared_ptr<Slot>> slots;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    if (st.trace_begun) {
      return;
    }
    st.trace_begun = true;
    for (auto & kv : st.slots) {
      slots.push_back(kv.second);
    }
  }
  semtrace::begin(st.table->epoch());
  const ClockTriple c = read_clocks();
  timespec rm{}, rr{};
  clock_getres(CLOCK_MONOTONIC, &rm);
  clock_getres(CLOCK_REALTIME, &rr);
  const char * const * bi = rcllf_trace_build_info;
  char exe[4096] = {0};
  const ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
  if (n > 0) {
    exe[n] = 0;
  }
  char host[256] = {0};
  gethostname(host, sizeof(host) - 1);
  const std::string boot = read_line("/proc/sys/kernel/random/boot_id");
  const std::string build_id = exe_build_id();
  const std::string ancestry = ancestry_chain();
  const auto start = lf_current_tag();
  rcllf_tp_run_begin rb{};
  rb.schema_major = RCLLF_TRACE_SCHEMA_MAJOR;
  rb.schema_minor = RCLLF_TRACE_SCHEMA_MINOR;
  rb.binding_version = RCLLF_BINDING_VERSION;
  rb.static_manifest_hash = bi != nullptr && bi[0] ? bi[0] : "";
  rb.generated_source_hash = bi != nullptr && bi[1] ? bi[1] : "";
  rb.model_hash = bi != nullptr && bi[2] ? bi[2] : "";
  rb.build_id = build_id.c_str();
  rb.executable = exe;
  rb.pid = static_cast<int64_t>(getpid());
  rb.boot_id = boot.c_str();
  rb.host = host;
  rb.clock_monotonic_ns = c.mono;
  rb.clock_realtime_ns = c.real;
  rb.clock_lf_physical_ns = c.lf;
  rb.clock_read_gap_ns = c.gap;
  rb.res_monotonic_ns = ts_ns(rm);
  rb.res_realtime_ns = ts_ns(rr);
  rb.lf_start_time_ns = start.first;
  rb.ancestry = ancestry.c_str();
  rb.run_token = run_token().c_str();
#ifdef _LF_CLOCK_SYNC_ON
  rb.lf_clock_sync = 1;
#else
  rb.lf_clock_sync = 0;
#endif
  semtrace::run_begin(rb);
  // Test hook (T10, case 7): flood the rcllf channel so a small sub-buffer drops.
  if (const char * burst = std::getenv("RCLLF_TEST_TRACE_BURST")) {
    const uint64_t n = std::strtoull(burst, nullptr, 10);
    rcllf_tp_provider p{};
    p.category = RCLLF_CAT_LIFECYCLE;
    p.provider_version = RCLLF_TRACE_PROVIDER_VERSION;
    for (uint64_t i = 0; i < n; ++i) {
      semtrace::provider(p);
    }
  }
  for (uint8_t cat = 0; cat < RCLLF_CAT_COUNT; ++cat) {
    rcllf_tp_provider p{};
    p.category = cat;
    p.provider_version = RCLLF_TRACE_PROVIDER_VERSION;
    p.compiled_in = semtrace::compiled_in() && cat != RCLLF_CAT_POLICY && cat != RCLLF_CAT_TUPLE;
    semtrace::provider(p);
  }
  // Backlog handover (D1): under each tracked slot's mutex, everything
  // assigned so far is backlog, the rest is traced.
  for (auto & s : slots) {
    if (!s->gid_ok) {
      continue;
    }
    std::lock_guard<std::mutex> lk(s->m);
    if (!s->tracked) {
      continue;
    }
    const uint64_t assigned = s->assigned.load();
    rcllf_tp_backlog b{};
    fill_gid(b.gid, s->gid);
    b.first_ordinal = assigned > 0 ? 1 : 0;
    b.last_ordinal = assigned;
    b.refused = s->backlog_refused.load();
    semtrace::backlog(b);
    s->first_traced_ordinal = assigned + 1;
    s->traced.store(true, std::memory_order_release);
  }
}

void trace_close()
{
  State & st = state();
  if (!semtrace::close(nullptr)) {
    return;
  }
  std::vector<std::shared_ptr<Slot>> slots;
  size_t n_edges = 0;
  bool reconciled = false;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    for (auto & kv : st.slots) {
      if (kv.second->gid_ok) {
        slots.push_back(kv.second);
      }
    }
    n_edges = st.edges.size();
    reconciled = st.reconciled && st.reconcile_ok;
  }
  uint64_t untracked = 0;
  for (auto & s : slots) {
    rcllf_tp_run_end_publisher p{};
    fill_gid(p.gid, s->gid);
    p.tracked = s->tracked;
    p.accepted = s->c_accepted.load();
    p.failed = s->c_failed.load();
    p.refused_no_context = s->c_no_context.load();
    p.refused_undeclared_effect = s->c_undeclared.load();
    p.refused_edge_not_admitted = s->c_not_admitted.load();
    p.nested = s->c_nested.load();
    p.unsupported_api = s->c_unsupported.load();
    p.first_traced_ordinal = s->first_traced_ordinal;
    p.untracked = s->c_untracked.load();
    untracked += p.untracked;
    semtrace::close_publisher(p);
  }
  for (size_t i = 0; i < n_edges; ++i) {
    const corr::EdgeCounts c = st.table->counts(static_cast<uint32_t>(i));
    rcllf_tp_run_end_edge e{};
    e.edge = static_cast<uint32_t>(i);
    e.expectations = c.expectations;
    for (const auto & kv : c.outcomes) {
      (kv.first == corr::Outcome::MATCHED ? e.matched : e.terminal_other) += kv.second;
    }
    e.samples_taken = c.samples_taken;
    auto r = c.samples.find(corr::SampleOutcome::RETAINED);
    e.samples_retained = r == c.samples.end() ? 0 : r->second;
    e.orphan_dispatches = c.orphan_dispatches;
    e.count_mismatch = c.count_mismatch;
    semtrace::close_edge(e);
  }
  const ClockTriple c = read_clocks();
  rcllf_tp_run_end end{};
  end.n_publishers = static_cast<uint32_t>(slots.size());
  end.n_edges = static_cast<uint32_t>(n_edges);
  end.untracked_publishes = untracked;
  end.identity_faults = st.table->identity_faults();
  // Same meaning as the JSON record's "reconciled": accounting only.
  end.reconciled = reconciled;
  end.clock_monotonic_ns = c.mono;
  end.clock_realtime_ns = c.real;
  end.clock_lf_physical_ns = c.lf;
  end.clock_read_gap_ns = c.gap;
  semtrace::close_run_end(end);
}

void trace_lf_start()
{
  State & st = state();
  if (st.lf_start_traced.load(std::memory_order_acquire) || !semtrace::begun()) {
    return;
  }
  const auto start = lf_start_tag();
  if (start.first <= 0 || st.lf_start_traced.exchange(true)) {
    return;
  }
  rcllf_tp_lf_start e{};
  e.lf_start_time_ns = start.first;
  e.lf_start_microstep = start.second;
  semtrace::lf_start(e);
}

}  // namespace corr_rt
}  // namespace ros2_lf_binding
