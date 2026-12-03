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

/// @file corr_runtime_api.cpp
/// @brief Correspondence runtime: activation and dispatch scopes, the
///        stall watchdog, the gate hooks and the emit/arrive/drain C API.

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
void stop_progress();  // runtime.cpp
}  // namespace ros2_lf_binding

namespace ros2_lf_binding
{

bool lf_is_running();  // runtime.cpp

namespace
{
thread_local std::string t_construct_key;  // node under construction

/// The subscription init in flight on this thread, between
/// rcllf_gate_sub_qos and rcllf_gate_on_sub_init.
struct PendingSub
{
  bool active = false;
  bool deepened = false;
  bool relaxed = false;  ///< reliability lowered to BEST_EFFORT
  std::string key;
  std::string resolved;
  size_t rank = 0;
  size_t user_depth = 0;
  int user_reliability = 0;
};
thread_local PendingSub t_pending_sub;
/// The `sub_rebind` edges whose node and topic the subscription being
/// initialized on this thread has, noted as their reader creation once it is.
thread_local std::vector<uint32_t> t_pending_rebind;
std::function<void()> g_sub_commit_hook;  // test: runs before a rank commit
std::function<void()> g_pub_meta_hook;  // test: runs under slot->m in gate on_init
thread_local void * t_origin_self = nullptr;
thread_local uint64_t t_dispatch_id = 0;  // the dispatch publishing on this thread
thread_local int64_t t_dispatch_time = 0;
thread_local uint32_t t_dispatch_micro = 0;
thread_local int t_origin_rid = -1;
thread_local bool t_origin_set = false;
/// Activation origin: S(a), the table clock when the current activation's user
/// code began (its inputs settled), -1 outside an OriginScope.
thread_local int64_t t_origin_phys = -1;

struct GateCtx
{
  std::shared_ptr<Slot> slot;
  std::unique_lock<std::mutex> lk;
  uint64_t ordinal = 0;
  // What the publication event needs, captured under the slot lock.
  bool traced = false;
  uint8_t api = 0;
  corr::Origin origin = corr::Origin::NO_CONTEXT;
  int rid = RCLLF_TRACE_NO_RID;
  uint64_t dispatch_id = 0;
  int64_t tag_time = 0;
  uint32_t tag_micro = 0;
  /// The local_now edges of this admitted publication and the
  /// delivery lock on their readers, held from before rcl_publish until the
  /// publish-time take has classified their samples.
  std::vector<uint32_t> local_edges;
  IngressRole::LocalTake local_take;
};
}  // namespace

namespace corr_rt
{

const std::string & construct_key() {return t_construct_key;}

OriginScope::OriginScope(void * self, int rid)
: prev_self_(t_origin_self), prev_rid_(t_origin_rid), prev_set_(t_origin_set),
  prev_phys_(t_origin_phys)
{
  t_origin_self = self;
  t_origin_rid = rid;
  t_origin_set = true;
  // Activation origin: the scope opens after the take or join settled the inputs and
  // right before the user callback, so this stamp is S(a) of the activation.
  t_origin_phys = table_clock();
}

OriginScope::~OriginScope()
{
  t_origin_self = prev_self_;
  t_origin_rid = prev_rid_;
  t_origin_set = prev_set_;
  t_origin_phys = prev_phys_;
  // The gate only queues late publishes; the callback has
  // returned, so they are logged here (console only, never /rosout).
  output_deadline::flush_pending();
}

bool origin_active() {return t_origin_set;}

int64_t origin_phys() {return t_origin_phys;}

namespace
{
thread_local std::map<std::string, int> t_topic_sent;
}  // namespace

std::map<std::string, int> & topic_sent_counts() {return t_topic_sent;}
void topic_sent_reset() {t_topic_sent.clear();}
void topic_sent_note(const std::string & resolved_topic)
{
  if (t_origin_set) {
    ++t_topic_sent[resolved_topic];
  }
}

void set_sub_commit_hook_for_test(std::function<void()> hook)
{
  g_sub_commit_hook = std::move(hook);
}

void set_pub_meta_hook_for_test(std::function<void()> hook)
{
  g_pub_meta_hook = std::move(hook);
}

DispatchTrace::DispatchTrace(
  int rid, uint8_t entry_kind, uint32_t edge, const corr::Gid * gid, uint64_t ordinal)
: id_(state().next_dispatch.fetch_add(1) + 1), prev_id_(t_dispatch_id),
  prev_time_(t_dispatch_time), prev_micro_(t_dispatch_micro),
  outcome_(edge == RCLLF_TRACE_NO_EDGE ? RCLLF_OUTCOME_NONE : RCLLF_OUTCOME_PENDING)
{
  trace_lf_start();
  const auto tag = lf_current_tag();
  t_dispatch_id = id_;
  t_dispatch_time = tag.first;
  t_dispatch_micro = tag.second;
  stall_progress(tag.first, tag.second);  // stall watch: the tag advanced
  rcllf_tp_dispatch_begin b{};
  b.dispatch_id = id_;
  b.rid = rid;
  b.entry_kind = entry_kind;
  b.edge = edge;
  if (gid != nullptr) {
    fill_gid(b.gid, *gid);
  }
  b.ordinal = ordinal;
  b.tag_time = tag.first;
  b.tag_microstep = tag.second;
  semtrace::dispatch_begin(b);
}

DispatchTrace::~DispatchTrace()
{
  rcllf_tp_dispatch_end e{};
  e.dispatch_id = id_;
  e.outcome = outcome_;
  e.retained_id = retained_;
  e.join_wait_ns = join_wait_ns_;
  e.callback_ran = ran_;
  e.cutoff = cutoff_;
  e.missing_hook = missing_hook_;
  semtrace::dispatch_end(e);
  t_dispatch_id = prev_id_;
  t_dispatch_time = prev_time_;
  t_dispatch_micro = prev_micro_;
}

}  // namespace corr_rt
}  // namespace ros2_lf_binding

using ros2_lf_binding::corr::Origin;
using ros2_lf_binding::corr::Outcome;
namespace rt = ros2_lf_binding::corr_rt;
extern "C" int64_t lf_time_physical(void);

namespace
{
/// JSON array of the missing-message hooks that ran, e.g. ["deadline"].
std::string hooks_json(const std::vector<std::string> & hooks)
{
  std::string out = "[";
  for (size_t i = 0; i < hooks.size(); ++i) {
    out += (i == 0 ? "\"" : ",\"") + hooks[i] + "\"";
  }
  return out + "]";
}

/// A broken cross-federate invariant. Never silent (Q3 style).
[[noreturn]] void xfed_fatal(const std::string & msg)
{
  RCLCPP_FATAL(rclcpp::get_logger("ros2_lf_binding.corr"), "rcllf corr: %s", msg.c_str());
  std::fflush(stdout);
  std::fflush(stderr);
  std::_Exit(3);
}

/// The kernel boot id of this host, the one-clock check.
const std::array<uint8_t, 16> & host_boot_id()
{
  static const std::array<uint8_t, 16> id =
    ros2_lf_binding::corr_rt::read_boot_id(ros2_lf_binding::corr_rt::kBootIdPath).value_or(
    std::array<uint8_t, 16>{});
  return id;
}

int64_t edge_delay_ns(int edge)
{
  auto & st = ros2_lf_binding::state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (edge >= 0 && static_cast<size_t>(edge) < st.edges.size()) {
    return std::max<int64_t>(0, st.edges[edge].spec.delay_ns);
  }
  return 0;
}

/// The ingress edge runs over a decentralized link (set_corr_edge_tardy_drop).
bool edge_tardy_drop(int edge)
{
  auto & st = ros2_lf_binding::state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  return edge >= 0 && static_cast<size_t>(edge) < st.edges.size() &&
         st.edges[edge].spec.tardy_drop;
}

/// The ingress edge stops LF on a CONTROL_FAILURE (set_corr_edge_control_stop).
bool edge_control_stop(int edge)
{
  auto & st = ros2_lf_binding::state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  return edge >= 0 && static_cast<size_t>(edge) < st.edges.size() &&
         st.edges[edge].spec.control_stop;
}

/// `control_failure_policy: stop`. Resolve the executable's threaded
/// lf_request_stop as runtime.cpp does (this library links its own
/// single-threaded reactor-c copy). Once per process.
void control_failure_stop(int edge)
{
  static std::atomic<bool> issued{false};
  if (issued.exchange(true)) {
    return;
  }
  using StopFn = void (*)(void);
  auto stop = reinterpret_cast<StopFn>(dlsym(RTLD_DEFAULT, "lf_request_stop"));
  if (stop == nullptr) {
    xfed_fatal(
      "edge " + std::to_string(edge) +
      " control_failure_policy stop but lf_request_stop is not resolvable");
  }
  stop();
}

/// Stall watch: the stalled-sender watch of this federate. Leaked so
/// the detached watchdog never reads a destroyed object during exit.
struct StallState
{
  std::mutex m;
  ros2_lf_binding::corr::StallWatch watch;
  std::once_flag armed;
};

StallState & stall_state()
{
  static StallState * s = new StallState();
  return *s;
}

/// The longest period among the timers bound when the first reaction ran.
int64_t max_bound_timer_period()
{
  int64_t p = -1;
  for (const auto & h : ros2_lf_binding::g_handle_table) {
    if (h.kind != ros2_lf_binding::HandleKind::TIMER) {
      continue;
    }
    if (auto t = h.timer.lock()) {
      int64_t v = -1;
      if (rcl_timer_get_period(t->get_timer_handle().get(), &v) == RCL_RET_OK) {
        p = std::max(p, v);
      }
    }
  }
  return p;
}

void stall_watchdog(int64_t bound)
{
  // Poll at an eighth of the bound, so a stall is reported at most W / 8 past
  // W; at least 1 ms, so a small bound does not spin a core.
  constexpr int64_t kStallPollFloorNs = 1000000;
  const auto poll = std::chrono::nanoseconds(std::max<int64_t>(bound / 8, kStallPollFloorNs));
  auto & s = stall_state();
  while (true) {
    std::this_thread::sleep_for(poll);
    if (ros2_lf_binding::g_user_callbacks_closed.load() || rt::table().closed()) {
      return;  // shutdown began: logical time stops by design
    }
    const int64_t now = lf_time_physical();
    int64_t tag = 0;
    int64_t since = 0;
    {
      std::lock_guard<std::mutex> lk(s.m);
      if (!s.watch.check(now, bound)) {
        continue;
      }
      tag = s.watch.tag();
      since = s.watch.since();
    }
    const int64_t stop = ros2_lf_binding::lf_stop_tag().first;
    if (stop >= 0 && tag >= stop) {
      // Logical time stands at the stop tag, LF is done. After a
      // stop request the shutdown can hold a federate there for the end-count
      // wait of its peer (up to 1.5 s in a stop-with-drop run on a workstation), no stall.
      return;
    }
    rt::table().note_stall();
    RCLCPP_ERROR(
      rclcpp::get_logger("ros2_lf_binding"),
      "CONTROL_FAILURE stall: logical time %lld stood still for %lld ns, above the stall "
      "bound %lld ns: an upstream federate stopped advancing",
      static_cast<long long>(tag), static_cast<long long>(now - since),  // NOLINT(runtime/int)
      static_cast<long long>(bound));  // NOLINT(runtime/int)
    ros2_lf_binding::trace_corr(
      "{\"event\":\"corr\",\"kind\":\"control_failure\",\"cause\":\"stall\",\"tag\":" +
      std::to_string(tag) + ",\"waited_ns\":" + std::to_string(now - since) +
      ",\"bound_ns\":" + std::to_string(bound) + "}");
    const int edges = static_cast<int>(rt::table().edge_count());
    for (int e = 0; e < edges; ++e) {
      if (edge_control_stop(e)) {
        control_failure_stop(e);
        break;
      }
    }
  }
}

void stall_arm_once();

/// The stop-due backstop. A federate without a timer
/// has no stall bound (bound -1), since it may idle legitimately. It may not
/// idle past its stop tag, though: once physical time passes stop + window,
/// window = sum (d + T + eps) + lag over its ingress edges, every healthy
/// upstream has granted the stop and LF has closed the epoch. Still open
/// means an upstream federate stopped advancing. Reported once, then handled
/// like a stall of the timer watch.
void stall_backstop(int64_t window)
{
  constexpr int64_t kBackstopPollNs = 10000000;  // 10 ms, well under any T
  while (true) {
    std::this_thread::sleep_for(std::chrono::nanoseconds(kBackstopPollNs));
    if (ros2_lf_binding::g_user_callbacks_closed.load() || rt::table().closed()) {
      return;  // LF reached its stop: nothing stalled
    }
    const int64_t stop = ros2_lf_binding::lf_stop_tag().first;
    if (stop < 0 || stop == std::numeric_limits<int64_t>::max()) {
      continue;  // no stop tag yet: no due time to judge against
    }
    if (ros2_lf_binding::lf_current_tag().first >= stop) {
      return;  // LF reached its stop tag: its shutdown may take a while, no stall
    }
    const int64_t now = lf_time_physical();
    if (now <= stop || now - stop <= window) {
      continue;
    }
    if (rt::table().stalls() > 0) {
      return;  // the timer watch already reported this episode
    }
    rt::table().note_stall();
    const int64_t tag = ros2_lf_binding::lf_current_tag().first;
    RCLCPP_ERROR(
      rclcpp::get_logger("ros2_lf_binding"),
      "CONTROL_FAILURE stall: the stop tag %lld is %lld ns past, above the stall "
      "window %lld ns, logical time stands at %lld: an upstream federate stopped advancing",
      static_cast<long long>(stop), static_cast<long long>(now - stop),  // NOLINT(runtime/int)
      static_cast<long long>(window), static_cast<long long>(tag));  // NOLINT(runtime/int)
    ros2_lf_binding::trace_corr(
      "{\"event\":\"corr\",\"kind\":\"control_failure\",\"cause\":\"stall_stop_due\","
      "\"tag\":" + std::to_string(tag) + ",\"stop\":" + std::to_string(stop) +
      ",\"waited_ns\":" + std::to_string(now - stop) +
      ",\"bound_ns\":" + std::to_string(window) + "}");
    const int edges = static_cast<int>(rt::table().edge_count());
    for (int e = 0; e < edges; ++e) {
      if (edge_control_stop(e)) {
        control_failure_stop(e);
        break;
      }
    }
    return;
  }
}

void stall_progress_impl(int64_t tag, uint32_t microstep)
{
  if (!rt::federated() || rt::fast_federate()) {
    return;  // one process has no upstream federate; a fast one has no physical clock
  }
  auto & s = stall_state();
  {
    std::lock_guard<std::mutex> lk(s.m);
    s.watch.progress(tag, microstep, lf_time_physical());
  }
  stall_arm_once();
}

/// The start tag (start, 0) is due at physical time `start_ns`,
/// so logical time stands still from then on until a dispatch moves it. The
/// first dispatch at (start, 0) keeps this since; a later tag resets it.
void stall_watch_start_impl(int64_t start_ns)
{
  if (!rt::federated() || rt::fast_federate()) {
    return;
  }
  auto & s = stall_state();
  {
    std::lock_guard<std::mutex> lk(s.m);
    s.watch.progress(start_ns, 0, start_ns);
  }
  // A lifecycle node binds its timers on activation, after this point. With
  // no timer bound yet the bound would read as "no timer" and the once-only
  // arming would keep the watch off for the whole run, so the first dispatch
  // arms it instead (the earlier behaviour for such a federate).
  if (max_bound_timer_period() > 0) {
    stall_arm_once();
  }
  // Every federate with a bounded ingress window
  // gets the stop-due backstop, the timer-free one included.
  const int64_t window = rt::table().stall_window_ns();
  ros2_lf_binding::trace_corr(
    "{\"event\":\"corr\",\"kind\":\"stall_backstop\",\"window_ns\":" +
    std::to_string(window) + "}");
  if (window >= 0) {
    std::thread(stall_backstop, window).detach();
  }
}

void stall_arm_once()
{
  auto & s = stall_state();
  std::call_once(s.armed, [] {
      const int64_t bound = rt::table().stall_bound_ns(max_bound_timer_period());
      ros2_lf_binding::trace_corr(
        "{\"event\":\"corr\",\"kind\":\"stall_watch\",\"bound_ns\":" +
        std::to_string(bound) + "}");
      if (bound >= 0) {
        std::thread(stall_watchdog, bound).detach();
      }
    });
}

/// What the missing hooks running now on this thread were raised for.
thread_local rcllf_lost_ctx_t t_lost_ctx{};
thread_local bool t_lost_ctx_valid = false;

/// Publish a lost context for the hooks run in this scope and restore
/// the previous one on every exit, a throwing hook included, so a later
/// query outside any hook never reads a stale context. Nesting safe.
class LostCtxScope
{
public:
  explicit LostCtxScope(const rcllf_lost_ctx_t & ctx)
  : prev_(t_lost_ctx), prev_valid_(t_lost_ctx_valid)
  {
    t_lost_ctx = ctx;
    t_lost_ctx_valid = true;
  }
  ~LostCtxScope()
  {
    t_lost_ctx = prev_;
    t_lost_ctx_valid = prev_valid_;
  }
  LostCtxScope(const LostCtxScope &) = delete;
  LostCtxScope & operator=(const LostCtxScope &) = delete;

private:
  rcllf_lost_ctx_t prev_;
  bool prev_valid_;
};

/// The release key (tag) an arrive files `count` records of
/// `edge` under, published at microstep `pub_microstep`. Lets a run compare
/// the cross-host key with the one-process key.
void trace_release_key(
  int edge, uint32_t count, uint32_t pub_microstep, int64_t release, bool remote)
{
  if (!ros2_lf_binding::trace_callbacks_enabled()) {
    return;  // the key lookup takes the table lock, skip it when nothing prints
  }
  const int64_t start =
    ros2_lf_binding::lf_current_tag().first - ros2_lf_binding::lf_elapsed_tag().first;
  ros2_lf_binding::trace_corr(
    "{\"event\":\"corr\",\"kind\":\"release_key\",\"edge\":" + std::to_string(edge) +
    ",\"remote\":" + (remote ? "true" : "false") + ",\"count\":" + std::to_string(count) +
    ",\"pub_microstep\":" + std::to_string(pub_microstep) + ",\"release_elapsed\":" +
    std::to_string(release - start) + ",\"release_microstep\":" +
    std::to_string(rt::table().release_microstep(static_cast<uint32_t>(edge), pub_microstep)) +
    "," + ros2_lf_binding::tag_json() + "}");
}
}  // namespace

namespace ros2_lf_binding
{
namespace corr_rt
{
void stall_progress(int64_t tag, uint32_t microstep) {stall_progress_impl(tag, microstep);}
void stall_watch_start(int64_t start_ns) {stall_watch_start_impl(start_ns);}
}  // namespace corr_rt
}  // namespace ros2_lf_binding

extern "C" {

void rcllf_gate_sub_qos(const void * node, const char * topic_name, void * qos_ptr)
{
  // A depth-1 reader keeps only the newest sample, so a writer
  // that publishes twice before ingress takes loses the first one in DDS,
  // before any rcllf code runs. The reader of an admitted edge keeps up to
  // kRetainPerEdge samples instead; each dispatch still hands the callback
  // exactly the one sample its publish produced.
  // A RELIABLE reader hands samples out in sequence order, so
  // after one unrepairable loss it withholds every later sample until the
  // writer's history drops the lost one (KeepLast(n): n publications later).
  // Under centralized coordination each join waiting for a withheld sample
  // delays the publication that would end the wait, and one loss becomes n
  // missing outcomes. The records over the LF connection already detect every
  // loss on an admitted edge, so the reader of a cross-federate (ingress)
  // edge runs BEST_EFFORT (a compatible match with a reliable writer). A
  // same-federate edge keeps the user's reliability: no join across the
  // federation link holds its publisher, so one loss stays one lost call and
  // DDS retransmission still repairs a transient receive-buffer overflow.
  // RCLLF_ADMITTED_READER_RELIABLE=1 keeps the user's
  // reliability on every edge for comparison runs.
  auto * qos = static_cast<rmw_qos_profile_t *>(qos_ptr);
  const int history = static_cast<int>(qos->history);
  const size_t depth = qos->depth;
  auto & st = ros2_lf_binding::state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  const auto * n = static_cast<const rcl_node_t *>(node);
  // By node handle and resolved topic, so no binding key is needed.
  auto & rebind = ros2_lf_binding::t_pending_rebind;
  rebind.clear();
  for (const auto & e : st.edges) {
    if (!e.spec.sub_rebind || e.spec.role == ros2_lf_binding::CorrEdgeRole::kEgress) {
      continue;
    }
    const auto base = e.node.lock();
    if (base && base->get_rcl_node_handle() == n &&
      ros2_lf_binding::resolve_rcl(n, topic_name) == e.resolved)
    {
      rebind.push_back(static_cast<uint32_t>(e.spec.edge_id));
    }
  }
  // The key of the node under construction on this thread, else of the node
  // itself when a construction scope created it (a worker thread's subscription).
  std::string key = ros2_lf_binding::t_construct_key;
  if (key.empty()) {
    auto it = st.construct_nodes.find(node);
    if (it == st.construct_nodes.end()) {
      return;
    }
    key = it->second;
  }
  const std::string resolved = ros2_lf_binding::resolve_rcl(n, topic_name);
  if (resolved.empty()) {
    return;
  }
  // Every subscription counts toward the rank, so a legacy twin keeps its
  // place and only the admitted rank is deepened. The rank is committed in
  // rcllf_gate_on_sub_init once the init succeeded.
  const size_t rank = st.sub_inits[{key, resolved}];
  auto & pending = ros2_lf_binding::t_pending_sub;
  pending = {true, false, false, key, resolved, rank, depth, static_cast<int>(qos->reliability)};
  bool admitted = false;
  bool cross = false;  // the publisher runs in another federate
  std::optional<size_t> want;
  for (const auto & e : st.edges) {
    // A lone lifecycle subscription made or reset in a hook is the
    // edge's reader at every creation, so it keeps logical rank 0 however
    // many readers the node created on the topic before.
    const bool lone_rebind = e.spec.sub_rebind &&
      ros2_lf_binding::analyzed_twins(e.spec.sub_rid, n) == 1;
    if (e.spec.role != ros2_lf_binding::CorrEdgeRole::kEgress &&
      e.spec.sub_key == key &&
      (lone_rebind || ros2_lf_binding::edge_sub_rank(e.spec, n) == rank) &&
      ros2_lf_binding::resolve_rcl(n, e.spec.sub_topic.c_str()) == resolved)
    {
      // The edge's exec-config reader_depth, else kRetainPerEdge. The
      // members of a fan-in group name one reader: the deepest.
      admitted = true;
      cross = cross || e.spec.role == ros2_lf_binding::CorrEdgeRole::kIngress;
      want = std::max(
        want.value_or(0), ros2_lf_binding::edge_reader_depth(e.spec, st.reader_depth));
    }
  }
  if (!admitted) {
    return;
  }
  if (cross && qos->reliability != RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT &&
    !ros2_lf_binding::corr_rt::keep_admitted_reader_reliable())
  {
    pending.relaxed = true;
    qos->reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  }
  if (history == RMW_QOS_POLICY_HISTORY_KEEP_LAST && want && depth < *want) {
    pending.deepened = true;
    qos->depth = *want;
  }
}

void rcllf_gate_on_sub_init(int ret, const void * subscription)
{
  std::vector<uint32_t> rebind;
  rebind.swap(ros2_lf_binding::t_pending_rebind);
  if (ret == RCL_RET_OK && subscription != nullptr) {
    // The reader's creation tag. A hook on an LF worker runs at its
    // reaction's tag. Before LF runs (the constructor, an auto_transition) a
    // creation precedes every publish. Off a worker while LF runs no tag
    // orders it against the publishes: nullopt, and its bind is refused.
    auto & st = ros2_lf_binding::state();
    std::optional<int64_t> tag;
    if (ros2_lf_binding::is_lf_worker_thread()) {
      tag = ros2_lf_binding::lf_current_tag().first;
    } else {
      std::lock_guard<std::mutex> lk(st.reg_mu);
      if (!st.lf_running_for_test.value_or(ros2_lf_binding::lf_is_running())) {
        tag = std::numeric_limits<int64_t>::min();
      }
    }
    {
      std::lock_guard<std::mutex> lk(st.reg_mu);
      st.sub_created[subscription] = tag;
    }
    if (tag && *tag != std::numeric_limits<int64_t>::min()) {
      for (const uint32_t edge : rebind) {
        st.table->note_reader_created(edge, *tag);
      }
    }
  }
  auto & pending = ros2_lf_binding::t_pending_sub;
  if (!pending.active) {
    return;
  }
  pending.active = false;
  if (ret != RCL_RET_OK) {
    return;  // no subscription exists, so it takes no rank
  }
  if (ros2_lf_binding::g_sub_commit_hook) {
    ros2_lf_binding::g_sub_commit_hook();
  }
  auto & st = ros2_lf_binding::state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  st.sub_inits[{pending.key, pending.resolved}] = pending.rank + 1;
  if (pending.deepened) {
    st.deepened[{pending.key, pending.resolved, pending.rank}] = pending.user_depth;
  }
  if (pending.relaxed) {
    st.relaxed[{pending.key, pending.resolved, pending.rank}] = pending.user_reliability;
  }
}

void rcllf_gate_on_node_init(const void * node, int ret)
{
  if (ret != RCL_RET_OK) {
    return;
  }
  auto & st = ros2_lf_binding::state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (ros2_lf_binding::t_construct_key.empty()) {
    st.construct_nodes.erase(node);  // a reused address, outside any scope
  } else {
    st.construct_nodes[node] = ros2_lf_binding::t_construct_key;
  }
}

void rcllf_gate_on_node_fini(const void * node)
{
  // A key may own several rcl nodes (a node class constructing helper nodes
  // inside its scope). They share the key's ranks, so the ranks reset only
  // when the last of them is finalized, and a recreated node starts at 0.
  auto & st = ros2_lf_binding::state();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  auto it = st.construct_nodes.find(node);
  if (it == st.construct_nodes.end()) {
    return;
  }
  const std::string key = it->second;
  st.construct_nodes.erase(it);
  for (const auto & kv : st.construct_nodes) {
    if (kv.second == key) {
      return;
    }
  }
  for (auto s = st.sub_inits.begin(); s != st.sub_inits.end(); ) {
    s = s->first.first == key ? st.sub_inits.erase(s) : std::next(s);
  }
  for (auto d = st.deepened.begin(); d != st.deepened.end(); ) {
    d = std::get<0>(d->first) == key ? st.deepened.erase(d) : std::next(d);
  }
}

void rcllf_gate_on_init(
  const void * publisher, const void * node, const void * type_support, int ret)
{
  if (ret != RCL_RET_OK) {
    return;
  }
  ros2_lf_binding::plant_record::note_publisher(publisher, type_support);
  auto slot = ros2_lf_binding::slot_for(publisher, true);
  if (slot->gid_ok) {
    // A cross-federate take link announces this publisher.
    ros2_lf_binding::tag_log::on_writer(slot->topic, slot->gid);
  }
  const char * fqn = rcl_node_get_fully_qualified_name(static_cast<const rcl_node_t *>(node));
  const rmw_qos_profile_t * qos =
    rcl_publisher_get_actual_qos(static_cast<const rcl_publisher_t *>(publisher));
  {
    std::lock_guard<std::mutex> lk(slot->m);
    if (ros2_lf_binding::g_pub_meta_hook) {
      ros2_lf_binding::g_pub_meta_hook();
    }
    slot->node_fqn = fqn ? fqn : "";
    slot->volatile_durability = qos == nullptr ||
      qos->durability != RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    slot->best_effort = qos != nullptr &&
      qos->reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
    slot->internal = ros2_lf_binding::internal_publisher(
      slot->topic, ros2_lf_binding::type_name_of(type_support));
  }
  if (slot->gid_ok) {
    // The writer's identity, traced where it is created.
    ros2_lf_binding::trace_publisher(
      slot->node_fqn, slot->topic, ros2_lf_binding::corr::gid_hex(slot->gid));
  }
  // A lifecycle node created this publisher for an admitted edge after
  // startup scanned (on_configure, or a cleanup and configure cycle).
  auto & st = ros2_lf_binding::state();
  std::vector<ros2_lf_binding::RebindPub> mine;
  std::vector<std::string> peer_of;  // per edge in `mine`: its peer node if egress
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    for (const auto & r : st.rebind) {
      if (r.node_fqn == slot->node_fqn && r.topic == slot->topic) {
        mine.push_back(r);
        const bool egress = r.edge < st.edges.size() &&
          st.edges[r.edge].spec.role == ros2_lf_binding::CorrEdgeRole::kEgress;
        peer_of.push_back(egress ? st.edges[r.edge].spec.peer_node : std::string());
      }
    }
  }
  for (size_t i = 0; i < mine.size(); ++i) {
    const auto & r = mine[i];
    // An egress publisher skipped the startup peer check, so it
    // meets its peer here (type, QoS) when the peer is present, refused as D7.
    const std::string problem = peer_of[i].empty() ? std::string() :
      rt::xfed_bind_peer_problem(
      static_cast<const rcl_node_t *>(node), r.topic, peer_of[i], true);
    if (!problem.empty()) {
      RCLCPP_FATAL(
        ros2_lf_binding::corr_logger(),
        "rcllf corr: bind refused egress edge %u on '%s': check peer_check: %s",
        r.edge, r.topic.c_str(), problem.c_str());
      std::fflush(stdout);
      std::fflush(stderr);
      std::_Exit(3);
    }
    if (!slot->volatile_durability) {
      RCLCPP_ERROR(
        ros2_lf_binding::corr_logger(),
        "rcllf corr: admitted edge %u: node '%s' created a publisher on '%s' that is not "
        "VOLATILE. An admitted edge never falls back to the legacy path",
        r.edge, r.node_fqn.c_str(), r.topic.c_str());
      std::fflush(stdout);
      std::fflush(stderr);
      std::_Exit(1);
    }
    ros2_lf_binding::bind_slot(*slot, r.edge, r.rids);
    RCLCPP_INFO(
      ros2_lf_binding::corr_logger(), "rcllf corr: bound %s's publisher on '%s' to edge %u",
      r.node_fqn.c_str(), r.topic.c_str(), r.edge);
  }
}

// The output deadline check. Called as the last step of the
// gate on every path that forwards to the real publish, after the slot lock,
// the delivery lock and the bookkeeping, so a wait on any of them counts as
// lateness. The publish happens whatever it returns.
static void output_deadline_check(const std::string & topic)
{
  ros2_lf_binding::output_deadline::check(
    ros2_lf_binding::t_origin_set ? ros2_lf_binding::t_origin_rid : -1, topic);
}

void * rcllf_gate_pre(const void * publisher, int api)
{
  auto & st = ros2_lf_binding::state();
  if (st.closed.load(std::memory_order_acquire)) {
    st.after_close.fetch_add(1);
    return nullptr;
  }
  auto slot = ros2_lf_binding::slot_for(publisher, true);
  ros2_lf_binding::corr_rt::topic_sent_note(slot->topic);
  if (!slot->gid_ok) {
    ros2_lf_binding::tag_log::on_publish(
      slot->topic, ros2_lf_binding::t_origin_set, false, {}, 0);
    output_deadline_check(slot->topic);
    return nullptr;
  }
  auto * ctx = new ros2_lf_binding::GateCtx();
  ctx->slot = slot;
  ctx->lk = std::unique_lock<std::mutex>(slot->m);
  ctx->ordinal = slot->assigned.fetch_add(1) + 1;
  // The write's identity, for the take path's drop by tag.
  ros2_lf_binding::tag_log::on_publish(
    slot->topic, ros2_lf_binding::t_origin_set, true, slot->gid, ctx->ordinal);
  Origin origin = Origin::EDGE_NOT_ADMITTED;
  std::vector<uint32_t> edges;
  if (!ros2_lf_binding::t_origin_set) {
    slot->no_context.fetch_add(1, std::memory_order_relaxed);
  }
  if (slot->tracked) {
    // A loaned write takes the same Fast DDS sequence number as an
    // ordinary one (publication_identity_probe loaned-sequence), so only the
    // serialized path stays refused.
    if (api == RCLLF_GATE_SERIALIZED) {
      origin = Origin::UNSUPPORTED_API;
    } else if (!ros2_lf_binding::t_origin_set) {
      origin = Origin::NO_CONTEXT;
      slot->warn_pending.store(true, std::memory_order_relaxed);
    } else {
      auto it = slot->edges_by_rid.find(ros2_lf_binding::t_origin_rid);
      if (it == slot->edges_by_rid.end()) {
        origin = Origin::UNDECLARED_EFFECT;
      } else {
        origin = Origin::ADMITTED;
        edges = it->second;
#ifdef RCLLF_CORR_TEST_HOOKS
        rt::test_skip_predict(slot->gid, ctx->ordinal, &edges);
#endif
      }
    }
    if (origin == Origin::UNDECLARED_EFFECT || origin == Origin::UNSUPPORTED_API) {
      slot->refusal_pending.fetch_or(1u << static_cast<unsigned>(origin));
    }
  } else if (!ros2_lf_binding::t_origin_set) {
    origin = Origin::NO_CONTEXT;
  }
  // Tracked slots emit `publication` in post, untracked are counted.
  if (slot->tracked) {
    ctx->traced = slot->traced.load(std::memory_order_acquire);
    ctx->api = static_cast<uint8_t>(api);
    ctx->origin = origin;
    ctx->rid = ros2_lf_binding::t_origin_set ? ros2_lf_binding::t_origin_rid : RCLLF_TRACE_NO_RID;
    ctx->dispatch_id = ros2_lf_binding::t_dispatch_id;
    ctx->tag_time = ros2_lf_binding::t_dispatch_time;
    ctx->tag_micro = ros2_lf_binding::t_dispatch_micro;
    if (!ctx->traced && origin != Origin::ADMITTED) {
      slot->backlog_refused.fetch_add(1, std::memory_order_relaxed);
    }
  } else {
    slot->c_untracked.fetch_add(1, std::memory_order_relaxed);
  }
  // the publishing reaction's tag fixes the cutoff before the
  // real publish, so a sample can never be taken before its cutoff exists.
  const int64_t tag = origin == Origin::ADMITTED ? ros2_lf_binding::lf_current_tag().first : -1;
  const int64_t act =
    origin == Origin::ADMITTED && ros2_lf_binding::t_origin_set ?
    ros2_lf_binding::corr_rt::origin_phys() : -1;
  if (origin == Origin::ADMITTED) {
    // A local_now edge is decided when this publish returns.
    for (uint32_t e : edges) {
      if (st.table->local_now(e)) {
        ctx->local_edges.push_back(e);
      }
    }
  }
  st.table->predict(slot->gid, ctx->ordinal, origin, std::move(edges), slot->tracked, tag, act);
  if (!ctx->local_edges.empty() && ros2_lf_binding::corr_rt::local_delivery_lock()) {
    // The delivery lock. No other take reaches these readers from
    // here until this publication's samples are classified, so a later
    // sample can never overwrite this one in a depth-1 reader first. Order:
    // the slot lock, then the take mutexes by lead edge, then the table.
    ctx->local_take =
      ros2_lf_binding::IngressRole::instance().lock_local_readers(ctx->local_edges);
  }
  output_deadline_check(slot->topic);
  return ctx;
}

void rcllf_gate_payload(const void * publisher, const void * payload, int api)
{
  // Off unless RCLLF_PLANT_RECORD is set (one atomic load).
  if (!ros2_lf_binding::plant_record::enabled()) {
    return;
  }
  const int rid = ros2_lf_binding::t_origin_set ? ros2_lf_binding::t_origin_rid : -1;
  auto slot = ros2_lf_binding::slot_for(publisher, false);
  if (!slot || !ros2_lf_binding::output_deadline::armed(rid, slot->topic)) {
    return;  // only the bounded (actuator) publishers are recorded
  }
  ros2_lf_binding::plant_record::publication(
    publisher, payload, api == RCLLF_GATE_SERIALIZED, rid, slot->topic);
}

void rcllf_gate_post(void * ctx_void, int ret)
{
  if (ctx_void == nullptr) {
    return;
  }
  auto * ctx = static_cast<ros2_lf_binding::GateCtx *>(ctx_void);
  const bool ok = ret == RCL_RET_OK;
  // The event precedes commit, so `publication` precedes its
  // `expectation` events in the delivery stream. Still under the slot mutex.
  if (ctx->traced) {
    auto & s = *ctx->slot;
    (ok ? s.c_accepted : s.c_failed).fetch_add(1, std::memory_order_relaxed);
    switch (ctx->origin) {
      case Origin::NO_CONTEXT: s.c_no_context.fetch_add(1); break;
      case Origin::UNDECLARED_EFFECT: s.c_undeclared.fetch_add(1); break;
      case Origin::EDGE_NOT_ADMITTED: s.c_not_admitted.fetch_add(1); break;
      case Origin::UNSUPPORTED_API: s.c_unsupported.fetch_add(1); break;
      default: break;
    }
    rcllf_tp_publication e{};
    ros2_lf_binding::fill_gid(e.gid, s.gid);
    e.ordinal = ctx->ordinal;
    e.result = ok ? RCLLF_PUB_ACCEPTED : RCLLF_PUB_FAILED;
    e.api = ctx->api;
    e.origin = static_cast<uint8_t>(ctx->origin);
    e.rid = ctx->rid;
    e.dispatch_id = ctx->dispatch_id;
    e.tag_time = ctx->tag_time;
    e.tag_microstep = ctx->tag_micro;
    ros2_lf_binding::semtrace::publication(e);
  }
  ros2_lf_binding::state().table->commit(ctx->slot->gid, ctx->ordinal, ok);
  if (ctx->local_edges.empty()) {
    delete ctx;
    return;
  }
  {
    // The publish-time take. With SYNCHRONOUS publication the
    // sample is in each local reader now (S0 premise probe), so every local
    // expectation is decided here: MATCHED, or LOST local_undelivered.
    ros2_lf_binding::corr_rt::WarningsDeferred defer;
    if (ok) {
      ros2_lf_binding::corr_rt::run_after_publish_hook();
      if (ctx->local_take.readers() == 0 &&
        !ros2_lf_binding::corr_rt::local_delivery_lock())
      {
        ctx->local_take =
          ros2_lf_binding::IngressRole::instance().lock_local_readers(ctx->local_edges);
      }
      ros2_lf_binding::corr_rt::take_and_settle_local(
        ctx->slot->gid, ctx->ordinal, ctx->local_take);
    }
    ctx->local_take.release();
    ctx->lk.unlock();
  }
  delete ctx;
  ros2_lf_binding::corr_rt::print_pending_warnings();
}

void rcllf_gate_nested(const void * publisher)
{
  auto & st = ros2_lf_binding::state();
  st.nested.fetch_add(1);
  if (st.closed.load(std::memory_order_acquire)) {
    st.after_close.fetch_add(1);
    return;
  }
  // No lock beyond the registry lookup: the outer call may hold this slot's
  // mutex. The ordinal still advances, so the writer's sequence stays exact.
  auto slot = ros2_lf_binding::slot_for(publisher, true);
  // A nested write is a publish of this thread's invoke too. Only
  // this path sees it (t_in_gate keeps it out of rcllf_gate_pre), and the
  // count is thread-local, so it needs no slot lock.
  ros2_lf_binding::corr_rt::topic_sent_note(slot->topic);
  if (slot->gid_ok) {
    const uint64_t ordinal = slot->assigned.fetch_add(1) + 1;
    // Lock-free NESTED publication (a UST tracepoint never publishes).
    // An ordinal assigned before the handover is backlog-covered even when
    // `traced` flipped in between (first_traced_ordinal is published by the
    // release store of `traced`).
    if (slot->tracked && slot->traced.load(std::memory_order_acquire) &&
      ordinal >= slot->first_traced_ordinal)
    {
      slot->c_nested.fetch_add(1, std::memory_order_relaxed);
      rcllf_tp_publication e{};
      ros2_lf_binding::fill_gid(e.gid, slot->gid);
      e.ordinal = ordinal;
      e.result = RCLLF_PUB_ACCEPTED;
      e.api = RCLLF_API_PUBLISH;
      e.origin = RCLLF_ORIGIN_NESTED;
      e.rid = ros2_lf_binding::t_origin_set ? ros2_lf_binding::t_origin_rid : RCLLF_TRACE_NO_RID;
      e.dispatch_id = ros2_lf_binding::t_dispatch_id;
      e.tag_time = ros2_lf_binding::t_dispatch_time;
      e.tag_microstep = ros2_lf_binding::t_dispatch_micro;
      ros2_lf_binding::semtrace::publication(e);
    } else if (!slot->tracked) {
      slot->c_untracked.fetch_add(1, std::memory_order_relaxed);
    }
    st.table->note_nested(slot->gid, ordinal, slot->tracked);
  }
  output_deadline_check(slot->topic);
}

void rcllf_gate_on_fini(const void * publisher)
{
  ros2_lf_binding::plant_record::forget_publisher(publisher);
  auto & st = ros2_lf_binding::state();
  std::shared_ptr<ros2_lf_binding::Slot> slot;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    auto it = st.slots.find(publisher);
    if (it == st.slots.end()) {
      return;
    }
    slot = it->second;
    st.slots.erase(it);  // address reuse by a later publisher is a new slot
  }
  if (slot->gid_ok && !st.closed.load()) {
    st.table->finalize(slot->gid);
  }
}

uint32_t ros2_lf_corr_emit(void * /*self*/, int edge)
{
  uint32_t fresh = 0;
  const bool traced = ros2_lf_binding::trace_callbacks_enabled();
  std::vector<ros2_lf_binding::corr::Token> tokens;
  const uint32_t n =
    rt::table().emit(static_cast<uint32_t>(edge), &fresh, traced ? &tokens : nullptr);
  if (fresh > 0) {  // the trace carries this reaction's records
    rcllf_tp_carrier c{};
    c.edge = static_cast<uint32_t>(edge);
    c.op = RCLLF_CARRIER_EMIT;
    c.count = fresh;
    c.release_tag_time = ros2_lf_binding::lf_current_tag().first;
    ros2_lf_binding::semtrace::carrier(c);
    // Each fresh record by (gid, ordinal), so a publication's emit tag
    // joins its sample, dispatch or refusal line.
    std::string ids;
    for (const auto & t : tokens) {
      ids += std::string(ids.empty() ? "" : ",") + "{\"gid\":\"" +
        ros2_lf_binding::corr::gid_hex(t.gid) + "\",\"ordinal\":" + std::to_string(t.ordinal) + "}";
    }
    ros2_lf_binding::trace_corr(
      "{\"event\":\"corr\",\"kind\":\"emit\",\"edge\":" + std::to_string(edge) + ",\"count\":" +
      std::to_string(fresh) + "," + ros2_lf_binding::tag_json() + ",\"tokens\":[" + ids + "]}");
  }
  rt::print_pending_warnings();
  return n;
}

int64_t ros2_lf_corr_arrive(void * /*self*/, int edge, uint32_t count)
{
  auto & st = ros2_lf_binding::state();
  int64_t d = 0;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    if (edge >= 0 && static_cast<size_t>(edge) < st.edges.size()) {
      d = std::max<int64_t>(0, st.edges[edge].spec.delay_ns);
    }
  }
  // The publication microstep orders a fan-in group's members at d = 0.
  const auto tag = ros2_lf_binding::lf_current_tag();
  const int64_t now = tag.first;
  // A deferred edge releases at the cutoff tag, publish tag + d + T.
  // The release tag is computed once, checked, and used for the trace and
  // the table alike.
  int64_t release = 0;
  if (!rt::release_tag(
      now, d, rt::table().release_extra_ns(static_cast<uint32_t>(edge)), &d, &release))
  {
    rt::release_overflow(edge, now);
    return -1;
  }
  if (count > 0) {
    rcllf_tp_carrier c{};
    c.edge = static_cast<uint32_t>(edge);
    c.op = RCLLF_CARRIER_ARRIVE;
    c.count = count;
    c.release_tag_time = release;
    ros2_lf_binding::semtrace::carrier(c);
    trace_release_key(edge, count, tag.second, release, false);
  }
  return rt::table().arrive(static_cast<uint32_t>(edge), count, release, tag.second) ? d : -1;
}

int ros2_lf_corr_flush_due(int edge)
{
  const int64_t now = ros2_lf_binding::lf_current_tag().first;
  return rt::table().flush_due(static_cast<uint32_t>(edge), now) ? 1 : 0;
}

void ros2_lf_corr_flush_refused(int edge)
{
  rt::table().flush_refused(static_cast<uint32_t>(edge));
  const int64_t now = ros2_lf_binding::lf_current_tag().first;
  if (ros2_lf_binding::lf_stop_tag().first <= now) {
    // The stop tag is at this time, the flush at now + 1 ns is past it.
    RCLCPP_INFO(
      rclcpp::get_logger("ros2_lf_binding.corr"),
      "rcllf corr: edge %d flush falls after the stop tag, its records are retained at stop",
      edge);
    return;
  }
  RCLCPP_ERROR(
    rclcpp::get_logger("ros2_lf_binding.corr"),
    "rcllf corr: edge %d flush not scheduled (past the stop tag?), its records stay unsent", edge);
}

}  // extern "C"

namespace
{

/// Fill `out` with the edge's records of `tag` (the flush, or the d = 0 send).
/// `flush` names the flush time in the STALE exit.
uint32_t send_xcorr(int edge, std::pair<int64_t, uint32_t> tag, bool flush, rcllf_xcorr_t * out)
{
  using ros2_lf_binding::corr::EmitStatus;
  std::vector<ros2_lf_binding::corr::XRecord> recs;
  uint32_t fresh = 0;
  uint64_t complete_seq = 0;
  // A send at the publishing tag is one message per microstep; only
  // the flush (decentralized d > 0, or RCLLF_XFED_FLUSH=1) sends one per time.
  // Both carry a completion number.
  const EmitStatus status = rt::table().emit_remote(
    static_cast<uint32_t>(edge), tag.first, tag.second, RCLLF_XCORR_MAX, &recs, &fresh, !flush,
    &complete_seq);
  if (status == EmitStatus::COLLAPSE) {
    xfed_fatal(
      "edge " + std::to_string(edge) + " cross-federate records at time " +
      std::to_string(tag.first) + " sent twice (microstep collapse)");
  }
  if (status == EmitStatus::STALE) {
    xfed_fatal(
      "edge " + std::to_string(edge) +
      (flush ? " flush at time " + std::to_string(tag.first + 1) : " send at time " +
      std::to_string(tag.first)) +
      " found a cross-federate record not of time " + std::to_string(tag.first) +
      (flush ? " (lost or late flush)" : ""));
  }
  if (status == EmitStatus::CAP) {
    xfed_fatal(
      "edge " + std::to_string(edge) + " has " + std::to_string(recs.size()) +
      " cross-federate records at time " + std::to_string(tag.first) + ", above " +
      std::to_string(RCLLF_XCORR_MAX) + " (xfed_record_cap)");
  }
  if (recs.empty()) {
    // This activation published nothing on
    // the edge, so there is no message and no completion number.
    rt::print_pending_warnings();
    return 0;
  }
  std::memset(out, 0, sizeof(*out));
  out->magic = RCLLF_XCORR_MAGIC;
  out->epoch = rt::table().epoch();
  out->pub_time = tag.first;
  // The d = 0 send names its microstep; the flush's records of
  // every microstep land on (t + d, 0), where the microstep has no role.
  out->pub_microstep = flush ? 0 : tag.second;
  std::memcpy(out->boot_id, host_boot_id().data(), sizeof(out->boot_id));
  rt::pack_xcorr(recs, out);
  out->send_phys = rt::table_clock();
  // The send at the publishing tag is the activation's
  // COMPLETE record. Changed 2026-11-03: only an activation that
  // published on the edge sends one, so the numbers count real messages and a
  // gap is still a message that never came (CONTROL_FAILURE). The
  // Flush is one COMPLETE record per time, numbered the same way.
  out->flags = RCLLF_XCORR_COMPLETE;
  out->complete_seq = complete_seq;
  if (rt::drop_complete_for_test(static_cast<uint32_t>(edge), out->complete_seq)) {
    rt::print_pending_warnings();
    return 0;
  }
  if (fresh > 0) {
    rcllf_tp_carrier c{};
    c.edge = static_cast<uint32_t>(edge);
    c.op = RCLLF_CARRIER_EMIT;
    c.count = fresh;
    c.release_tag_time = tag.first;
    ros2_lf_binding::semtrace::carrier(c);
    ros2_lf_binding::trace_corr(
      "{\"event\":\"corr\",\"kind\":\"emit_remote\",\"edge\":" + std::to_string(edge) +
      ",\"count\":" + std::to_string(fresh) + ",\"records\":" + std::to_string(recs.size()) +
      "," + ros2_lf_binding::tag_json() + "}");
  }
  rt::print_pending_warnings();
  return 1;
}

}  // namespace

namespace
{
/// One trace line per record a refused drain ends, keyed by (gid,
/// ordinal), with its release tag, the stop tag and the reason. A carrier
/// record ends schedule_refused, a terminal one (already lost) undelivered.
void trace_refused_entries(uint32_t m)
{
  std::vector<ros2_lf_binding::corr::Queued> terminal;
  const auto carrier = rt::table().carrier_entries(m, &terminal);
  const int64_t start = ros2_lf_binding::lf_start_tag().first;
  const auto stop = ros2_lf_binding::lf_stop_tag();
  auto line = [&](const ros2_lf_binding::corr::Queued & q, const char * outcome) {
      const bool past = q.release_ns > stop.first ||
        (q.release_ns == stop.first && q.release_micro > stop.second);
      const char * reason =
        past ? "release tag after the stop tag" : "lf_schedule refused at or before the stop tag";
      ros2_lf_binding::trace_corr(
        "{\"event\":\"corr\",\"kind\":\"refused\",\"edge\":" + std::to_string(m) +
        ",\"gid\":\"" + ros2_lf_binding::corr::gid_hex(q.token.gid) + "\",\"ordinal\":" +
        std::to_string(q.token.ordinal) + ",\"outcome\":\"" + outcome +
        "\",\"release_elapsed\":" + std::to_string(q.release_ns - start) +
        ",\"release_microstep\":" + std::to_string(q.release_micro) + ",\"stop_elapsed\":" +
        std::to_string(stop.first - start) + ",\"stop_microstep\":" + std::to_string(stop.second) +
        ",\"reason\":\"" + reason + "\"," + ros2_lf_binding::tag_json() + "}");
    };
  for (const auto & q : carrier) {
    line(q, "schedule_refused");
  }
  for (const auto & q : terminal) {
    line(q, "undelivered");
  }
}
}  // namespace

extern "C" {

uint32_t ros2_lf_corr_flush_remote(void * /*self*/, int edge, rcllf_xcorr_t * out)
{
  // The flush runs at (t + 1 ns, 0) and sends the records of time t.
  auto tag = ros2_lf_binding::lf_current_tag();
  tag.first -= 1;
  return send_xcorr(edge, tag, true, out);
}

uint32_t ros2_lf_corr_send_remote(void * /*self*/, int edge, rcllf_xcorr_t * out)
{
  // d = 0, the publishing reaction sends the records of its own tag
  // over `after 0`; they land on (t, m + 1). d > 0: the same over
  // `after d`; they land on (t + d, k) for the k-th message of t.
  // flush_due only takes burst count of this reaction, its result is
  // not needed.
  const auto tag = ros2_lf_binding::lf_current_tag();
  rt::table().flush_due(static_cast<uint32_t>(edge), tag.first);
  return send_xcorr(edge, tag, false, out);
}

void ros2_lf_xfed_legacy_sent(const char * port, uint32_t max_per_time)
{
  static rt::LegacyGuard guard;
  static std::mutex mu;
  const auto tag = ros2_lf_binding::lf_current_tag();
  uint32_t n = 0;
  {
    std::lock_guard<std::mutex> lk(mu);
    n = guard.note(port, tag.first, tag.second);
  }
  if (n > max_per_time) {
    xfed_fatal(
      std::string("legacy cross-federate port '") + port + "' written at " + std::to_string(n) +
      " microsteps of time " + std::to_string(tag.first) + ". Its `after` link maps them to one "
      "tag and " + (max_per_time < rt::LegacyGuard::kMaxPerTime ?
      "under decentralized coordination the receiver judges the second message tardy and "
      "moves or drops it" :
      "the receiver would merge the third message"));
  }
}

}  // extern "C"

namespace
{

/// Account one COMPLETE message on ingress edge `edge` at tag time
/// `now`. Traces the completion and every CONTROL_FAILURE (a completion
/// sequence number that never arrived, so the receiver cannot tell what that
/// activation published), applies control_failure_policy, and returns whether
/// the message's records are new (false: a repeated completion number).
bool note_complete_message(int edge, const rcllf_xcorr_t & x, int64_t now)
{
  const std::string E = std::to_string(edge);
  const auto res = rt::table().note_complete(static_cast<uint32_t>(edge), x.complete_seq);
  // The sender stamped send_phys with its Table clock right before lf_set,
  // so this is the time from send to settle on this clock.
  const int64_t wait = rt::table_clock() - x.send_phys;
  ros2_lf_binding::trace_corr(
    "{\"event\":\"corr\",\"kind\":\"complete\",\"edge\":" + E + ",\"seq\":" +
    std::to_string(x.complete_seq) + ",\"count\":" + std::to_string(x.count) +
    ",\"pub_ns\":" + std::to_string(x.pub_time) +
    ",\"duplicate\":" + (res.duplicate ? "true" : "false") +
    ",\"settle_wait_ns\":" + std::to_string(wait) + "," + ros2_lf_binding::tag_json() + "}");
  for (const uint64_t seq : res.control_failures) {
    RCLCPP_ERROR(
      rclcpp::get_logger("ros2_lf_binding.corr"),
      "rcllf corr: CONTROL_FAILURE edge %d: sender activation %llu has no COMPLETE record "
      "(next seen %llu at time %lld)", edge,
      static_cast<unsigned long long>(seq),  // NOLINT(runtime/int)
      static_cast<unsigned long long>(x.complete_seq),  // NOLINT(runtime/int)
      static_cast<long long>(now));  // NOLINT(runtime/int)
    ros2_lf_binding::trace_corr(
      "{\"event\":\"corr\",\"kind\":\"control_failure\",\"edge\":" + E +
      ",\"seq\":" + std::to_string(seq) + ",\"next_seq\":" + std::to_string(x.complete_seq) +
      "," + ros2_lf_binding::tag_json() + "}");
  }
  if (!res.control_failures.empty() && edge_control_stop(edge)) {
    control_failure_stop(edge);
  }
  // A repeated completion already arrived its records once.
  return !res.duplicate;
}

int64_t arrive_remote_impl(int edge, const rcllf_xcorr_t * x)
{
  const int64_t now = ros2_lf_binding::lf_current_tag().first;
  const std::string E = std::to_string(edge);
  // Every message carries one or more records. An
  // activation that published nothing sends no message, COMPLETE or not.
  const bool complete = (x->flags & RCLLF_XCORR_COMPLETE) != 0;
  if (x->magic != RCLLF_XCORR_MAGIC || x->count == 0 || x->count > RCLLF_XCORR_MAX) {
    xfed_fatal(
      "edge " + E + " cross-federate message with magic " + std::to_string(x->magic) +
      " and count " + std::to_string(x->count) + " (layout or byte-order mismatch)");
  }
  const int64_t d = edge_delay_ns(edge);
  // On a decentralized link the RTI gives no
  // guarantee, so a record after its intended tag is dropped and its message
  // reported lost at this tag. Centralized it stays fatal.
  const int64_t due = x->pub_time + d;
  const bool tardy = now > due && edge_tardy_drop(edge);
  if (due != now && !tardy) {
    xfed_fatal(
      "edge " + E + " cross-federate records of time " + std::to_string(x->pub_time) +
      " arrived at " + std::to_string(now) + ", not at publish time + " + std::to_string(d) +
      " ns");
  }
  // Over a zero-delay federated connection the records arrive at their
  // publication tag (t, m) itself, microstep included.
  const uint32_t now_micro = ros2_lf_binding::lf_current_tag().second;
  if (!tardy && rt::table().zero_link(static_cast<uint32_t>(edge)) &&
    now_micro != x->pub_microstep)
  {
    xfed_fatal(
      "edge " + E + " cross-federate records of tag (" + std::to_string(x->pub_time) + ", " +
      std::to_string(x->pub_microstep) + ") arrived at microstep " + std::to_string(now_micro) +
      ", not at their publication tag over a zero-delay link");
  }
  // Another host needs a declared bound eps on the offset of the clocks.
  static const rt::XfedClockBound bound = rt::xfed_clock_bound();
  static const std::optional<std::array<uint8_t, 16>> own = rt::read_boot_id(rt::kBootIdPath);
  const bool same_boot = rt::xfed_same_boot(x->boot_id, own);
  const std::string host = rt::xfed_host_problem(same_boot, bound);
  if (!host.empty()) {
    xfed_fatal("edge " + E + " " + host);
  }
  // Startup set the declared bound, the first record tells whether the
  // publisher shares this clock.
  const int64_t eps =
    rt::xfed_judge_bound(rt::table(), static_cast<uint32_t>(edge), same_boot, bound);
  if (complete && !note_complete_message(edge, *x, now)) {
    return -1;
  }
  const std::vector<ros2_lf_binding::corr::XRecord> recs = rt::unpack_xcorr(*x);
  // The publisher stamped r.phys with its Table clock, the
  // logical tag in a fast federate, so compare with this federate's own.
  const int64_t phys_now = rt::table_clock();
  for (const auto & r : recs) {
    if (!rt::xfed_record_beyond_bound(r.phys, phys_now, eps)) {
      continue;
    }
    if (!bound.declared) {
      xfed_fatal(
        "edge " + E + " record stamped at " + std::to_string(r.phys) +
        " ns, after this host's physical time");
    }
    rt::table().note_clock_skew(static_cast<uint32_t>(edge));
  }
  rcllf_tp_carrier c{};
  c.edge = static_cast<uint32_t>(edge);
  c.op = RCLLF_CARRIER_ARRIVE;
  c.count = x->count;
  // A deferred ingress edge releases at its cutoff tag, now + T,
  // checked once and used for the trace and the table alike.
  int64_t extra = 0;
  int64_t release = 0;
  if (!rt::release_tag(
      now, 0, rt::table().release_extra_ns(static_cast<uint32_t>(edge)), &extra, &release))
  {
    rt::release_overflow(edge, now);
    return -1;
  }
  c.release_tag_time = release;
  ros2_lf_binding::semtrace::carrier(c);
  trace_release_key(edge, x->count, x->pub_microstep, release, true);
  const bool wake = rt::table().arrive_remote(
    static_cast<uint32_t>(edge), recs, x->pub_time, release, x->pub_microstep);
  if (tardy) {
    rt::table().terminate_tardy(static_cast<uint32_t>(edge), recs);
    ros2_lf_binding::trace_corr(
      "{\"event\":\"corr\",\"kind\":\"tardy\",\"edge\":" + E + ",\"count\":" +
      std::to_string(recs.size()) + ",\"intended_ns\":" + std::to_string(x->pub_time + d) +
      ",\"late_ns\":" + std::to_string(now - (x->pub_time + d)) + "," +
      ros2_lf_binding::tag_json() + "}");
  }
  return wake ? extra : -1;
}

/// The bound subscription of a drain's RID, or none.
rclcpp::SubscriptionBase::SharedPtr silence_sub(int reaction_id)
{
  if (reaction_id < 0 ||
    reaction_id >= static_cast<int>(ros2_lf_binding::g_handle_table.size()))
  {
    return nullptr;
  }
  ros2_lf_binding::bind_late_handle(reaction_id);  // as the dispatch does
  const auto & entry = ros2_lf_binding::g_handle_table[reaction_id];
  return entry.kind == ros2_lf_binding::HandleKind::SUBSCRIPTION ?
         entry.subscription.lock() : nullptr;
}

/// Arm the window once the drain's subscription is bound. It is armed
/// when the subscription declares a QoS deadline D and registered a
/// requested-deadline-missed handler (the declaration that the edge is
/// periodic), with its first window starting at the start tag.
void silence_decide(
  ros2_lf_binding::silence_deadline::Slot * slot, int reaction_id, int64_t start_ns)
{
  const auto sub = silence_sub(reaction_id);
  if (!sub) {
    return;  // not bound yet (a lifecycle node): decided at a later drain
  }
  slot->decided = true;
  const auto & handlers = sub->get_event_handlers();
  if (handlers.find(RCL_SUBSCRIPTION_REQUESTED_DEADLINE_MISSED) == handlers.end()) {
    return;
  }
  const int64_t d = ros2_lf_binding::silence_deadline::deadline_ns(
    sub->get_actual_qos().get_rmw_qos_profile().deadline);
  if (d > 0) {
    slot->window.arm(d, start_ns);
  }
}

/// Run the subscription's deadline handler once per window that ended
/// with no record. The first window started at `ref_ns` (the last record's tag
/// time or the start tag), each is `period_ns` long. Like a missing record's
/// call, it runs at this tag with a logical count, under the drain's
/// origin, and never when the lifecycle node is inactive or shutdown began.
void silence_fire(
  void * self, uint32_t edge, int reaction_id, uint32_t windows, int64_t ref_ns,
  int64_t period_ns, int64_t start_ns)
{
  const auto sub = silence_sub(reaction_id);
  if (!sub) {
    return;
  }
  const auto & handlers = sub->get_event_handlers();
  const auto it = handlers.find(RCL_SUBSCRIPTION_REQUESTED_DEADLINE_MISSED);
  if (it == handlers.end()) {
    return;
  }
  auto & entry = ros2_lf_binding::g_handle_table[reaction_id];
  auto & st = ros2_lf_binding::state();
  const bool active = ros2_lf_binding::lifecycle_admit(reaction_id);
  for (uint32_t k = 0; k < windows; ++k) {
    const int64_t end_ns = ref_ns + static_cast<int64_t>(k + 1) * period_ns;
    // No record, so no edge on the dispatch: outcome NONE, as a timer's.
    rt::DispatchTrace dt(reaction_id, RCLLF_ENTRY_CORR_SUB);
    ros2_lf_binding::UserCallbackScope user;
    const char * hook = "deadline";
    int32_t total = 0;
    if (!active) {
      hook = "inactive";
    } else if (!user.admitted()) {
      hook = "shutdown";
    } else {
      {
        std::lock_guard<std::mutex> lk(st.missing_mu);
        total = ++st.deadline_count.at(*sub);
      }
      dt.set_ran(true);
      ros2_lf_binding::trace_callback_start(
        "ros2_lf_corr_drain", reaction_id, entry.node_class, entry.callback_name);
      rt::OriginScope origin(self, reaction_id);
      rclcpp::QOSDeadlineRequestedInfo info{};
      info.total_count = total;
      info.total_count_change = 1;
      it->second->execute(std::make_shared<rclcpp::QOSDeadlineRequestedInfo>(info));
    }
    // Once per edge at WARN, so a silent producer is visible without traces.
    static std::mutex warned_mu;
    static std::set<uint32_t> warned;
    bool first = false;
    {
      std::lock_guard<std::mutex> lk(warned_mu);
      first = warned.insert(edge).second;
    }
    if (first) {
      RCLCPP_WARN(
        ros2_lf_binding::corr_logger(),
        "rcllf corr: edge %u (%s on '%s') delivered no record in the %lld ns deadline window "
        "ending at elapsed %lld ns; its deadline handler runs at every further window while "
        "the edge stays silent", edge, entry.node_class.c_str(),
        sub->get_topic_name(), static_cast<long long>(period_ns),  // NOLINT(runtime/int)
        static_cast<long long>(end_ns - start_ns));  // NOLINT(runtime/int)
    }
    const int64_t window_start = end_ns - period_ns - start_ns;
    ros2_lf_binding::trace_corr(
      "{\"event\":\"corr\",\"kind\":\"silence_deadline\",\"edge\":" +
      std::to_string(edge) + ",\"window_start_elapsed\":" + std::to_string(window_start) +
      ",\"window_end_elapsed\":" + std::to_string(end_ns - start_ns) + ",\"period_ns\":" +
      std::to_string(period_ns) + ",\"hook\":\"" + hook + "\",\"total\":" +
      std::to_string(total) + "," + ros2_lf_binding::tag_json() + "}");
  }
}

}  // namespace

extern "C" {

int64_t ros2_lf_corr_arrive_remote(void * /*self*/, int edge, const rcllf_xcorr_t * x)
{
  return arrive_remote_impl(edge, x);
}

int ros2_lf_message_lost_context(rcllf_lost_ctx_t * out)
{
  if (!t_lost_ctx_valid || out == nullptr) {
    return 0;
  }
  *out = t_lost_ctx;
  return 1;
}

int64_t ros2_lf_corr_drain(void * self, int edge, int reaction_id, const char * /*topic*/)
{
  if (!ros2_lf_binding::require_lf_worker("ros2_lf_corr_drain", reaction_id)) {
    return -1;
  }
  // The drain reaction raises its legacy stub ports by the
  // publishes of this drain only (ros2_lf_topic_sent), as an invoke does.
  ros2_lf_binding::corr_rt::topic_sent_reset();
  ros2_lf_binding::lf_time_advance_ros_clock();
  const auto e = static_cast<uint32_t>(edge);
  const auto tag = ros2_lf_binding::lf_current_tag();
  const int64_t now = tag.first;
  // worker lag (physical minus logical time) at drain start, after
  // the join and at the single exit, whether or not a token was drained.
  auto note_lag = [&](const char * point) {
      if (rt::fast_federate()) {
        return;  // physical minus logical time means nothing in fast mode
      }
      rt::table().note_lag(e, now, ros2_lf_binding::lf_time_physical() - now, point);
    };
  // The logical deadline window of this subscription
  // (silence_deadline.hpp). A silence tick (the startup arm at the start tag,
  // or a window end this edge scheduled) that drains no record is no
  // dispatch, so its worker lag is not noted: a drain that only checks the
  // window leaves the lag statistics unchanged.
  namespace sd = ros2_lf_binding::silence_deadline;
  sd::Slot & silence = sd::slot(e);
  // The queued event of this tag, if one triggered this drain, is spent.
  sd::drained(silence, tag);
  const int64_t start_ns = std::max<int64_t>(0, ros2_lf_binding::lf_start_tag().first);
  const bool first_drain = !silence.started;
  silence.started = true;
  const bool tick = silence.ticks.erase(now) > 0 || (first_drain && now == start_ns);
  const int64_t entry_lag =
    tick && !rt::fast_federate() ? ros2_lf_binding::lf_time_physical() - now : 0;
  bool lag_started = !tick;
  if (!tick) {
    note_lag("start");
  }
  if (!silence.decided) {
    silence_decide(&silence, reaction_id, start_ns);
  }
  auto & st = ros2_lf_binding::state();
  // Due when its release tag is at most this tag.
  // Every record due at this tag is delivered
  // at this tag, in one firing, one callback (or missing handler) invocation
  // per record, in (release tag, rank, ordinal) order. The wake below re-arms
  // only for records released later than this tag.
  for (auto tok = rt::table().pop_released(e, now, tag.second); tok;
    tok = rt::table().pop_released(e, now, tag.second))
  {
    // `e` leads a fan-in group, the token's own edge is its member's.
    // The queue, the wake, the reader and the lag stay on the lead.
    const uint32_t te = tok->edge;
    if (!lag_started) {
      lag_started = true;
      if (!rt::fast_federate()) {
        rt::table().note_lag(e, now, entry_lag, "start");
      }
    }
    // Any record, matched or missing, restarts the window; a missing
    // one runs the deadline handler below, so its window never reports again.
    silence.window.on_record(now);
    rcllf_tp_carrier c{};
    c.edge = te;
    c.op = RCLLF_CARRIER_DRAIN;
    c.count = 1;
    c.release_tag_time = now;
    ros2_lf_binding::semtrace::carrier(c);
    rt::DispatchTrace dt(reaction_id, RCLLF_ENTRY_CORR_SUB, te, &tok->gid, tok->ordinal);
    const auto t0 = std::chrono::steady_clock::now();
    Outcome outcome = Outcome::UNBOUND;
    const char * missing_hook = "none";
    uint8_t missing_hook_code = RCLLF_MISSING_HOOK_NONE;  // wire copy
    std::vector<std::string> missing_hooks;  // every hook that ran, in call order
    ros2_lf_binding::HandleEntry * entry = nullptr;
    bool active = true;
    if (reaction_id >= 0 &&
      reaction_id < static_cast<int>(ros2_lf_binding::g_handle_table.size()))
    {
      // A lifecycle node that is not active at this tag joins the
      // sample, so it does not linger, and runs no callback.
      active = ros2_lf_binding::lifecycle_admit(reaction_id);
      ros2_lf_binding::bind_late_handle(reaction_id);
      entry = &ros2_lf_binding::g_handle_table[reaction_id];
    }
    rclcpp::SubscriptionBase::SharedPtr sub;
    if (entry != nullptr && entry->kind == ros2_lf_binding::HandleKind::SUBSCRIPTION) {
      sub = entry->subscription.lock();
    }
    if (const auto settled = rt::table().rebind_settle(*tok, sub != nullptr)) {
      // A lifecycle subscription made or reset in a hook. Its record
      // was published to a reader the node dropped or replaced, or before any
      // reader existed, or the edge refused its reader: settled, never joined.
      outcome = *settled;
    } else if (!sub) {
      // A late entry's lifecycle node has no subscription now, so a stock
      // node would not receive the sample either: no ordering defect.
      if (entry == nullptr || !entry->late) {
        ros2_lf_binding::trace_unbound("ros2_lf_corr_drain", reaction_id);
      }
      rt::table().mark(*tok, Outcome::UNBOUND);
    } else {
      // A local edge was decided when its publish returned (the
      // publish-time take), so its join never waits.
      const bool local = rt::table().local_now(te);
      const int64_t bound_ms = local ? 0 :
        ros2_lf_binding::take_timeout_ms_env().value_or(entry->take_timeout_ms);
      ros2_lf_binding::corr::Sample sample;
      uint64_t retained_id = 0;
      outcome = rt::table().join(
        *tok, std::chrono::milliseconds(bound_ms), &sample, &retained_id);
      note_lag("join");
      ros2_lf_binding::stop_progress();  // a dispatch that returns is progress
      dt.set_join_wait(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now() - t0).count());
      dt.set_retained(retained_id);
      // A matched sample after shutdown began is not handed to user code.
      ros2_lf_binding::UserCallbackScope user;
      if (!active) {
        ros2_lf_binding::trace_lifecycle_gated(
          "ros2_lf_corr_drain", reaction_id, entry->node_class, entry->callback_name,
          outcome == Outcome::MATCHED);
      } else if (outcome == Outcome::MATCHED && user.admitted()) {
        dt.set_ran(true);
        const auto info = std::static_pointer_cast<rclcpp::MessageInfo>(sample.info);
        ros2_lf_binding::trace_callback_start(
          "ros2_lf_corr_drain", reaction_id, entry->node_class, entry->callback_name,
          info->get_rmw_message_info());
        rt::OriginScope origin(self, reaction_id);
        // A BNA policy reads this dispatch's tag and key in add<i>.
        ros2_lf_binding::bna_rt::DispatchScope bna(
          reaction_id, ros2_lf_binding::corr::gid_hex(tok->gid), tok->ordinal);
        // A run closer than the declared min input period is counted.
        ros2_lf_binding::input_period::observe_message(reaction_id, *info);
        sub->handle_message(sample.message, *info);
      } else if (ros2_lf_binding::corr::is_missing(outcome)) {
        // the missing message is delivered at its tag through the
        // subscription's requested-deadline-missed handler, with a logical
        // count (one per missing message), never a physical deadline.
        // The message_lost handler, if registered, runs in the same
        // reaction with the same count. Neither handler is ever waited on, so
        // no physical DDS event reaches either one.
        const auto & handlers = sub->get_event_handlers();
        auto handler = [&handlers](rcl_subscription_event_type_t t) {
            auto it = handlers.find(t);
            return it == handlers.end() ? nullptr : it->second;
          };
        const auto h_deadline = handler(RCL_SUBSCRIPTION_REQUESTED_DEADLINE_MISSED);
        const auto h_lost = handler(RCL_SUBSCRIPTION_MESSAGE_LOST);
        if (!h_deadline && !h_lost) {
          missing_hook = "none";
          missing_hook_code = RCLLF_MISSING_HOOK_NONE;
        } else if (!user.admitted()) {
          missing_hook = "shutdown";
          missing_hook_code = RCLLF_MISSING_HOOK_SHUTDOWN;
        } else {
          int32_t total = 0;
          int32_t deadline_total = 0;
          {
            std::lock_guard<std::mutex> lk(st.missing_mu);
            total = ++st.missing_count.at(*sub);
            deadline_total = ++st.deadline_count.at(*sub);
          }
          dt.set_ran(true);
          ros2_lf_binding::trace_callback_start(
            "ros2_lf_corr_drain", reaction_id, entry->node_class, entry->callback_name);
          rt::OriginScope origin(self, reaction_id);
          // The intended tag of the missing message, for the callbacks
          // (ros2_lf_message_lost_context).
          const int64_t pt = rt::table().pub_tag(*tok);
          rcllf_lost_ctx_t ctx{};
          const int64_t t_start = std::max<int64_t>(0, ros2_lf_binding::lf_start_tag().first);
          ctx.intended_elapsed_ns =
            pt < 0 ? -1 : pt + edge_delay_ns(static_cast<int>(te)) - t_start;
          ctx.ordinal = tok->ordinal;
          std::memcpy(ctx.gid, tok->gid.data(), sizeof(ctx.gid));
          ctx.tardy = rt::table().is_tardy(*tok) ? 1 : 0;
          // The physical time the missing-message handlers ran,
          // on the trace line below. The clock is
          // read only when that line is written (RCLLF_TRACE_CALLBACKS=1), so
          // a run without the trace makes no extra clock call around its
          // handlers.
          const bool timed = ros2_lf_binding::trace_callbacks_enabled();
          std::chrono::steady_clock::time_point h0{};
          if (timed) {
            h0 = std::chrono::steady_clock::now();
          }
          {
            LostCtxScope lost_ctx(ctx);
            if (h_deadline) {
              rclcpp::QOSDeadlineRequestedInfo info{};
              info.total_count = deadline_total;
              info.total_count_change = 1;
              h_deadline->execute(std::make_shared<rclcpp::QOSDeadlineRequestedInfo>(info));
              missing_hooks.emplace_back("deadline");
            }
            // The deadline callback may itself begin shutdown, and the gate closes
            // synchronously in rclcpp's pre-shutdown callback. Recheck
            // it so no user callback runs after shutdown has begun.
            if (h_lost && !ros2_lf_binding::g_user_callbacks_closed.load()) {
              rclcpp::QOSMessageLostInfo info{};
              info.total_count = static_cast<size_t>(total);
              info.total_count_change = 1;
              h_lost->execute(std::make_shared<rclcpp::QOSMessageLostInfo>(info));
              missing_hooks.emplace_back("message_lost");
            }
          }
          const int64_t handler_ns = timed ?
            std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - h0).count() : -1;
          // Backward compatible: the first callback that ran, deadline first.
          missing_hook = h_deadline ? "deadline" : "message_lost";
          missing_hook_code =
            h_deadline ? RCLLF_MISSING_HOOK_DEADLINE : RCLLF_MISSING_HOOK_MESSAGE_LOST;
          // One record per missing message whose hooks completed,
          // for the oracle. `hooks` lists every callback that ran.
          if (timed) {
            ros2_lf_binding::trace_corr(
              "{\"event\":\"corr\",\"kind\":\"missing_hook\",\"edge\":" + std::to_string(te) +
              ",\"gid\":\"" + ros2_lf_binding::corr::gid_hex(tok->gid) + "\",\"ordinal\":" +
              std::to_string(tok->ordinal) + ",\"total\":" + std::to_string(total) +
              ",\"hooks\":" + hooks_json(missing_hooks) + ",\"handler_ns\":" +
              std::to_string(handler_ns) + "}");
          }
        }
        // Fix 6: after the handlers, a declared BNA input drain reports
        // the missing sample to its engine, which ends it as data, not as a
        // second handler call. With the lost message's
        // publish tag, which an input with a declared max_stamp_lag turns into
        // a lower bound of its header stamp.
        ros2_lf_binding::bna_rt::on_missing(
          reaction_id, ros2_lf_binding::corr::gid_hex(tok->gid), tok->ordinal,
          rt::table().pub_tag(*tok));
      }
    }
    dt.set_outcome(static_cast<uint8_t>(outcome));
    const auto wait_us = std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now() - t0).count();
    const int64_t cutoff = rt::table().cutoff(*tok);
    const int64_t start = now - ros2_lf_binding::lf_elapsed_tag().first;
    // The JSON's cutoff and missing_hook, on the LTTng dispatch_end too.
    dt.set_cutoff(cutoff == ros2_lf_binding::corr::kNoCutoff ? -1 : cutoff);
    dt.set_missing_hook(
      ros2_lf_binding::corr::is_missing(outcome) ?
      missing_hook_code : static_cast<uint8_t>(RCLLF_MISSING_HOOK_NA));
    ros2_lf_binding::trace_corr(
      "{\"event\":\"corr\",\"kind\":\"dispatch\",\"edge\":" + std::to_string(te) +
      ",\"gid\":\"" + ros2_lf_binding::corr::gid_hex(tok->gid) + "\",\"ordinal\":" +
      std::to_string(tok->ordinal) + ",\"outcome\":\"" +
      ros2_lf_binding::corr::outcome_name(outcome) + "\"," + ros2_lf_binding::tag_json() +
      ",\"cutoff_elapsed\":" +
      std::to_string(cutoff == ros2_lf_binding::corr::kNoCutoff ? -1 : cutoff - start) +
      ",\"missing_hook\":\"" +
      (ros2_lf_binding::corr::is_missing(outcome) ? missing_hook : "n/a") +
      "\",\"missing_hooks\":" + hooks_json(missing_hooks) + ",\"wait_us\":" +
      std::to_string(wait_us) + "}");
    if (st.drain_delay_ms > 0 && tok->ordinal == st.drain_delay_ordinal) {
      bool empty = true;
      const auto n = static_cast<uint32_t>(rt::table().edge_count());
      for (uint32_t i = 0; i < n; ++i) {
        empty = empty && rt::table().carrier_size(i) == 0;
      }
      if (empty) {  // test hook: a slow worker in the last drain of its tag
        std::this_thread::sleep_for(std::chrono::milliseconds(st.drain_delay_ms));
      }
    }
    // B_e is per callback invocation, and this loop runs one per record.
    rt::table().end_invocation();
  }
  // The windows that ended by this tag with no record, one deadline
  // call each, after every record due at this tag was drained.
  const int64_t window_ref = silence.window.ref_ns();
  if (const uint32_t windows = silence.window.take_elapsed(now)) {
    silence_fire(self, e, reaction_id, windows, window_ref, silence.window.period_ns(), start_ns);
  }
  rt::print_pending_warnings();
  if (lag_started) {
    note_lag("complete");
  }
  const int64_t record_wake = rt::table().next_wake(e, now);
  const int64_t silence_wake =
    sd::silence_wake(silence.window, now, ros2_lf_binding::lf_stop_tag().first);
  const int64_t w = sd::combine_wake(record_wake, silence_wake);
  if (w >= 0 && w == silence_wake && w > 0) {
    silence.ticks.insert(now + w);
  }
  return w;
}

int64_t ros2_lf_corr_claim_wake(int edge, int64_t w)
{
  if (w < 0 || edge < 0) {
    return w;
  }
  return ros2_lf_binding::silence_deadline::claim_wake(
    ros2_lf_binding::silence_deadline::slot(static_cast<uint32_t>(edge)),
    ros2_lf_binding::lf_current_tag(), w);
}

void ros2_lf_corr_schedule_refused(int edge)
{
  // One log line per refusal with the current and the stop tag, as
  // diagnostic context. The line does not name the reason: reactor-c 2f63540d
  // lib/schedule.c returns 0 both past the stop tag and for a same-tag
  // conflict, so a stop tag still FOREVER rules the stop out, and a set stop
  // tag at the current tag only makes the stop the likely cause.
  {
    const auto tag = ros2_lf_binding::lf_current_tag();
    const auto stop = ros2_lf_binding::lf_stop_tag();
    RCLCPP_INFO(
      ros2_lf_binding::corr_logger(),
      "rcllf corr: {\"event\":\"schedule_refused\",\"edge\":%d,\"tag_ns\":%lld,\"micro\":%u,"
      "\"stop_ns\":%lld,\"stop_micro\":%u,\"carrier\":%zu}",
      edge, static_cast<long long>(tag.first), tag.second,  // NOLINT(runtime/int)
      static_cast<long long>(stop.first), stop.second,  // NOLINT(runtime/int)
      rt::table().carrier_size(static_cast<uint32_t>(edge)));
  }
  // The drain action of a fan-in group is its lead's; every member's
  // carrier ends refused, each traced on its own edge.
  for (const uint32_t m : rt::table().group_members(static_cast<uint32_t>(edge))) {
    rcllf_tp_carrier c{};
    c.edge = m;
    c.op = RCLLF_CARRIER_REFUSED;
    c.count = static_cast<uint32_t>(rt::table().carrier_size(m));
    c.release_tag_time = ros2_lf_binding::lf_current_tag().first;
    ros2_lf_binding::semtrace::carrier(c);
    if (ros2_lf_binding::trace_callbacks_enabled()) {
      trace_refused_entries(m);
    }
  }
  // The stop tag decides which refused tokens the stop ended; outside
  // LF (-1) no stop tag is known.
  const auto stop = ros2_lf_binding::lf_stop_tag();
  if (stop.first < 0) {
    rt::table().schedule_refused(static_cast<uint32_t>(edge));
  } else {
    rt::table().schedule_refused(static_cast<uint32_t>(edge), stop.first, stop.second);
  }
}

void ros2_lf_corr_close(int edge)
{
  // Only mark the edge. LF orders the reactions of different
  // reactors at one tag only by dependencies, and this reaction has no
  // effects, so another reactor of the process may still publish at the stop
  // tag after it. The one reconcile runs in ros2_lf_runtime_shutdown, after LF
  // returned and every reaction of the stop tag ran.
  auto & st = ros2_lf_binding::state();
  const auto stop = ros2_lf_binding::lf_stop_tag();
  std::lock_guard<std::mutex> lk(st.reg_mu);
  if (edge >= 0 && static_cast<size_t>(edge) < st.edges.size()) {
    st.edges[edge].closed = true;
  }
  if (stop.first >= 0) {
    st.close_stop_time = stop.first;
    st.close_stop_micro = stop.second;
  }
}

}  // extern "C"

// Read-only tag for a drop-injection shim preloaded into a benchmark run.
// Returns 1 with the elapsed tag of the dispatch publishing on this thread, else 0
// with the current elapsed tag, or -1 outside an LF program.
extern "C" int rcllf_publish_tag(int64_t * elapsed_ns, uint32_t * microstep)
{
  const auto now = ros2_lf_binding::lf_elapsed_tag();
  if (now.first < 0) {
    return -1;
  }
  if (ros2_lf_binding::t_dispatch_id == 0) {
    *elapsed_ns = now.first;
    *microstep = now.second;
    return 0;
  }
  const int64_t start = ros2_lf_binding::lf_current_tag().first - now.first;
  *elapsed_ns = ros2_lf_binding::t_dispatch_time - start;
  *microstep = ros2_lf_binding::t_dispatch_micro;
  return 1;
}

Ros2LfNodeConstructionScope::Ros2LfNodeConstructionScope(const std::string & binding_key)
: previous_(ros2_lf_binding::t_construct_key)
{
  ros2_lf_binding::t_construct_key = binding_key;
}

Ros2LfNodeConstructionScope::~Ros2LfNodeConstructionScope()
{
  // A TransformListener's group leaves its executor before any message
  // can reach the Buffer outside LF.
  ros2_lf_binding::detach_tf2_listener_groups(ros2_lf_binding::t_construct_key);
  ros2_lf_binding::t_construct_key = previous_;
}
