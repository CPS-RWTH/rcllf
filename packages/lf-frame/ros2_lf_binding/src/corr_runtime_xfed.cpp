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

/// @file corr_runtime_xfed.cpp
/// @brief Correspondence runtime: cross-federate checks (clock bound,
///        host identity, peer presence) and the remote-record packing.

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

std::optional<std::array<uint8_t, 16>> read_boot_id(const std::string & path)
{
  // Fail closed: a missing, short, long or non-hex id gives
  // nothing, never the all-zero id two such hosts would share.
  std::ifstream f(path);
  std::string text;
  if (!f || !std::getline(f, text)) {
    return std::nullopt;
  }
  std::array<uint8_t, 16> b{};
  size_t digits = 0;
  for (const char c : text) {
    if (c == '-') {
      continue;
    }
    int v = -1;
    if (c >= '0' && c <= '9') {
      v = c - '0';
    } else if (c >= 'a' && c <= 'f') {
      v = c - 'a' + 10;
    } else if (c >= 'A' && c <= 'F') {
      v = c - 'A' + 10;
    }
    if (v < 0 || digits >= 2 * b.size()) {
      return std::nullopt;
    }
    b[digits / 2] = static_cast<uint8_t>((b[digits / 2] << 4) | v);
    ++digits;
  }
  if (digits != 2 * b.size()) {
    return std::nullopt;
  }
  return b;
}

std::string xfed_clock_problem(const std::string & boot_id_path, bool synchronized)
{
  if (synchronized || read_boot_id(boot_id_path)) {
    return "";
  }
  return "no 16-byte boot id in '" + boot_id_path + "', so the one-clock check cannot tell "
         "hosts apart. Declare the bound on the clock offset of the hosts with "
         "ROS2_LF_XFED_CLOCK_BOUND_NS";
}

XfedClockBound xfed_clock_bound_from(const char * bound, const char * synchronized)
{
  XfedClockBound b;
  if (bound == nullptr) {
    // A declared synchronization with no number is the zero bound.
    b.declared = synchronized != nullptr && std::strcmp(synchronized, "1") == 0;
    return b;
  }
  const char * end = bound + std::strlen(bound);
  int64_t v = -1;
  const auto r = std::from_chars(bound, end, v);
  if (bound == end || !std::isdigit(static_cast<unsigned char>(*bound)) ||
    r.ec != std::errc() || r.ptr != end)
  {
    b.problem = "ROS2_LF_XFED_CLOCK_BOUND_NS='" + std::string(bound) +
      "' is not a decimal number of nanoseconds";
    return b;
  }
  b.declared = true;
  b.eps_ns = v;
  return b;
}

XfedClockBound xfed_clock_bound()
{
  return xfed_clock_bound_from(
    std::getenv("ROS2_LF_XFED_CLOCK_BOUND_NS"), std::getenv("ROS2_LF_XFED_CLOCK_SYNCHRONIZED"));
}

std::string xfed_host_problem(bool same_boot, const XfedClockBound & bound)
{
  if (same_boot || bound.declared) {
    return "";
  }
  return "publisher runs on another host (boot id differs), the cutoff needs one clock or a "
         "declared bound on the offset of the two clocks. Set ROS2_LF_XFED_CLOCK_BOUND_NS to "
         "that bound in ns, as measured by chrony or PTP";
}

bool xfed_record_beyond_bound(int64_t phys, int64_t now, int64_t eps_ns)
{
  return phys > now && phys - now > eps_ns;
}

bool xfed_same_boot(const uint8_t * peer, const std::optional<std::array<uint8_t, 16>> & host)
{
  return host.has_value() && std::memcmp(peer, host->data(), host->size()) == 0;
}

int64_t xfed_judge_bound(
  corr::Table & t, uint32_t edge, bool same_boot, const XfedClockBound & bound)
{
  const int64_t eps = same_boot ? 0 : bound.eps_ns;
  t.set_clock_bound(edge, eps);
  return eps;
}

std::string xfed_bound_problem(int64_t eps_ns, int64_t timeout_ns)
{
  if (timeout_ns < 0 || eps_ns < timeout_ns) {
    return "";
  }
  return "the declared clock bound " + std::to_string(eps_ns) + " ns is not below T = " +
         std::to_string(timeout_ns) + " ns, so no sample is guaranteed on time";
}

bool release_tag(int64_t now, int64_t delay, int64_t extra, int64_t * wait, int64_t * release)
{
  int64_t w = 0;
  int64_t r = 0;
  if (__builtin_add_overflow(delay, extra, &w) || __builtin_add_overflow(now, w, &r)) {
    return false;
  }
  *wait = w;
  *release = r;
  return true;
}

void release_overflow(int edge, int64_t now)
{
  RCLCPP_ERROR(
    corr_logger(), "rcllf corr: edge %d release tag past %lld ns overflows int64, the arrive "
    "is refused and its records end missing", edge, static_cast<long long>(now));  // NOLINT
}

uint32_t LegacyGuard::note(const std::string & port, int64_t time, uint32_t microstep)
{
  Seen & s = seen_[port];
  if (s.count == 0 || s.time != time) {
    s = Seen{time, microstep, 1};
  } else if (s.last_micro != microstep) {
    s.last_micro = microstep;
    ++s.count;
  }
  return s.count;
}

void pack_xcorr(const std::vector<corr::XRecord> & records, rcllf_xcorr_t * out)
{
  out->count = static_cast<uint32_t>(records.size());
  for (size_t i = 0; i < records.size(); ++i) {
    std::memcpy(out->rec[i].gid, records[i].gid.data(), sizeof(out->rec[i].gid));
    out->rec[i].ordinal = records[i].ordinal;
    out->rec[i].phys = records[i].phys;
    out->rec[i].act_phys = records[i].act;
  }
}

std::vector<corr::XRecord> unpack_xcorr(const rcllf_xcorr_t & x)
{
  std::vector<corr::XRecord> recs(x.count);
  for (uint32_t i = 0; i < x.count; ++i) {
    std::memcpy(recs[i].gid.data(), x.rec[i].gid, recs[i].gid.size());
    recs[i].ordinal = x.rec[i].ordinal;
    recs[i].phys = x.rec[i].phys;
    recs[i].act = x.rec[i].act_phys;
  }
  return recs;
}

namespace
{
/// The endpoints of node `peer_fqn` among `peers`.
std::vector<const PeerEndpoint *> of_peer(
  const std::vector<PeerEndpoint> & peers, const std::string & peer_fqn)
{
  std::vector<const PeerEndpoint *> mine;
  for (const auto & p : peers) {
    if (p.node_fqn == peer_fqn) {
      mine.push_back(&p);
    }
  }
  return mine;
}

/// External endpoints never count: a match count alone is not the peer (R1-3).
std::string peer_count_problem(
  size_t mine, const std::vector<PeerEndpoint> & peers, const std::string & peer_fqn)
{
  return std::to_string(mine) + " endpoint(s) of the peer node '" + peer_fqn + "' among " +
         std::to_string(peers.size()) + " on the topic";
}
}  // namespace

std::string xfed_peer_problem(
  const std::vector<PeerEndpoint> & peers, const PeerEndpoint & local, const std::string & peer_fqn,
  bool local_is_publisher)
{
  const auto mine = of_peer(peers, peer_fqn);
  if (mine.size() != 1) {
    return peer_count_problem(mine.size(), peers, peer_fqn);
  }
  const PeerEndpoint & p = *mine.front();
  if (p.type != local.type) {
    return "the peer endpoint has type '" + p.type + "', not '" + local.type + "'";
  }
  rmw_qos_compatibility_type_t compat = RMW_QOS_COMPATIBILITY_OK;
  char reason[256] = {0};
  const rmw_qos_profile_t & pub = local_is_publisher ? local.qos : p.qos;
  const rmw_qos_profile_t & sub = local_is_publisher ? p.qos : local.qos;
  if (rmw_qos_profile_check_compatible(pub, sub, &compat, reason, sizeof(reason)) != RMW_RET_OK ||
    compat == RMW_QOS_COMPATIBILITY_ERROR)
  {
    return std::string("the peer endpoint's QoS is incompatible: ") + reason;
  }
  return "";
}

namespace
{

std::vector<PeerEndpoint> endpoints_on(
  const rcl_node_t * node, const std::string & topic,
  bool pubs)
{
  std::vector<PeerEndpoint> out;
  rcl_allocator_t alloc = rcl_get_default_allocator();
  rcl_topic_endpoint_info_array_t info = rmw_get_zero_initialized_topic_endpoint_info_array();
  const rcl_ret_t ret = pubs ?
    rcl_get_publishers_info_by_topic(node, &alloc, topic.c_str(), false, &info) :
    rcl_get_subscriptions_info_by_topic(node, &alloc, topic.c_str(), false, &info);
  if (ret != RCL_RET_OK) {
    rcl_reset_error();
    return out;
  }
  for (size_t i = 0; i < info.size; ++i) {
    const auto & x = info.info_array[i];
    std::string ns = x.node_namespace ? x.node_namespace : "";
    while (!ns.empty() && ns.back() == '/') {
      ns.pop_back();
    }
    out.push_back({ns + "/" + (x.node_name ? x.node_name : ""), x.topic_type ? x.topic_type : "",
        x.qos_profile});
  }
  if (rmw_topic_endpoint_info_array_fini(&info, &alloc) != RMW_RET_OK) {
    rcl_reset_error();
  }
  return out;
}

}  // namespace

std::string xfed_bind_peer_problem(
  const rcl_node_t * node, const std::string & topic, const std::string & peer_fqn, bool egress)
{
  const auto peers = endpoints_on(node, topic, !egress);
  if (of_peer(peers, peer_fqn).empty()) {
    return "";
  }
  const char * fqn = rcl_node_get_fully_qualified_name(node);
  const std::string self = fqn ? fqn : "";
  std::vector<PeerEndpoint> local;
  for (auto & x : endpoints_on(node, topic, egress)) {
    if (x.node_fqn == self) {
      local.push_back(x);
    }
  }
  if (local.size() != 1) {
    return std::to_string(local.size()) + " local endpoint(s) of '" + self + "'";
  }
  return xfed_peer_problem(peers, local.front(), peer_fqn, egress);
}

std::vector<size_t> publisher_match_counts(const std::string & resolved_topic)
{
  State & st = state();
  std::vector<size_t> out;
  // reg_mu is held across the counts: rcllf_gate_on_fini takes it to drop a
  // slot before the real rcl_publisher_fini runs, so no key here is freed.
  std::lock_guard<std::mutex> lk(st.reg_mu);
  for (const auto & kv : st.slots) {
    if (kv.second->topic != resolved_topic) {
      continue;
    }
    size_t n = 0;
    if (rcl_publisher_get_subscription_count(
        static_cast<const rcl_publisher_t *>(kv.first), &n) != RCL_RET_OK)
    {
      rcl_reset_error();
      n = 0;
    }
    out.push_back(n);
  }
  return out;
}

void xfed_peer_check_or_exit(int timeout_ms)
{
  State & st = state();
  std::vector<EdgeRt> edges;
  {
    std::lock_guard<std::mutex> lk(st.reg_mu);
    edges = st.edges;
  }
  // A cross-federate edge needs this host's boot id for the
  // one-clock check, unless the hosts are declared synchronized.
  // Or a declared bound on the clock offset of the hosts.
  const XfedClockBound bound = xfed_clock_bound();
  const std::string clock = !bound.problem.empty() ? bound.problem :
    xfed_clock_problem(kBootIdPath, bound.declared);
  for (const auto & e : edges) {
    if (e.spec.role == CorrEdgeRole::kLocal || clock.empty()) {
      continue;
    }
    RCLCPP_FATAL(
      corr_logger(),
      "rcllf corr: startup refused %s edge %d (global %d) on '%s': check %s: %s",
      e.spec.role == CorrEdgeRole::kEgress ? "egress" : "ingress", e.spec.edge_id,
      e.spec.global_id, e.resolved.c_str(), bound.problem.empty() ? "boot_id" : "clock_bound",
      clock.c_str());
    std::fflush(stdout);
    std::fflush(stderr);
    std::_Exit(3);
  }
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(std::max(timeout_ms, 0));
  for (const auto & e : edges) {
    if (e.spec.role == CorrEdgeRole::kLocal) {
      continue;
    }
    const bool egress = e.spec.role == CorrEdgeRole::kEgress;
    // An edge whose node is gone would start with no checked peer. Refuse it
    // like the boot id check above.
    const auto node_base = e.node.lock();
    if (!node_base) {
      RCLCPP_FATAL(
        corr_logger(),
        "rcllf corr: startup refused %s edge %d (global %d) on '%s': check peer: the node of "
        "'%s' is gone before the peer check",
        egress ? "egress" : "ingress", e.spec.edge_id, e.spec.global_id, e.resolved.c_str(),
        egress ? e.spec.pub_key.c_str() : e.spec.sub_key.c_str());
      std::fflush(stdout);
      std::fflush(stderr);
      std::_Exit(3);
    }
    const rcl_node_t * node = node_base->get_rcl_node_handle();
    const std::string self = node_base->get_fully_qualified_name();
    // A lifecycle end made in a hook (a publisher or a reader) has no
    // endpoint before tag 0: its hook runs at the startup reaction or later.
    // Without it only the peer's count is checked here; type and QoS are
    // compared when the end is bound (xfed_bind_peer_problem). A peer that is
    // a hook-made end too may be absent: a record no reader matched ends a
    // typed missing outcome, as a discovery gap does in-process.
    const bool local_rebind = egress ? e.spec.pub_rebind : e.spec.sub_rebind;
    const bool peer_rebind = egress ? e.spec.sub_rebind : e.spec.pub_rebind;
    std::string problem, deferred;
    while (true) {
      std::vector<PeerEndpoint> local;
      for (auto & x : endpoints_on(node, e.resolved, egress)) {
        if (x.node_fqn == self) {
          local.push_back(x);
        }
      }
      const auto peers = endpoints_on(node, e.resolved, !egress);
      const size_t n_peer = of_peer(peers, e.spec.peer_node).size();
      const bool peer_absent = n_peer == 0;
      if (local.empty() && local_rebind) {
        if (n_peer == 1 || (peer_absent && peer_rebind)) {
          problem.clear();
          deferred = "its local " + std::string(egress ? "publisher" : "reader") +
            " is made in a lifecycle hook";
        } else {
          deferred.clear();
          problem = peer_count_problem(n_peer, peers, e.spec.peer_node);
        }
      } else if (local.size() != 1) {
        problem = std::to_string(local.size()) + " local endpoint(s) of '" + self + "'";
      } else if (peer_absent && peer_rebind) {
        problem.clear();
        deferred = "the peer's " + std::string(egress ? "reader" : "publisher") +
          " is made in a lifecycle hook";
      } else {
        problem = xfed_peer_problem(peers, local.front(), e.spec.peer_node, egress);
      }
      if (problem.empty() || std::chrono::steady_clock::now() >= deadline) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (!deferred.empty()) {
      RCLCPP_INFO(
        corr_logger(), "rcllf corr: %s edge %d skips its peer check on '%s': %s, so it is "
        "compared with its peer when it is bound and a record it misses ends missing",
        egress ? "egress" : "ingress", e.spec.edge_id, e.resolved.c_str(), deferred.c_str());
      continue;
    }
    if (!problem.empty()) {
      RCLCPP_FATAL(
        corr_logger(),
        "rcllf corr: startup refused %s edge %d (global %d) on '%s': check peer_check: %s "
        "after %d ms", egress ? "egress" : "ingress", e.spec.edge_id,
        e.spec.global_id, e.resolved.c_str(), problem.c_str(), timeout_ms);
      std::fflush(stdout);
      std::fflush(stderr);
      std::_Exit(3);
    }
    RCLCPP_INFO(
      corr_logger(), "rcllf corr: %s edge %d found its peer '%s' on '%s'",
      egress ? "egress" : "ingress", e.spec.edge_id, e.spec.peer_node.c_str(),
      e.resolved.c_str());
  }
}

}  // namespace corr_rt
}  // namespace ros2_lf_binding
