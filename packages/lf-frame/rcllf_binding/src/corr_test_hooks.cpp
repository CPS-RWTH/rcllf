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

/// @file corr_test_hooks.cpp
/// @brief Correspondence fault-injection test hooks, keyed by (edge, ordinal).
///
/// Compiled in only with -DRCLLF_CORR_TEST_HOOKS=ON:
///   RCLLF_TEST_CORR_DROP=<edge>:<ord>[,<ord>...][;...]       lose the sample at ingress
///   RCLLF_TEST_XCORR_DROP_COMPLETE=<edge>:<seq>[,...][;...]  egress: do not send the COMPLETE
///                                    message number <seq> of <edge>
///   RCLLF_TEST_CORR_DELAY=<edge>:<ord>[,...]@<ms>[;...]      hand it to the table <ms> later
///   RCLLF_TEST_CORR_SKIP_PREDICT=<edge>:<ord>[,...][;...]    predict no expectation for it
///   RCLLF_TEST_CORR_HOOK_LOG=<path>   each hook above appends its actions (JSON lines)
/// The older hooks RCLLF_TEST_CORR_DROP_TOKEN, _DROP_SAMPLE and _DRAIN_DELAY
/// (read in startup()) are compiled in only with the option too. A build
/// without it logs an error for each hook variable that is set.

#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <chrono>
#include <fstream>
#include <mutex>
#include <thread>
#include <vector>

#include "corr_runtime_internal.hpp"

namespace rcllf_binding
{
namespace corr_rt
{
namespace
{
/// Every fault hook variable; a set one is named at startup.
constexpr const char * kHookVars[] = {
  "RCLLF_TEST_CORR_DROP", "RCLLF_TEST_XCORR_DROP_COMPLETE", "RCLLF_TEST_CORR_DROP_TOKEN",
  "RCLLF_TEST_CORR_DROP_SAMPLE", "RCLLF_TEST_CORR_DRAIN_DELAY",
  "RCLLF_TEST_CORR_DELAY", "RCLLF_TEST_CORR_SKIP_PREDICT",
};

}  // namespace

#ifndef RCLLF_CORR_TEST_HOOKS
void announce_test_hooks()
{
  for (const char * var : kHookVars) {
    const char * v = std::getenv(var);
    if (v != nullptr && *v != '\0') {
      RCLCPP_ERROR(
        corr_logger(), "rcllf corr: %s is set but the test hooks are compiled out "
        "(build rcllf_binding with -DRCLLF_CORR_TEST_HOOKS=ON): no fault is injected", var);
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

const HookKeys & drop_keys()
{
  static const HookKeys keys = parse_hook_keys("RCLLF_TEST_CORR_DROP");
  return keys;
}

const HookKeys & delay_keys()
{
  static const HookKeys keys = parse_hook_keys("RCLLF_TEST_CORR_DELAY");
  return keys;
}

const HookKeys & skip_keys()
{
  static const HookKeys keys = parse_hook_keys("RCLLF_TEST_CORR_SKIP_PREDICT");
  return keys;
}

void hook_log(const char * what, uint32_t edge, const Gid & gid, uint64_t ordinal, int64_t ms)
{
  static const std::string path = [] {
      const char * p = std::getenv("RCLLF_TEST_CORR_HOOK_LOG");
      return std::string(p != nullptr ? p : "");
    }();
  if (path.empty()) {
    return;
  }
  static std::mutex mu;
  std::lock_guard<std::mutex> lk(mu);
  std::ofstream f(path, std::ios::app);
  f << "{\"hook\":\"" << what << "\",\"edge\":" << edge << ",\"gid\":\"" << corr::gid_hex(gid) <<
    "\",\"ordinal\":" << ordinal << ",\"delay_ms\":" << ms << ",\"physical_ns\":" <<
    lf_time_physical() << "}\n";
}

thread_local bool t_redelivery = false;

/// The dev hooks on an ingress sample: logs a drop, or takes the sample and
/// hands it to the table again after its RCLLF_TEST_CORR_DELAY.
bool dev_intercept(
  uint32_t edge, const Gid & gid, uint64_t ordinal, const std::shared_ptr<void> & message,
  const rclcpp::MessageInfo & info, bool dropped)
{
  if (dropped) {
    hook_log("drop", edge, gid, ordinal, 0);
    return true;
  }
  auto it = delay_keys().find({edge, ordinal});
  if (t_redelivery || it == delay_keys().end()) {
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
}  // namespace

bool test_hook_intercept(
  uint32_t edge, [[maybe_unused]] const Gid & gid, uint64_t ordinal,
  [[maybe_unused]] const std::shared_ptr<void> & message,
  [[maybe_unused]] const rclcpp::MessageInfo & info)
{
  bool taken = drop_keys().count({edge, ordinal}) != 0;
  taken = dev_intercept(edge, gid, ordinal, message, info, taken);
  return taken;
}

void test_skip_predict(const Gid & gid, uint64_t ordinal, std::vector<uint32_t> * edges)
{
  for (auto it = edges->begin(); it != edges->end(); ) {
    if (skip_keys().count({*it, ordinal}) != 0) {
      hook_log("skip_predict", *it, gid, ordinal, 0);
      it = edges->erase(it);
    } else {
      ++it;
    }
  }
}

void announce_test_hooks()
{
  std::string set;  // the hook variables set in this run
  for (const char * var : kHookVars) {
    const char * v = std::getenv(var);
    if (v != nullptr && *v != '\0') {
      set += std::string(set.empty() ? "" : ", ") + var;
    }
  }
  if (set.empty()) {
    return;
  }
  RCLCPP_WARN(
    corr_logger(), "rcllf corr: TEST FAULT HOOKS ACTIVE (set: %s). This run injects faults "
    "on purpose and is not a measurement run.", set.c_str());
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
}  // namespace corr_rt
}  // namespace rcllf_binding
