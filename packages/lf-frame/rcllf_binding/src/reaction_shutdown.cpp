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

/// @file reaction_shutdown.cpp
/// @brief rclcpp::shutdown() called in a reaction stops LF first.
///
/// The executable's rclcpp::shutdown() (action_gate.cpp) asks here before it
/// shuts the default context down. On a signal, the binding's pre-shutdown
/// hook holds the context valid until LF has stopped and the runtime shutdown
/// has exchanged the end-of-run COMPLETE counts. In a reaction the hook cannot
/// wait, because LF waits for that reaction, so rcl_shutdown would invalidate
/// the context before the stop tag: the counts would not go out and each peer
/// federate would fail complete_end_missing. Here the shutdown does everything
/// else at once: the process end bound is armed and LF stops, the kept action
/// server callbacks run, and no user callback runs after this one. A callback
/// the runtime shutdown runs before its own rclcpp::shutdown() is treated the
/// same. rcllf_runtime_shutdown() shuts the context down after the run.

#include <chrono>

#include "action_channels.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcllf_binding/action_gate_api.h"
#include "runtime_internal.hpp"
#include "thread_role.hpp"
#include "user_callback_gate.hpp"

extern "C" int rcllf_defer_reaction_shutdown(void)
{
  namespace lfb = rcllf_binding;
  if (!lfb::lf_is_running() || !(lfb::is_lf_worker_thread() || lfb::t_user_callback_depth > 0)) {
    return 0;
  }
  if (!lfb::on_rclcpp_shutdown()) {
    return 0;  // the binding's own shutdown: rclcpp shuts the context down now
  }
  // The rest of what the pre-shutdown hook would do now.
  lfb::action_pre_shutdown_run_left("on rclcpp's shutdown");
  if (!lfb::close_user_callbacks(std::chrono::milliseconds(2000))) {
    RCLCPP_WARN(
      rclcpp::get_logger("rcllf_binding"),
      "rclcpp shutdown: a user callback still runs after 2000 ms; stopping anyway");
  }
  RCLCPP_INFO(
    rclcpp::get_logger("rcllf_binding"),
    "rcllf: rclcpp::shutdown() in a reaction stops LF; the ROS context shuts down after the run");
  return 1;
}
