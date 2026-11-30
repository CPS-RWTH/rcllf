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

#ifndef FANIN_ORDER_EXAMPLE__GG_LOG_HPP_
#define FANIN_ORDER_EXAMPLE__GG_LOG_HPP_

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

// Header-only, so the generated rcllf packages, which compile the node
// sources themselves, need nothing to link.
namespace fanin_order_example
{

// Steady-clock time in ns. Every process of a run reads the same clock, so
// the logs of the two publishers can be compared across processes.
inline int64_t gg_steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The JSONL log of one node, <GG_LOG_DIR>/<node name>.jsonl, line-buffered.
// Without GG_LOG_DIR it is off (nullptr) and the node only logs its
// gg_tx/gg_rx lines to the ROS log.
inline std::FILE * gg_open_jsonl(const std::string & node_name)
{
  const char * dir = std::getenv("GG_LOG_DIR");
  if (dir == nullptr || *dir == '\0') {
    return nullptr;
  }
  std::FILE * file = std::fopen((std::string(dir) + "/" + node_name + ".jsonl").c_str(), "w");
  if (file != nullptr) {
    std::setvbuf(file, nullptr, _IOLBF, 0);
  }
  return file;
}

// The default of the start_delay_ms parameter: this node's entry in
// GG_START_DELAY_MS ("gg_pub_a=12,gg_pub_b=31"), else 0. The environment
// reaches the stock launch and the generated rcllf programs alike, whose
// node parameters are fixed at generation.
inline int64_t gg_start_delay_ms_from_env(const std::string & node_name)
{
  const char * env = std::getenv("GG_START_DELAY_MS");
  if (env == nullptr) {
    return 0;
  }
  const std::string entries(env);
  size_t begin = 0;
  while (begin < entries.size()) {
    size_t end = entries.find(',', begin);
    if (end == std::string::npos) {
      end = entries.size();
    }
    const std::string entry = entries.substr(begin, end - begin);
    const size_t eq = entry.find('=');
    if (eq != std::string::npos && entry.substr(0, eq) == node_name) {
      return std::strtoll(entry.c_str() + eq + 1, nullptr, 10);
    }
    begin = end + 1;
  }
  return 0;
}

}  // namespace fanin_order_example

#endif  // FANIN_ORDER_EXAMPLE__GG_LOG_HPP_
