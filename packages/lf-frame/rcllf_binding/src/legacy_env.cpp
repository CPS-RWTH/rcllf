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

/// @file legacy_env.cpp
/// @brief Refuse the environment variable names of rcllf before 0.3.0.
///
/// rcllf 0.3.0 renamed every `ROS2_LF_*` variable to `RCLLF_*`. A process that
/// still gets an old name would run with the default instead of the value the
/// user set, so the library refuses to start.

#include "legacy_env.hpp"

#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

extern char ** environ;

namespace rcllf_binding
{

namespace
{
constexpr char kOldPrefix[] = "ROS2_LF_";
constexpr size_t kOldPrefixLen = sizeof(kOldPrefix) - 1;
}  // namespace

std::vector<std::string> legacy_env_names(char ** env)
{
  std::vector<std::string> names;
  for (char ** e = env; e != nullptr && *e != nullptr; ++e) {
    if (std::strncmp(*e, kOldPrefix, kOldPrefixLen) != 0) {
      continue;
    }
    const char * eq = std::strchr(*e, '=');
    names.emplace_back(*e, eq != nullptr ? static_cast<size_t>(eq - *e) : std::strlen(*e));
  }
  return names;
}

void refuse_legacy_env(char ** env)
{
  const std::vector<std::string> names = legacy_env_names(env);
  if (names.empty()) {
    return;
  }
  for (const std::string & name : names) {
    std::fprintf(
      stderr, "rcllf: the environment variable %s is no longer read; set RCLLF_%s instead\n",
      name.c_str(), name.c_str() + kOldPrefixLen);
  }
  std::fflush(stderr);
  _exit(2);
}

namespace
{
__attribute__((constructor)) void refuse_legacy_env_at_load()
{
  refuse_legacy_env(environ);
}
}  // namespace

}  // namespace rcllf_binding
