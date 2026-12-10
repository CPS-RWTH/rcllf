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

/// @file legacy_env.hpp
/// @brief Refuse the environment variable names of rcllf before 0.3.0.

#ifndef LEGACY_ENV_HPP_
#define LEGACY_ENV_HPP_

#include <string>
#include <vector>

namespace rcllf_binding
{

/// The names in @p env (a NULL-terminated `NAME=value` list) that start with
/// `ROS2_LF_`, in the order given.
std::vector<std::string> legacy_env_names(char ** env);

/// Print one line per name of legacy_env_names() with its new spelling and
/// exit with code 2; return when there is none.
void refuse_legacy_env(char ** env);

}  // namespace rcllf_binding

#endif  // LEGACY_ENV_HPP_
