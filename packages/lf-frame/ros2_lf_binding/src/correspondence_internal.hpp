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

/// @file correspondence_internal.hpp
/// @brief Helpers the correspondence*.cpp files share. Not installed.

#ifndef CORRESPONDENCE_INTERNAL_HPP_
#define CORRESPONDENCE_INTERNAL_HPP_

#include <cstdint>

#include "correspondence.hpp"

namespace ros2_lf_binding
{
namespace corr
{
inline namespace correspondence_detail
{
/// a + b for b >= 0, saturated at kNoCutoff (a cutoff past int64 is no cutoff).
inline int64_t add_saturated(int64_t a, int64_t b)
{
  return a > kNoCutoff - b ? kNoCutoff : a + b;
}
}  // namespace correspondence_detail
}  // namespace corr
}  // namespace ros2_lf_binding

#endif  // CORRESPONDENCE_INTERNAL_HPP_
