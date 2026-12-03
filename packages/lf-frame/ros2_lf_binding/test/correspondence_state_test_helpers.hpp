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

/// @file correspondence_state_test_helpers.hpp
/// @brief Helpers the test_correspondence_state*.cpp files share.

#ifndef CORRESPONDENCE_STATE_TEST_HELPERS_HPP_
#define CORRESPONDENCE_STATE_TEST_HELPERS_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "correspondence.hpp"

using ros2_lf_binding::corr::Gid;
using ros2_lf_binding::corr::kNoCutoff;
using ros2_lf_binding::corr::Origin;
using ros2_lf_binding::corr::Outcome;
using ros2_lf_binding::corr::Sample;
using ros2_lf_binding::corr::SampleOutcome;
using ros2_lf_binding::corr::StallWatch;
using ros2_lf_binding::corr::Table;
using ros2_lf_binding::corr::Token;
using std::chrono::milliseconds;
using ros2_lf_binding::corr::EmitStatus;
using ros2_lf_binding::corr::Role;
using ros2_lf_binding::corr::XRecord;

inline Gid gid(uint8_t b)
{
  Gid g{};
  g[0] = b;
  return g;
}

inline Sample sample(int payload)
{
  return Sample{std::make_shared<int>(payload), nullptr};
}

inline int payload_of(const Sample & s) {return *std::static_pointer_cast<int>(s.message);}

inline std::string outcome_msg(Outcome want, Outcome got)
{
  return std::string("expected ") + ros2_lf_binding::corr::outcome_name(want) + ", got " +
         ros2_lf_binding::corr::outcome_name(got);
}

#endif  // CORRESPONDENCE_STATE_TEST_HELPERS_HPP_
