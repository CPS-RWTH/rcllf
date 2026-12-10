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

/// @file test_legacy_env.cpp
/// @brief The old `ROS2_LF_*` variable names are named and refused.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "legacy_env.hpp"

TEST(LegacyEnv, NamesOnlyTheOldPrefix)
{
  char a[] = "PATH=/usr/bin";
  char b[] = "ROS2_LF_TAKE_MODE=bounded";
  char c[] = "RCLLF_TAKE_MODE=bounded";
  char d[] = "ROS2_LF_MAXWAIT_MS";
  char e[] = "MY_ROS2_LF_X=1";
  char * env[] = {a, b, c, d, e, nullptr};
  const std::vector<std::string> want = {"ROS2_LF_TAKE_MODE", "ROS2_LF_MAXWAIT_MS"};
  EXPECT_EQ(rcllf_binding::legacy_env_names(env), want);
  EXPECT_TRUE(rcllf_binding::legacy_env_names(nullptr).empty());
}

TEST(LegacyEnv, ReturnsWithoutAnOldName)
{
  char a[] = "RCLLF_TAKE_MODE=bounded";
  char * env[] = {a, nullptr};
  rcllf_binding::refuse_legacy_env(env);
  SUCCEED();
}

TEST(LegacyEnvDeathTest, ExitsWithCode2AndNamesTheNewVariable)
{
  char a[] = "ROS2_LF_TAKE_MODE=bounded";
  char * env[] = {a, nullptr};
  EXPECT_EXIT(
    rcllf_binding::refuse_legacy_env(env), ::testing::ExitedWithCode(2),
    "ROS2_LF_TAKE_MODE is no longer read; set RCLLF_TAKE_MODE instead");
}
