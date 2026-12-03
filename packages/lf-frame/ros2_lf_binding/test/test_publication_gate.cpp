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

/// @file test_publication_gate.cpp
/// @brief Gate origins, startup checks, ingress classification and typed
///        dispatch of the correspondence runtime (T3-T6). The
///        executable gate (src/publication_gate.cpp) is linked into this test.

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "corr_runtime.hpp"
#include "handle_table.hpp"
#include "ingress.hpp"
#include "rcl/subscription.h"
#include "rid_table.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_lf_binding/publication_gate_api.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/type_description/type_description__struct.h"
#include "rclcpp/serialization.hpp"
#include "ros2_lf_binding/corr_table_api.h"
#include "ros2_lf_binding/node_registry.h"
#include "ros2_lf_binding/rid_table_api.h"
#include "ros2_lf_binding/ros2_lf_binding.h"
#include "std_msgs/msg/int32.hpp"
#include "thread_role.hpp"
#include "user_callback_gate.hpp"
#include "publication_gate_test_fixture.hpp"

int CorrRuntime::counter = 0;

namespace
{

TEST_F(CorrRuntime, AdmittedOriginDispatchesTheExactSampleOnce)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  {
    rt::OriginScope o(nullptr, kPubRid);
    publish(11);
    publish(12);
    publish(13);
  }
  EXPECT_EQ(rt::table().in_flight(0), 3u);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{11, 12, 13}));
  EXPECT_EQ(rt::table().counts(0).outcomes[Outcome::MATCHED], 3u);
}

TEST_F(CorrRuntime, RefusedOriginsCreateNoExpectationAndTheirSampleIsUnsupported)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  std::thread helper([this]() {publish(99);});  // no_context
  helper.join();
  {
    rt::OriginScope o(nullptr, 5);  // a RID without this topic: undeclared_effect
    publish(98);
  }
  {
    rt::OriginScope o(nullptr, kPubRid);  // serialized: unsupported_api
    rclcpp::Serialization<std_msgs::msg::Int32> ser;
    rclcpp::SerializedMessage raw;
    std_msgs::msg::Int32 m;
    m.data = 97;
    ser.serialize_message(&m, &raw);
    pub->publish(raw);
  }
  EXPECT_EQ(rt::table().in_flight(0), 0u);
  {
    rt::OriginScope o(nullptr, kPubRid);
    publish(1);
  }
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1}));  // the stale samples never reach it
  const auto c = rt::table().counts(0);
  EXPECT_EQ(c.samples.at(ros2_lf_binding::corr::SampleOutcome::UNSUPPORTED), 3u);
}

/// An edge of a lifecycle publisher (`pub_rebind`) whose node
/// creates the publisher after startup, as `on_configure` of a node brought
/// up later does. The late publisher predicts its records like a startup one.
TEST_F(CorrRuntime, ALifecyclePublisherCreatedAfterStartupIsBound)
{
  rt::reset_for_test();
  pub.reset();  // the node has no publisher on the topic at startup
  ros2_lf_binding::CorrEdgeSpec spec{0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0};
  spec.pub_rebind = true;
  ros2_lf_binding::register_corr_edge(spec);
  const auto f = rt::startup(resolver());
  ASSERT_FALSE(f.has_value()) << f->check << ": " << f->detail;
  pub = pub_node->create_publisher<std_msgs::msg::Int32>(topic, rclcpp::QoS(10));
  ASSERT_TRUE(publisher_matched(pub));
  {
    rt::OriginScope o(nullptr, kPubRid);
    publish(21);
    publish(22);
  }
  EXPECT_EQ(rt::table().in_flight(0), 2u) << "the late publisher predicted no record";
  EXPECT_EQ(dispatch_all(), (std::vector<int>{21, 22}));
  EXPECT_EQ(rt::table().counts(0).outcomes[Outcome::MATCHED], 2u);
}

/// A cleanup and configure cycle replaces the publisher. The new
/// one is bound, so its samples are joined at their own tags.
TEST_F(CorrRuntime, AReplacedLifecyclePublisherIsBoundAgain)
{
  rt::reset_for_test();
  ros2_lf_binding::CorrEdgeSpec spec{0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0};
  spec.pub_rebind = true;
  ros2_lf_binding::register_corr_edge(spec);
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  {
    rt::OriginScope o(nullptr, kPubRid);
    publish(1);
  }
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1}));
  pub.reset();  // on_cleanup
  pub = pub_node->create_publisher<std_msgs::msg::Int32>(topic, rclcpp::QoS(10));  // on_configure
  ASSERT_TRUE(publisher_matched(pub));
  {
    rt::OriginScope o(nullptr, kPubRid);
    publish(2);
  }
  EXPECT_EQ(rt::table().in_flight(0), 1u) << "the replacing publisher predicted no record";
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1, 2}));
}

/// Fixture: a `sub_rebind` edge whose node has no subscription at
/// startup, as a lifecycle subscriber that creates it in on_configure.
class LifecycleReader : public CorrRuntime
{
protected:
  void SetUp() override
  {
    CorrRuntime::SetUp();
    rt::reset_for_test();
    sub.reset();
    ros2_lf_binding::g_handle_table[kSubRid].subscription.reset();
    ros2_lf_binding::CorrEdgeSpec spec{0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0};
    spec.sub_rebind = true;
    ros2_lf_binding::register_corr_edge(spec);
  }

  void TearDown() override
  {
    ros2_lf_binding::set_lf_tag_for_test(std::nullopt);
    CorrRuntime::TearDown();
  }

  /// LF tag `us` microseconds after the fixture start, near physical time so
  /// the worker lag bound holds.
  void at(int64_t us)
  {
    ros2_lf_binding::set_lf_tag_for_test(std::make_pair(t0 + us * 1000, 0u));
  }

  /// on_configure at tag `us`: create the reader and bind it to the RID,
  /// as bind_subscription does at the drain.
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr configure(int64_t us)
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(us);
    auto s = sub_node->create_subscription<std_msgs::msg::Int32>(
      topic, rclcpp::QoS(10), [this](const std_msgs::msg::Int32 & m) {
        std::lock_guard<std::mutex> lk(mu);
        heard.push_back(m.data);
      });
    ros2_lf_binding::g_handle_table[kSubRid].subscription = s;
    rt::on_subscription_bound(kSubRid, s);
    return s;
  }

  /// A publish of `v` at tag `us`.
  void publish_at(int64_t us, int v)
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(us);
    rt::OriginScope o(nullptr, kPubRid);
    publish(v);
  }

  const int64_t t0 = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
};

/// The reader does not exist at startup. Startup defers it, and the
/// reader created later is checked and admitted, so its samples are joined.
TEST_F(LifecycleReader, AReaderCreatedAfterStartupIsAdmittedAndItsSamplesMatch)
{
  const auto f = rt::startup(resolver());
  ASSERT_FALSE(f.has_value()) << "startup refused the deferred reader: " << f->check << ": " <<
    f->detail;
  sub = configure(100);
  ASSERT_TRUE(publisher_matched(pub));
  publish_at(200, 21);
  publish_at(200, 22);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{21, 22}));
  EXPECT_EQ(rt::table().counts(0).outcomes[Outcome::MATCHED], 2u);
  EXPECT_TRUE(rt::close_and_reconcile());
}

/// Cleanup and configure replace the reader. Records the
/// old reader got at or before the new reader's creation tag end exactly once
/// READER_REPLACED and are never delivered. Later records match the new reader.
TEST_F(LifecycleReader, RecordsOfAReplacedReaderEndReaderReplacedOnce)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  sub = configure(100);
  ASSERT_TRUE(publisher_matched(pub));
  publish_at(110, 1);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1}));
  publish_at(120, 2);  // between cleanup and the new reader
  publish_at(120, 3);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));  // ingress may take them
  sub.reset();  // on_cleanup
  ros2_lf_binding::g_handle_table[kSubRid].subscription.reset();
  sub = configure(130);  // on_configure: generation 2
  ASSERT_TRUE(publisher_matched(pub));
  publish_at(140, 4);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1, 4})) << "a replaced record was delivered";
  const auto c = rt::table().counts(0);
  EXPECT_EQ(c.outcomes.at(Outcome::READER_REPLACED), 2u);
  EXPECT_EQ(c.outcomes.at(Outcome::MATCHED), 2u);
  EXPECT_EQ(rt::table().in_flight(0), 0u);
  EXPECT_TRUE(rt::close_and_reconcile()) << "READER_REPLACED did not balance";
}

/// Two live subscriptions of the node on the topic and no
/// proof which one the RID names. The binding refuses with a typed code and
/// never guesses; the records end UNBOUND and reconcile fails.
TEST_F(LifecycleReader, TwinReadersWithoutAProvenIdentityAreRefused)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto twin = sub_node->create_subscription<std_msgs::msg::Int32>(
    topic, rclcpp::QoS(10), [](const std_msgs::msg::Int32 &) {});
  ::testing::internal::CaptureStderr();
  sub = configure(100);
  const std::string err = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(err.find("refused its new reader, rebind_identity"), std::string::npos) << err;
  ASSERT_TRUE(publisher_matched(pub));
  publish_at(200, 5);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{})) << "a refused reader was delivered to";
  EXPECT_EQ(rt::table().counts(0).outcomes[Outcome::UNBOUND], 1u);
  ::testing::internal::CaptureStderr();
  EXPECT_FALSE(rt::close_and_reconcile());
  const std::string rec = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(rec.find("reader_rebind_refused"), std::string::npos) << rec;
}

/// `sub_ = create_subscription(...)` in on_configure makes
/// the new reader while the node still holds the old one. Its check waits
/// until the old one is released, then it is admitted (generation 2) at the
/// next reaction of the RID. Before the first fix both counted as live
/// subscriptions and the edge was refused.
TEST_F(LifecycleReader, AReaderCreatedBeforeTheOldOneIsReleasedIsAdmitted)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto first = configure(100);
  ASSERT_TRUE(publisher_matched(pub));
  publish_at(110, 1);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1}));
  ::testing::internal::CaptureStderr();
  sub = configure(130);  // the node still holds `first`
  first.reset();  // the assignment releases it
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(135);  // the next reaction of the RID (lifecycle_admit)
    rt::retry_deferred_reader(kSubRid);
  }
  const std::string err = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(err.find("refused its new reader"), std::string::npos) << err;
  EXPECT_NE(err.find("admitted reader generation 2"), std::string::npos) << err;
  ASSERT_TRUE(publisher_matched(pub));
  publish_at(140, 4);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1, 4}));
  EXPECT_EQ(rt::table().counts(0).outcomes[Outcome::MATCHED], 2u);
  EXPECT_TRUE(rt::close_and_reconcile());
}

/// A hook creates an unrelated subscription on the topic
/// while the node keeps the old reader. Excluding the old reader from the
/// count made the twin look like its replacement and it was admitted. Now its
/// check waits for the old reader's release, and at a later tag the old
/// reader still lives, so the twin is refused with rebind_identity.
TEST_F(LifecycleReader, ATwinCreatedWhileTheOldReaderLivesIsRefused)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto first = configure(100);
  ASSERT_TRUE(publisher_matched(pub));
  publish_at(110, 1);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1}));
  ::testing::internal::CaptureStderr();
  auto twin = configure(130);  // `first` stays the node's reader
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(140);  // the next reaction of the RID
    rt::retry_deferred_reader(kSubRid);
  }
  const std::string err = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(err.find("admitted reader generation 2"), std::string::npos) << err;
  EXPECT_NE(err.find("refused its new reader, rebind_identity"), std::string::npos) << err;
  EXPECT_FALSE(ros2_lf_binding::IngressRole::instance().has_corr_reader_for_test(0))
    << "the refused edge kept taking through its old reader";
  ::testing::internal::CaptureStderr();
  EXPECT_FALSE(rt::close_and_reconcile());
  const std::string rec = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(rec.find("reader_rebind_refused"), std::string::npos) << rec;
}

/// A sample published while the new reader waits
/// for the old one's release stays in the new reader's DDS queue. Ingress
/// takes it once the reader is admitted, and it matches; the old reader's copy
/// of it is STALE_READER.
TEST_F(LifecycleReader, APendingReadersSampleIsTakenAfterAdmission)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto first = configure(100);
  ASSERT_TRUE(publisher_matched(pub));
  publish_at(110, 1);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1}));
  sub = configure(130);  // deferred: the node still holds `first`
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub->get_subscription_count() < 2 && std::chrono::steady_clock::now() < until) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GE(pub->get_subscription_count(), 2u);
  publish_at(132, 3);  // while the new reader is pending
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  first.reset();
  ::testing::internal::CaptureStderr();
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(135);
    rt::retry_deferred_reader(kSubRid);
  }
  const std::string err = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(err.find("admitted reader generation 2"), std::string::npos) << err;
  EXPECT_EQ(dispatch_all(), (std::vector<int>{1, 3}))
    << "the sample queued while the reader was pending was not taken";
  EXPECT_EQ(rt::table().counts(0).outcomes[Outcome::MATCHED], 2u);
  EXPECT_TRUE(rt::close_and_reconcile());
}

/// The settle point is the next tag, microstep
/// included. A twin created at (130 ms, 0) next to a reader the node keeps is
/// refused at (130 ms, 1). Comparing only the time left it pending there.
TEST_F(LifecycleReader, ATwinIsRefusedAtTheNextMicrostep)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto first = configure(100);
  ::testing::internal::CaptureStderr();
  auto twin = configure(130);  // `first` stays the node's reader
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    ros2_lf_binding::set_lf_tag_for_test(std::make_pair(t0 + 130 * 1000, 1u));
    rt::retry_deferred_reader(kSubRid);
  }
  const std::string err = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(err.find("refused its new reader, rebind_identity"), std::string::npos)
    << "the twin stayed pending at the next microstep: " << err;
  EXPECT_FALSE(rt::deferred_reader_pending());
  EXPECT_FALSE(rt::close_and_reconcile());
}

/// A second new reader B while A still waits for
/// the reader it replaces. Two candidates cannot be proven the RID's, so B
/// refuses the edge at once. Later B is dropped and the old reader released:
/// nothing is admitted and nothing stays pending. Before the fix B overwrote
/// A, the retry saw B expired and forgot the edge, leaving A neither admitted
/// nor refused.
TEST_F(LifecycleReader, ASecondReaderWhileOneIsDeferredIsRefused)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto first = configure(100);
  ::testing::internal::CaptureStderr();
  auto a = configure(130);  // deferred: `first` lives
  auto b = configure(130);
  const std::string err = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(err.find("refused its new reader, rebind_identity: a second new reader"),
    std::string::npos) << err;
  b.reset();
  first.reset();
  ::testing::internal::CaptureStderr();
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(135);
    rt::retry_deferred_reader(kSubRid);
  }
  const std::string later = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(later.find("admitted reader generation 2"), std::string::npos) << later;
  EXPECT_FALSE(rt::deferred_reader_pending()) << "a candidate was left pending";
  EXPECT_FALSE(ros2_lf_binding::IngressRole::instance().has_corr_reader_for_test(0));
  ::testing::internal::CaptureStderr();
  EXPECT_FALSE(rt::close_and_reconcile());
  const std::string rec = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(rec.find("reader_rebind_refused"), std::string::npos) << rec;
}

/// Ingress cannot admit the new reader (no C++
/// introspection type support). The edge stops, and the reader it had is
/// retired with it, so nothing is taken through it any more. Before the fix
/// the edge was marked refused and ingress kept its old reader.
TEST_F(LifecycleReader, AReaderIngressCannotAdmitStopsTheEdgeAndRetiresTheOldReader)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  auto first = configure(100);
  ASSERT_TRUE(ingress.has_corr_reader_for_test(0));
  first.reset();  // on_cleanup
  ros2_lf_binding::g_handle_table[kSubRid].subscription.reset();
  ingress.refuse_corr_admit_for_test(true);
  ::testing::internal::CaptureStderr();
  sub = configure(130);
  const std::string err = ::testing::internal::GetCapturedStderr();
  ingress.refuse_corr_admit_for_test(false);
  EXPECT_NE(err.find("ingress could not admit reader generation 2"), std::string::npos) << err;
  EXPECT_FALSE(ingress.has_corr_reader_for_test(0)) << "the stopped edge kept its old reader";
  ::testing::internal::CaptureStderr();
  EXPECT_FALSE(rt::close_and_reconcile());
  const std::string rec = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(rec.find("reader_rebind_refused"), std::string::npos) << rec;
}

/// The take race: the next reader is created at tag 130 and
/// bound only at a later drain, so until then ingress still takes from the old
/// reader. It takes record 7 of tag 140, which is the new reader's. That
/// sample is STALE_READER, whichever reader the table has bound. The new
/// reader missed the record (a discovery gap, simulated by taking its copy
/// away), so the record ends LOST through the ordinary missing path once the
/// new reader's next sample proves the gap, exactly once. Before the fix the
/// old reader's sample matched and record 7 was delivered.
TEST_F(LifecycleReader, AReplacedReadersSampleOfALaterRecordIsStaleAndTheRecordEndsLost)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto first = configure(100);
  ASSERT_TRUE(publisher_matched(pub));
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr second;
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(130);  // on_configure: created now, bound at a later drain
    second = sub_node->create_subscription<std_msgs::msg::Int32>(
      topic, rclcpp::QoS(10), [this](const std_msgs::msg::Int32 & m) {
        std::lock_guard<std::mutex> lk(mu);
        heard.push_back(m.data);
      });
  }
  auto wait_for = [](const std::function<bool()> & ok) {
      const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      bool done = ok();  // once per poll: a take consumes
      while (!done && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        done = ok();
      }
      return done;
    };
  ASSERT_TRUE(wait_for([this] {return pub->get_subscription_count() == 2;}));
  publish_at(140, 7);
  ASSERT_TRUE(wait_for([] {return rt::table().counts(0).samples_taken == 1;}))
    << "the old reader never took record 7";
  {
    std_msgs::msg::Int32 m;
    rclcpp::MessageInfo info;
    ASSERT_TRUE(wait_for([&] {return second->take_type_erased(&m, info);}));
    ASSERT_EQ(m.data, 7);
  }
  first.reset();  // on_configure's assignment
  ros2_lf_binding::g_handle_table[kSubRid].subscription = second;
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(150);  // the drain that binds it
    rt::on_subscription_bound(kSubRid, second);
  }
  publish_at(160, 8);
  ASSERT_TRUE(wait_for([] {return rt::table().counts(0).samples_taken == 2;}));
  EXPECT_EQ(dispatch_all(), (std::vector<int>{8}))
    << "record 7 was delivered with the sample the replaced reader took";
  auto c = rt::table().counts(0);
  EXPECT_EQ(c.samples[ros2_lf_binding::corr::SampleOutcome::STALE_READER], 1u);
  EXPECT_EQ(c.outcomes[Outcome::LOST], 1u);
  EXPECT_EQ(c.outcomes[Outcome::MATCHED], 1u);
  EXPECT_EQ(c.outcomes[Outcome::READER_REPLACED], 0u);
  EXPECT_EQ(rt::table().in_flight(0), 0u);
  EXPECT_TRUE(rt::close_and_reconcile());
}

/// A reader created off an LF worker while LF runs has no
/// tag that orders it against the publishes, so its cut would fence nothing.
/// It is refused with a typed code and the reconcile fails.
TEST_F(LifecycleReader, AReaderCreatedOffAnLfWorkerWhileLfRunsIsRefused)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  rt::set_lf_running_for_test(true);
  sub = sub_node->create_subscription<std_msgs::msg::Int32>(
    topic, rclcpp::QoS(10), [](const std_msgs::msg::Int32 &) {});
  ros2_lf_binding::g_handle_table[kSubRid].subscription = sub;
  ::testing::internal::CaptureStderr();
  rt::on_subscription_bound(kSubRid, sub);
  const std::string err = ::testing::internal::GetCapturedStderr();
  rt::set_lf_running_for_test(std::nullopt);
  EXPECT_NE(err.find("refused its new reader, rebind_untagged"), std::string::npos) << err;
  ::testing::internal::CaptureStderr();
  EXPECT_FALSE(rt::close_and_reconcile());
  const std::string rec = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(rec.find("reader_rebind_refused"), std::string::npos) << rec;
}

/// A lone lifecycle reader keeps logical rank 0 at every
/// creation, so each re-created reader of depth 1 is deepened to the edge's
/// reader depth and passes the bind's depth check.
TEST_F(LifecycleReader, EveryRecreatedLoneReaderIsDeepened)
{
  {
    Ros2LfNodeConstructionScope scope("Sub");  // as the generated node factory does
    sub_node = std::make_shared<rclcpp::Node>("corr_rebind_depth_" + std::to_string(counter));
  }
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  for (int life = 0; life < 3; ++life) {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    at(100 + 30 * life);
    sub = sub_node->create_subscription<std_msgs::msg::Int32>(
      topic, rclcpp::QoS(1), [](const std_msgs::msg::Int32 &) {});
    EXPECT_EQ(sub->get_actual_qos().depth(), 8u) << "reader " << life << " kept depth 1";
    ros2_lf_binding::g_handle_table[kSubRid].subscription = sub;
    ::testing::internal::CaptureStderr();
    rt::on_subscription_bound(kSubRid, sub);
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_EQ(err.find("refused its new reader"), std::string::npos) << life << ": " << err;
    sub.reset();  // on_cleanup
  }
  EXPECT_TRUE(rt::close_and_reconcile());
}

/// Retiring a reader that is not the last admitted entry.
/// remove_if left the tail moved-from, so the fence locked a null mutex (a
/// crash) and the retired reader's waitable stayed in the wait set. Edge 5's
/// reader is retired before edge 6's: the fence waits for edge 5's take only,
/// edge 6 keeps its reader, and edge 5's rcl handle is released.
TEST_F(CorrRuntime, RetiringAReaderBeforeAnotherEdgesReaderFencesAndRemovesItsOwn)
{
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  auto cb = [](const std_msgs::msg::Int32 &) {};
  auto a = sub_node->create_subscription<std_msgs::msg::Int32>(topic + "_a", 10, cb);
  auto b = sub_node->create_subscription<std_msgs::msg::Int32>(topic + "_b", 10, cb);
  ASSERT_TRUE(ingress.replace_corr_reader(5, a, 0));
  ASSERT_TRUE(ingress.replace_corr_reader(6, b, 0));
  std::weak_ptr<rcl_subscription_t> a_rcl = a->get_subscription_handle();
  std::promise<void> a_held;
  std::thread taker([&] {
      auto hold_a = ingress.hold_corr_take_for_test(5);  // edge 5's take in flight
      a_held.set_value();
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
    });
  a_held.get_future().wait();
  const auto t0 = std::chrono::steady_clock::now();
  ingress.retire_corr_reader(5);
  const auto waited = std::chrono::steady_clock::now() - t0;
  taker.join();
  EXPECT_GE(waited, std::chrono::milliseconds(200)) << "the fence did not wait for edge 5's take";
  EXPECT_FALSE(ingress.has_corr_reader_for_test(5));
  EXPECT_TRUE(ingress.has_corr_reader_for_test(6)) << "edge 6's reader was retired instead";
  a.reset();  // the node drops it
  EXPECT_TRUE(a_rcl.expired()) << "edge 5's waitable stayed in the wait set";
  ingress.retire_corr_reader(6);
}

/// The gate on_init writes a slot's node name and durability
/// under the slot mutex only, so the startup scan must read them under it too.
/// The hook holds that mutex in on_init, before the writes, until startup
/// returns or 2 s pass. A scan that reads without the mutex finishes inside
/// that window, which is the data race. The late publisher is bound either way.
TEST_F(CorrRuntime, StartupReadsAPublisherOnlyAfterItsGateInitWroteIt)
{
  rt::reset_for_test();
  pub.reset();
  ros2_lf_binding::CorrEdgeSpec spec{0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0};
  spec.pub_rebind = true;
  ros2_lf_binding::register_corr_edge(spec);
  std::atomic<bool> in_hook{false}, started{false}, started_in_hook{false};
  rt::set_pub_meta_hook_for_test([&] {
      if (in_hook.exchange(true)) {
        return;
      }
      const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (!started.load() && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      started_in_hook = started.load();
    });
  std::thread maker([this] {
      pub = pub_node->create_publisher<std_msgs::msg::Int32>(topic, rclcpp::QoS(10));
    });
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!in_hook.load() && std::chrono::steady_clock::now() < until) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const bool hooked = in_hook.load();
  const auto f = rt::startup(resolver());
  started = true;
  maker.join();
  rt::set_pub_meta_hook_for_test({});
  ASSERT_TRUE(hooked) << "the publisher init never reached the gate on_init";
  ASSERT_FALSE(f.has_value()) << f->check << ": " << f->detail;
  EXPECT_FALSE(started_in_hook.load())
    << "data race: startup scanned the publishers while gate on_init held the slot mutex "
    "to write node_fqn, so the scan read slot metadata without slot->m";
  ASSERT_TRUE(publisher_matched(pub));
  {
    rt::OriginScope o(nullptr, kPubRid);
    publish(31);
  }
  EXPECT_EQ(rt::table().in_flight(0), 1u) << "the concurrent late publisher was not bound";
  EXPECT_EQ(dispatch_all(), (std::vector<int>{31}));
}

/// Without `pub_rebind` a missing publisher still refuses startup.
TEST_F(CorrRuntime, APlainEdgeWithoutItsPublisherStillRefusesStartup)
{
  rt::reset_for_test();
  pub.reset();
  ros2_lf_binding::register_corr_edge({0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0});
  const auto f = rt::startup(resolver());
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->check, "endpoint");
}

TEST_F(CorrRuntime, LoanedPublishIsAdmittedAndMatched)
{
  // Without a real loan this would test the ordinary path again.
  if (!pub->can_loan_messages()) {
    GTEST_SKIP() << "middleware cannot loan std_msgs/Int32 here";
  }
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  {
    rt::OriginScope o(nullptr, kPubRid);
    for (int v : {21, 22}) {
      auto loaned = pub->borrow_loaned_message();
      loaned.get().data = v;
      pub->publish(std::move(loaned));
    }
    publish(23);  // an ordinary write between loans keeps the ordinal in step
  }
  EXPECT_EQ(rt::table().in_flight(0), 3u);
  EXPECT_EQ(dispatch_all(), (std::vector<int>{21, 22, 23}));
  EXPECT_EQ(rt::table().counts(0).outcomes[Outcome::MATCHED], 3u);
}

TEST_F(CorrRuntime, LoggingInsideAnOriginScopeDoesNotDeadlock)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  rt::OriginScope o(nullptr, kPubRid);
  for (int i = 0; i < 5; ++i) {
    RCLCPP_INFO(pub_node->get_logger(), "log before publish %d", i);  // rosout through the gate
    publish(i);
  }
  EXPECT_EQ(rt::table().in_flight(0), 5u);
}

TEST_F(CorrRuntime, PublishAfterCloseIsCountedAndTouchesNothing)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  EXPECT_TRUE(rt::close_and_reconcile());
  const uint64_t before = rt::after_close_publishes();
  rt::OriginScope o(nullptr, kPubRid);
  publish(5);
  EXPECT_GT(rt::after_close_publishes(), before);
  EXPECT_EQ(rt::table().in_flight(0), 0u);
}

// LF orders the reactions of different reactors at one tag only by
// dependencies, and a close reaction has no effects. A reaction of another
// reactor may publish at the stop tag after the last edge closed, so the close
// only marks the edge and the one reconcile runs at runtime shutdown.
TEST_F(CorrRuntime, APublishAfterTheLastEdgeCloseIsStillReconciled)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  const uint64_t before = rt::after_close_publishes();
  ros2_lf_corr_close(0);  // the only admitted edge, so the last one
  {
    ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
    rt::OriginScope o(nullptr, kPubRid);
    publish(21);  // another reactor's reaction at the stop tag
  }
  EXPECT_EQ(rt::after_close_publishes(), before) <<
    "the publish after the last edge close was counted only in after_close";
  EXPECT_EQ(rt::table().counts(0).expectations, 1u) <<
    "the publish after the last edge close is missing from the reconcile";
  EXPECT_TRUE(rt::close_and_reconcile());
}

TEST_F(CorrRuntime, UnboundSubscriptionRidEndsUnbound)
{
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  ros2_lf_binding::g_handle_table[kSubRid] = ros2_lf_binding::HandleEntry{};
  {
    rt::OriginScope o(nullptr, kPubRid);
    publish(3);
  }
  EXPECT_TRUE(dispatch_all().empty());
  EXPECT_EQ(rt::table().counts(0).outcomes[Outcome::UNBOUND], 1u);
}

// Two publishing reactions of one reactor write one corr port at
// one tag. The second emit sees both reactions' records, so its value (the
// one LF keeps) is the whole count and arrive matches in_flight exactly.
TEST_F(CorrRuntime, TwoPublishingRidsShareOneEdgeInPublishOrder)
{
  constexpr int kPubRid2 = 2;
  rt::reset_for_test();
  ros2_lf_binding::register_corr_edge(
    {0, "Pub", {kPubRid, kPubRid2}, topic, "Sub", kSubRid, topic, 0});
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  ros2_lf_binding::ScopedThreadRoleForTest role(ros2_lf_binding::ThreadRole::LF_WORKER);
  {
    rt::OriginScope o(nullptr, kPubRid);
    publish(1);
  }
  EXPECT_EQ(ros2_lf_corr_emit(nullptr, 0), 1u);
  {
    rt::OriginScope o(nullptr, kPubRid2);
    publish(2);
    publish(3);
  }
  {
    rt::OriginScope o(nullptr, 7);  // not a publishing RID of the edge: undeclared_effect
    publish(99);
  }
  const uint32_t n = ros2_lf_corr_emit(nullptr, 0);
  EXPECT_EQ(n, 3u);
  drain_wakes(ros2_lf_corr_arrive(nullptr, 0, n), topic);
  {
    std::lock_guard<std::mutex> lk(mu);
    EXPECT_EQ(heard, (std::vector<int>{1, 2, 3}));
  }
  const auto c = rt::table().counts(0);
  EXPECT_EQ(c.outcomes.at(Outcome::MATCHED), 3u);
  EXPECT_EQ(c.count_mismatch, 0u);
}

TEST_F(CorrRuntime, DepthOneAdmittedReaderKeepsEverySameTagPublish)
{
  const size_t depth = race_two_publishes_on_a_depth_one_edge();
  EXPECT_EQ(depth, 8u) << "the admitted edge's reader kept the user's depth 1";
  const auto c = rt::table().counts(0);
  const uint64_t lost = c.outcomes.count(Outcome::LOST) ? c.outcomes.at(Outcome::LOST) : 0;
  EXPECT_EQ(lost, 0u) << "edge 0 writer ordinal 1 ended LOST: the second publish at the same "
    "tag overwrote it in the depth-" << depth << " reader before ingress took it";
  std::lock_guard<std::mutex> lk(mu);
  EXPECT_EQ(heard, (std::vector<int>{1, 2}));
}

TEST_F(CorrRuntime, WithoutDeepeningTheDepthOneLocalReaderStillKeepsEveryPublish)
{
  // The publish-time take
  // empties a local reader before rcl_publish's caller can publish again, so
  // the reader depth no longer bounds a local edge.
  rt::set_reader_depth_for_test(0);
  const size_t depth = race_two_publishes_on_a_depth_one_edge();
  rt::set_reader_depth_for_test(8);
  EXPECT_EQ(depth, 1u);
  const auto c = rt::table().counts(0);
  EXPECT_EQ(c.outcomes.count(Outcome::LOST) ? c.outcomes.at(Outcome::LOST) : 0, 0u);
  std::lock_guard<std::mutex> lk(mu);
  EXPECT_EQ(heard, (std::vector<int>{1, 2}));
}

TEST_F(CorrRuntime, SelfEdgeDrainTakesThePresentSampleItsIngressHasNotTaken)
{
  // The write precedes the arrive, so the sample is in the reader when
  // the drain runs. Before the fix the join found no sample past the cutoff
  // and ended NOT_READY, and the sample was shed late at the next take.
  dispatch_while_ingress_is_starved(true, 7);
  const auto c = rt::table().counts(0);
  const std::string ended = c.outcomes.empty() ? std::string("no outcome") :
    std::string(ros2_lf_binding::corr::outcome_name(c.outcomes.begin()->first));
  EXPECT_EQ(c.outcomes.count(Outcome::MATCHED) ? c.outcomes.at(Outcome::MATCHED) : 0, 1u)
    << "self edge 0 ended " << ended << ": the drain did not take the present sample";
  std::lock_guard<std::mutex> lk(mu);
  EXPECT_EQ(heard, (std::vector<int>{7}));
}

TEST_F(CorrRuntime, SelfEdgeDrainTakesPastMoreThanABatchOfOlderSamples)
{
  // 20 older samples (more than one take batch) sit ahead of the
  // self sample in its reader. The drain still takes up to it and matches it.
  publish_while_ingress_is_starved(true, 7, 20, 40);
  ASSERT_FALSE(HasFatalFailure());
  const std::vector<int> got = dispatch_all();
  ros2_lf_binding::IngressRole::instance().pause_corr_takes_for_test(false);
  const auto c = rt::table().counts(0);
  const std::string ended = c.outcomes.empty() ? std::string("no outcome") :
    std::string(ros2_lf_binding::corr::outcome_name(c.outcomes.begin()->first));
  EXPECT_EQ(c.outcomes.count(Outcome::MATCHED) ? c.outcomes.at(Outcome::MATCHED) : 0, 1u)
    << "self edge 0 ended " << ended
    << ": the drain missed self sample 7 behind 20 older samples";
  EXPECT_EQ(got, (std::vector<int>{7}));
}

TEST_F(CorrRuntime, SelfEdgeDrainIsNotBlockedByATakeOnAnotherEdge)
{
  // A take on edge 1 whose reader refills forever (held open
  // here) must not keep the drain of self edge 0 from its own take and join.
  publish_while_ingress_is_starved(true, 7);
  ASSERT_FALSE(HasFatalFailure());
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  auto other = sub_node->create_subscription<std_msgs::msg::Int32>(
    topic + "_other_edge", rclcpp::QoS(10), [](const std_msgs::msg::Int32 &) {});
  ASSERT_TRUE(ingress.admit_corr_subscription(1, other));
  auto hold = ingress.hold_corr_take_for_test(1);
  ASSERT_TRUE(hold.owns_lock()) << "edge 1 was not admitted";
  auto drained = std::async(std::launch::async, [this] {return dispatch_all();});
  const bool done = drained.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
  hold.unlock();
  ingress.pause_corr_takes_for_test(false);
  EXPECT_TRUE(done) <<
    "the drain of self edge 0 blocked 2 s behind a take of correspondence samples on edge 1";
  EXPECT_EQ(drained.get(), (std::vector<int>{7}));
}

TEST_F(CorrRuntime, OneCorrespondenceTakeEmptiesAKeepLastReaderPastSixteen)
{
  // A KEEP_LAST reader holds at most its depth, so one take loop of
  // depth samples ends (a refilling writer cannot hold the lock past it) and
  // a backlog of 40 on a depth-64 reader is taken in one loop, not in 16s.
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  ingress.pause_corr_takes_for_test(true);
  const std::string t = topic + "_batch";
  auto p = pub_node->create_publisher<std_msgs::msg::Int32>(t, rclcpp::QoS(64));
  auto s = sub_node->create_subscription<std_msgs::msg::Int32>(
    t, rclcpp::QoS(64), [](const std_msgs::msg::Int32 &) {});
  ASSERT_TRUE(publisher_matched(p));
  ASSERT_TRUE(ingress.admit_corr_subscription(7, s));
  std_msgs::msg::Int32 m;
  for (int i = 0; i < 40; ++i) {
    m.data = i;
    p->publish(m);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));  // all reach the reader
  const auto before = ingress.corr_take_stats(false);
  const size_t taken = ingress.take_corr_batch_for_test(7);
  const auto after = ingress.corr_take_stats(false);
  ingress.pause_corr_takes_for_test(false);
  EXPECT_EQ(taken, 40u) << "one take loop took " << taken <<
    " of a backlog of 40 on a depth-64 reader";
  EXPECT_EQ(after.samples - before.samples, 40u) << "the thread counters missed taken samples";
  EXPECT_EQ(
    ros2_lf_binding::IngressRole::corr_batch(true, 64), 64u);
  EXPECT_EQ(
    ros2_lf_binding::IngressRole::corr_batch(false, 64),
    ros2_lf_binding::IngressRole::kCorrKeepAllTakeBatch);
}

TEST_F(CorrRuntime, WorkerTakeOfABacklogIsCounted)
{
  // A worker's take_corr_now of a backlog past 16 counts as one
  // worker call with every sample, apart from the ingress thread's loops.
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  ingress.pause_corr_takes_for_test(true);
  const std::string t = topic + "_worker_batch";
  auto p = pub_node->create_publisher<std_msgs::msg::Int32>(t, rclcpp::QoS(64));
  auto s = sub_node->create_subscription<std_msgs::msg::Int32>(
    t, rclcpp::QoS(64), [](const std_msgs::msg::Int32 &) {});
  ASSERT_TRUE(publisher_matched(p));
  ASSERT_TRUE(ingress.admit_corr_subscription(7, s));
  std_msgs::msg::Int32 m;
  for (int i = 0; i < 40; ++i) {
    m.data = i;
    p->publish(m);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));  // all reach the reader
  const auto wb = ingress.corr_take_stats(true);
  const auto tb = ingress.corr_take_stats(false);
  const size_t taken = ingress.take_corr_now(7);
  const auto wa = ingress.corr_take_stats(true);
  const auto ta = ingress.corr_take_stats(false);
  ingress.pause_corr_takes_for_test(false);
  EXPECT_EQ(taken, 40u) << "the worker took " << taken << " of a backlog of 40";
  EXPECT_EQ(wa.calls - wb.calls, 1u) << "the worker's take_corr_now call was not counted";
  EXPECT_EQ(wa.samples - wb.samples, 40u) << "the worker counters missed taken samples";
  EXPECT_GE(wa.max, 40u) << "the worker counters miss the call's size";
  EXPECT_EQ(ta.samples - tb.samples, 0u) << "a worker take was counted as a thread loop";
  EXPECT_EQ(wa.timed - wb.timed, 40u) << "the rmw gave no reception time to measure the delay";
}

TEST_F(CorrRuntime, BacklogOfFortyIntakeOnBothPaths)
{
  // Measurement: a controlled backlog of 40 (past the KEEP_ALL
  // batch of 16) on a depth-64 KEEP_LAST reader and on a KEEP_ALL reader,
  // taken by the running ingress thread and by a worker's take_corr_now.
  // Prints the loops, full loops, the span from the release to the last take
  // and the mean reception-to-take delay per repetition (intake lines);
  // the delay includes the 50 ms the backlog is held, the span is the intake.
  // Expected counts, derived from corr_batch: KEEP_LAST depth 64 takes all 40
  // in one loop that is not full (40 < 64). KEEP_ALL takes ceil(40 / 16) = 3
  // thread loops that take samples, 2 of them full, and one worker call (3
  // lock-held batches under the 1024 limit, so not full). The thread runs a
  // loop on every admitted reader at each wake and counts an empty loop too,
  // so in the KEEP_ALL phase (two readers admitted) its call count is at least
  // 3, not exactly 3. The full count is exact, an empty loop is never full.
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  constexpr int kBacklog = 40;
  constexpr int kReps = 10;
  uint32_t edge = 7;
  for (const bool keep_all : {false, true}) {
    const std::string t = topic + (keep_all ? "_intake_all" : "_intake");
    const rclcpp::QoS qos = keep_all ? rclcpp::QoS(rclcpp::KeepAll()).reliable() :
      rclcpp::QoS(64);
    auto p = pub_node->create_publisher<std_msgs::msg::Int32>(t, qos);
    auto s = sub_node->create_subscription<std_msgs::msg::Int32>(
      t, qos, [](const std_msgs::msg::Int32 &) {});
    ASSERT_TRUE(publisher_matched(p));
    ASSERT_TRUE(ingress.admit_corr_subscription(edge, s));
    const uint64_t want_calls_thread = keep_all ? 3 : 1;
    const uint64_t want_full_thread = keep_all ? 2 : 0;
    std_msgs::msg::Int32 m;
    for (const bool worker : {false, true}) {
      // Force the interleaving the CI runner hit, with an
      // explicit handshake. The test arms the hook per rep. The thread's loop
      // that completes the backlog enters the hook after its samples are
      // counted and before its call is, says so (entered), and holds until
      // the takes are paused or the test has read the stats (read). The test
      // asserts that the hook was entered before its read and that the hook
      // left because of the pause or the read, never because of the bound.
      // So a read that does not wait out the loop sees the call missing in
      // every rep (the hook records the call count it saw on entry), and the
      // bound only keeps a broken test from hanging.
      struct Gate
      {
        std::atomic<bool> armed{false};
        std::atomic<uint64_t> counted{0};
        std::atomic<bool> entered{false};
        std::atomic<bool> read{false};
        std::atomic<bool> exited{false};
        std::atomic<bool> bound_hit{false};
        std::atomic<uint64_t> calls_at_entry{0};  // thread calls recorded before the hooked one
      } gate;
      ingress.set_corr_loop_end_hook_for_test(
        worker ? std::function<void(size_t)>() : [&ingress, &gate](size_t n) {
          if (n == 0 || !gate.armed.load()) {
            return;
          }
          if (gate.counted.fetch_add(n) + n < static_cast<uint64_t>(kBacklog)) {
            return;
          }
          gate.armed.store(false);
          gate.calls_at_entry.store(ingress.corr_take_stats(false).calls);
          gate.entered.store(true);
          const auto bound = std::chrono::steady_clock::now() + std::chrono::seconds(5);
          while (!ingress.corr_takes_paused_for_test() && !gate.read.load()) {
            if (std::chrono::steady_clock::now() >= bound) {
              gate.bound_hit.store(true);
              break;
            }
            std::this_thread::yield();
          }
          gate.exited.store(true);
        });
      struct HookReset  // also on an early ASSERT return, so no hook outlives the gate
      {
        ros2_lf_binding::IngressRole & ingress;
        ~HookReset() {ingress.set_corr_loop_end_hook_for_test(nullptr);}
      } hook_reset{ingress};
      for (int rep = 0; rep < kReps; ++rep) {
        ingress.pause_corr_takes_for_test(true);
        for (int i = 0; i < kBacklog; ++i) {
          m.data = i;
          p->publish(m);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));  // all reach the reader
        const auto before = ingress.corr_take_stats(worker);
        const auto t0 = std::chrono::steady_clock::now();
        size_t taken = 0;
        if (!worker) {
          gate.counted.store(0);
          gate.entered.store(false);
          gate.read.store(false);
          gate.exited.store(false);
          gate.bound_hit.store(false);
          gate.armed.store(true);
        }
        if (worker) {
          taken = ingress.take_corr_now(edge);
          ingress.pause_corr_takes_for_test(false);
        } else {
          ingress.pause_corr_takes_for_test(false);
          const auto give_up = t0 + std::chrono::seconds(2);
          while (ingress.corr_take_stats(false).samples - before.samples <
            static_cast<uint64_t>(kBacklog) && std::chrono::steady_clock::now() < give_up)
          {
          }
          taken = ingress.corr_take_stats(false).samples - before.samples;
          const auto entered_by = std::chrono::steady_clock::now() + std::chrono::seconds(2);
          while (!gate.entered.load() && std::chrono::steady_clock::now() < entered_by) {
            std::this_thread::yield();
          }
          ASSERT_TRUE(gate.entered.load()) <<
            "rep " << rep << ": the loop that took the backlog never entered the hook";
        }
        const auto span_us = std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now() - t0).count();
        // A loop counts its samples as it takes them and its call when it
        // ends, so the thread's last loop may still be in flight here. The
        // pause waits it out (the CI runner read calls=0 without it).
        ingress.pause_corr_takes_for_test(true);
        const auto after = ingress.corr_take_stats(worker);
        if (!worker) {
          gate.read.store(true);
          const auto exited_by = std::chrono::steady_clock::now() + std::chrono::seconds(6);
          while (!gate.exited.load() && std::chrono::steady_clock::now() < exited_by) {
            std::this_thread::yield();
          }
          ASSERT_TRUE(gate.exited.load()) << "rep " << rep << ": the hook never left";
          ASSERT_FALSE(gate.bound_hit.load()) <<
            "rep " << rep << ": the hook left on its 5 s bound, not on the pause or the read";
          // The read must include the hooked loop's own call. An earlier empty
          // loop can satisfy the count below on its own, so this is the check
          // that fails whenever the read does not wait out the loop.
          EXPECT_GT(after.calls, gate.calls_at_entry.load()) <<
            "rep " << rep << ": the stats were read before the hooked loop recorded its call";
        }
        ingress.pause_corr_takes_for_test(false);
        const char * path = worker ? "worker" : "thread";
        ASSERT_EQ(taken, static_cast<size_t>(kBacklog)) <<
          path << " took " << taken << " of " << kBacklog;
        if (worker) {
          EXPECT_EQ(after.calls - before.calls, 1u) << path;
        } else {
          EXPECT_GE(after.calls - before.calls, want_calls_thread) << path;
        }
        EXPECT_EQ(after.full - before.full, worker ? 0u : want_full_thread) << path;
        const uint64_t timed = after.timed - before.timed;
        std::printf(
          "intake: history=%s path=%s rep=%d backlog=%d calls=%llu full=%llu "
          "span_us=%lld delay_mean_us=%.1f\n", keep_all ? "keep_all" : "keep_last_64", path,
          rep, kBacklog,
          static_cast<unsigned long long>(after.calls - before.calls),  // NOLINT(runtime/int)
          static_cast<unsigned long long>(after.full - before.full),  // NOLINT(runtime/int)
          static_cast<long long>(span_us),  // NOLINT(runtime/int)
          timed > 0 ? static_cast<double>(after.delay_sum_ns - before.delay_sum_ns) /
          static_cast<double>(timed) / 1e3 : -1.0);
      }
    }
    ++edge;
  }
}

TEST_F(CorrRuntime, FanInReaderServesEveryMemberEdge)
{
  // A fan-in group's one reader is admitted on its
  // lead 7; a take, and the take lock, for member edge 8 use that reader.
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  ingress.pause_corr_takes_for_test(true);
  const std::string t = topic + "_fan_in";
  auto p = pub_node->create_publisher<std_msgs::msg::Int32>(t, rclcpp::QoS(8));
  auto s = sub_node->create_subscription<std_msgs::msg::Int32>(
    t, rclcpp::QoS(8), [](const std_msgs::msg::Int32 &) {});
  ASSERT_TRUE(publisher_matched(p));
  ASSERT_TRUE(ingress.admit_corr_subscription(7, s, {7, 8}));
  EXPECT_TRUE(ingress.hold_corr_take_for_test(8).owns_lock()) <<
    "member edge 8 found no reader: the group's reader is keyed on its lead 7 only";
  std_msgs::msg::Int32 m;
  for (int i = 0; i < 3; ++i) {
    m.data = i;
    p->publish(m);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));  // all reach the reader
  const size_t taken = ingress.take_corr_batch_for_test(8);
  ingress.pause_corr_takes_for_test(false);
  EXPECT_EQ(taken, 3u) << "a take for member edge 8 did not use the reader of its lead 7";
}

TEST_F(CorrRuntime, DrainTakeEndsUnderASustainedPublisher)
{
  // A worker's take for a drain is bounded by what the reader
  // held at entry, so a writer that never stops cannot keep the worker. A
  // depth that is not a multiple of the batch checks the last batch is cut.
  ASSERT_FALSE(rt::startup(resolver()).has_value());
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  ingress.pause_corr_takes_for_test(true);
  const std::string t = topic + "_sustained";
  auto p = pub_node->create_publisher<std_msgs::msg::Int32>(t, rclcpp::QoS(17));
  auto s = sub_node->create_subscription<std_msgs::msg::Int32>(
    t, rclcpp::QoS(17), [](const std_msgs::msg::Int32 &) {});
  ASSERT_TRUE(publisher_matched(p));
  ASSERT_TRUE(ingress.admit_corr_subscription(7, s));
  std::atomic<bool> stop{false};
  std::thread writer([&] {
      std_msgs::msg::Int32 m;
      while (!stop.load()) {
        p->publish(m);
      }
    });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));  // the reader is full
  auto taken = std::async(std::launch::async, [&] {return ingress.take_corr_now(7);});
  const bool done = taken.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
  stop.store(true);
  writer.join();
  ingress.pause_corr_takes_for_test(false);
  ASSERT_TRUE(done) << "the drain take did not end while a writer kept publishing";
  EXPECT_LE(taken.get(), 17u) << "the drain take went past what the reader held at entry";
}

TEST_F(CorrRuntime, OtherLocalEdgeIsDecidedAtPublishWhileIngressIsStarved)
{
  // Before, on an edge between two nodes the drain took nothing itself
  // and the untaken sample ended missing at the cutoff. The publish now takes
  // it, so a starved ingress thread no longer matters on a local edge.
  dispatch_while_ingress_is_starved(false, 7);
  const auto c = rt::table().counts(0);
  EXPECT_EQ(c.outcomes.count(Outcome::MATCHED) ? c.outcomes.at(Outcome::MATCHED) : 0, 1u);
  uint64_t missing = 0;
  for (const auto & kv : c.outcomes) {
    missing += ros2_lf_binding::corr::is_missing(kv.first) ? kv.second : 0;
  }
  EXPECT_EQ(missing, 0u);
  std::lock_guard<std::mutex> lk(mu);
  EXPECT_EQ(heard, (std::vector<int>{7}));
}

// A sample published just below the stop tag is still in the
// reader when LF returns (the join ended NOT_READY, the sample missing). The
// shutdown reactions stop the ingress thread at the stop tag, and the exit
// backstop stops it before the runtime's atexit shutdown, so the stop drain
//  ran with no taker: it waited its full bound and the sample was
// counted as never arrived. The drain takes the sample itself, late.
TEST_F(CorrRuntime, ALocalSampleIsNeverInFlightAtTheStopDrain)
{
  // On a local edge: the stop drain had to take a sample the
  // stopped ingress thread left in the reader. The publish now takes it, so
  // the join matches, the drain owes nothing and nothing is late.
  publish_while_ingress_is_starved(false, 7);
  ASSERT_FALSE(HasFatalFailure());
  dispatch_all();
  auto & ingress = ros2_lf_binding::IngressRole::instance();
  ingress.stop_and_join();  // the last mailbox close at the stop tag
  ingress.pause_corr_takes_for_test(false);
  uint64_t missing = 0;
  for (const auto & kv : rt::table().counts(0).outcomes) {
    missing += ros2_lf_binding::corr::is_missing(kv.first) ? kv.second : 0;
  }
  EXPECT_EQ(missing, 0u) << "the local sample was not taken at publish";
  const auto t0 = std::chrono::steady_clock::now();
  const size_t owed = rt::drain_in_flight(750);
  const auto took = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0).count();
  EXPECT_EQ(owed, 0u) << "the stop drain still owed a local sample";
  EXPECT_LT(took, 500) << "the stop drain ran to its bound";
  EXPECT_EQ(rt::table().counts(0).samples[ros2_lf_binding::corr::SampleOutcome::LATE], 0u);
}

TEST_F(CorrRuntime, OnlyTheAdmittedSubscriptionInScopeIsDeepened)
{
  ros2_lf_binding::register_corr_edge({0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0});
  auto cb = [](const std_msgs::msg::Int32 &) {};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr legacy, other_key, outside;
  {
    Ros2LfNodeConstructionScope scope("Sub");
    legacy = sub_node->create_subscription<std_msgs::msg::Int32>(
      topic + "_not_admitted", rclcpp::QoS(1), cb);
  }
  {
    Ros2LfNodeConstructionScope scope("Other");
    other_key = sub_node->create_subscription<std_msgs::msg::Int32>(topic, rclcpp::QoS(1), cb);
  }
  outside = sub_node->create_subscription<std_msgs::msg::Int32>(topic, rclcpp::QoS(1), cb);
  EXPECT_EQ(legacy->get_actual_qos().depth(), 1u);
  EXPECT_EQ(other_key->get_actual_qos().depth(), 1u);
  EXPECT_EQ(outside->get_actual_qos().depth(), 1u);
}

TEST_F(CorrRuntime, OfTwinSubscriptionsOnlyTheAdmittedRankIsDeepened)
{
  // The edge's subscription RID has creation rank 0 on the topic. A second,
  // legacy subscription on the same topic keeps the user's depth.
  auto cb = [](const std_msgs::msg::Int32 &) {};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr admitted, legacy;
  {
    Ros2LfNodeConstructionScope scope("Sub");
    admitted = sub_node->create_subscription<std_msgs::msg::Int32>(topic, rclcpp::QoS(1), cb);
    legacy = sub_node->create_subscription<std_msgs::msg::Int32>(topic, rclcpp::QoS(1), cb);
  }
  EXPECT_EQ(admitted->get_actual_qos().depth(), 8u);
  EXPECT_EQ(legacy->get_actual_qos().depth(), 1u) << "the legacy twin was deepened too";
}

TEST_F(CorrRuntime, AFanInGroupsReaderTakesItsDeepestMembersDepth)
{
  // The members of a fan-in group name one reader, so the gate
  // deepens it to the deepest member's reader_depth, not the first edge's.
  ros2_lf_binding::register_corr_edge(
    {0, "Pub", {kPubRid}, topic, "Sub", kSubRid, topic, 0, -1, -1, 0, 0u, 0u, 4u});
  ros2_lf_binding::register_corr_edge(
    {1, "PubB", {kPubRid + 2}, topic, "Sub", kSubRid, topic, 0, -1, -1, 0, 0u, 0u, 12u});
  ros2_lf_binding::set_corr_edge_fan_in(0, 0, 1);
  ros2_lf_binding::set_corr_edge_fan_in(1, 0, 0);
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr reader;
  {
    Ros2LfNodeConstructionScope scope("Sub");
    reader = sub_node->create_subscription<std_msgs::msg::Int32>(
      topic, rclcpp::QoS(1), [](const std_msgs::msg::Int32 &) {});
  }
  EXPECT_EQ(reader->get_actual_qos().depth(), 12u)
    << "the group's one reader holds only its first member's depth";
}

}  // namespace
