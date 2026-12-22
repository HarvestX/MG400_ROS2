// Copyright 2026 HarvestX Inc.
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

#include <gtest/gtest.h>

#include <future>

#include "mg400_interface/control_mode_manager.hpp"

namespace mg400_interface
{
namespace
{

TEST(ControlModeManager, StartsInDefaultAndRejectsUnsupportedModes)
{
  ControlModeManager control;
  EXPECT_EQ(control.get_mode(), ControlMode::DEFAULT);
  EXPECT_FALSE(control.try_start_session(ControlMode::DEFAULT));
  EXPECT_FALSE(control.try_start_session(static_cast<ControlMode>(255)));
  EXPECT_EQ(control.get_mode(), ControlMode::DEFAULT);
}

TEST(ControlModeManager, SuccessfulStartReturnsTheActiveSession)
{
  ControlModeManager control;
  const auto session = control.try_start_session(ControlMode::SERVO_J);
  ASSERT_TRUE(session);
  EXPECT_EQ(session->mode, ControlMode::SERVO_J);
  EXPECT_EQ(control.get_mode(), session->mode);
  EXPECT_TRUE(control.is_session_active(*session));
  EXPECT_FALSE(control.try_start_session(ControlMode::SERVO_J));
  EXPECT_TRUE(control.stop_session(*session));
  EXPECT_FALSE(control.stop_session(*session));
  EXPECT_FALSE(control.is_session_active(*session));
  EXPECT_EQ(control.get_mode(), ControlMode::DEFAULT);
}

TEST(ControlModeManager, IssuesVersion4SessionIds)
{
  ControlModeManager control;
  const auto session = control.try_start_session(ControlMode::SERVO_J);
  ASSERT_TRUE(session);
  const auto & uuid = session->id.uuid;
  EXPECT_EQ(uuid[6] & 0xf0, 0x40);  // Version 4
  EXPECT_EQ(uuid[8] & 0xc0, 0x80);  // RFC 9562 variant
}

TEST(ControlModeManager, CallerDoesNotOwnTheSessionLifetime)
{
  ControlModeManager control;
  auto session = control.try_start_session(ControlMode::SERVO_J);
  ASSERT_TRUE(session);
  const auto copy = *session;
  session.reset();
  EXPECT_EQ(control.get_mode(), ControlMode::SERVO_J);
  EXPECT_TRUE(control.is_session_active(copy));
  EXPECT_TRUE(control.stop_session(copy));
}

TEST(ControlModeManager, RejectsSessionWithMismatchedMode)
{
  ControlModeManager control;
  const auto session = control.try_start_session(ControlMode::SERVO_J);
  ASSERT_TRUE(session);
  auto modified = *session;
  modified.mode = ControlMode::DEFAULT;
  EXPECT_FALSE(control.is_session_active(modified));
  EXPECT_FALSE(control.stop_session(modified));
  EXPECT_TRUE(control.is_session_active(*session));
}

TEST(ControlModeManager, StaleSessionCannotStopNextSession)
{
  ControlModeManager control;
  for (const bool force_stop : {false, true}) {
    const auto previous = control.try_start_session(ControlMode::SERVO_J);
    ASSERT_TRUE(previous);
    if (force_stop) {
      control.force_stop_session();
    } else {
      ASSERT_TRUE(control.stop_session(*previous));
    }
    EXPECT_EQ(control.get_mode(), ControlMode::DEFAULT);
    const auto current = control.try_start_session(ControlMode::SERVO_J);
    ASSERT_TRUE(current);
    EXPECT_NE(previous->id, current->id);
    EXPECT_FALSE(control.is_session_active(*previous));
    EXPECT_FALSE(control.stop_session(*previous));
    EXPECT_TRUE(control.is_session_active(*current));
    EXPECT_EQ(control.get_mode(), ControlMode::SERVO_J);
    EXPECT_TRUE(control.stop_session(*current));
  }
}

TEST(ControlModeManager, RejectsSessionFromAnotherDriver)
{
  ControlModeManager first;
  ControlModeManager second;
  const auto a = first.try_start_session(ControlMode::SERVO_J);
  const auto b = second.try_start_session(ControlMode::SERVO_J);
  ASSERT_TRUE(a);
  ASSERT_TRUE(b);
  EXPECT_NE(a->id, b->id);
  EXPECT_FALSE(first.stop_session(*b));
  EXPECT_FALSE(second.is_session_active(*a));
  EXPECT_TRUE(first.is_session_active(*a));
  EXPECT_TRUE(second.is_session_active(*b));
}

TEST(ControlModeManager, ForceStopWithoutSessionKeepsDefaultMode)
{
  ControlModeManager control;
  control.force_stop_session();
  EXPECT_EQ(control.get_mode(), ControlMode::DEFAULT);
  EXPECT_TRUE(control.try_start_session(ControlMode::SERVO_J));
}

TEST(ControlModeManager, ConcurrentClientsReceiveOnlyOneSession)
{
  ControlModeManager control;
  std::promise<void> start;
  const auto ready = start.get_future().share();
  const auto request = [&]() {
      ready.wait();
      return control.try_start_session(ControlMode::SERVO_J);
    };
  auto first = std::async(std::launch::async, request);
  auto second = std::async(std::launch::async, request);
  start.set_value();
  const auto a = first.get();
  const auto b = second.get();
  ASSERT_NE(a.has_value(), b.has_value());
  const auto & winner = a ? *a : *b;
  EXPECT_TRUE(control.is_session_active(winner));
}

}  // namespace
}  // namespace mg400_interface
