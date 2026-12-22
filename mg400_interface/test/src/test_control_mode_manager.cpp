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
  EXPECT_EQ(control.getControlMode(), ControlMode::DEFAULT);
  EXPECT_FALSE(control.tryStartSession(ControlMode::DEFAULT));
  EXPECT_FALSE(control.tryStartSession(static_cast<ControlMode>(255)));
  EXPECT_EQ(control.getControlMode(), ControlMode::DEFAULT);
}

TEST(ControlModeManager, SuccessfulStartReturnsTheActiveSession)
{
  ControlModeManager control;
  const auto session = control.tryStartSession(ControlMode::SERVO_J);
  ASSERT_TRUE(session);
  EXPECT_EQ(session->mode, ControlMode::SERVO_J);
  EXPECT_EQ(control.getControlMode(), session->mode);
  EXPECT_TRUE(control.isSessionActive(*session));
  EXPECT_FALSE(control.tryStartSession(ControlMode::SERVO_J));
  EXPECT_TRUE(control.stopSession(*session));
  EXPECT_FALSE(control.stopSession(*session));
  EXPECT_FALSE(control.isSessionActive(*session));
  EXPECT_EQ(control.getControlMode(), ControlMode::DEFAULT);
}

TEST(ControlModeManager, IssuesVersion4SessionIds)
{
  ControlModeManager control;
  const auto session = control.tryStartSession(ControlMode::SERVO_J);
  ASSERT_TRUE(session);
  const auto & uuid = session->id.uuid;
  EXPECT_EQ(uuid[6] & 0xf0, 0x40);  // Version 4
  EXPECT_EQ(uuid[8] & 0xc0, 0x80);  // RFC 9562 variant
}

TEST(ControlModeManager, CallerDoesNotOwnTheSessionLifetime)
{
  ControlModeManager control;
  auto session = control.tryStartSession(ControlMode::SERVO_J);
  ASSERT_TRUE(session);
  const auto copy = *session;
  session.reset();
  EXPECT_EQ(control.getControlMode(), ControlMode::SERVO_J);
  EXPECT_TRUE(control.isSessionActive(copy));
  EXPECT_TRUE(control.stopSession(copy));
}

TEST(ControlModeManager, RejectsSessionWithMismatchedMode)
{
  ControlModeManager control;
  const auto session = control.tryStartSession(ControlMode::SERVO_J);
  ASSERT_TRUE(session);
  auto modified = *session;
  modified.mode = ControlMode::DEFAULT;
  EXPECT_FALSE(control.isSessionActive(modified));
  EXPECT_FALSE(control.stopSession(modified));
  EXPECT_TRUE(control.isSessionActive(*session));
}

TEST(ControlModeManager, StaleSessionCannotStopNextSession)
{
  ControlModeManager control;
  for (const bool force_stop : {false, true}) {
    const auto previous = control.tryStartSession(ControlMode::SERVO_J);
    ASSERT_TRUE(previous);
    if (force_stop) {
      control.forceStopSession();
    } else {
      ASSERT_TRUE(control.stopSession(*previous));
    }
    EXPECT_EQ(control.getControlMode(), ControlMode::DEFAULT);
    const auto current = control.tryStartSession(ControlMode::SERVO_J);
    ASSERT_TRUE(current);
    EXPECT_NE(previous->id, current->id);
    EXPECT_FALSE(control.isSessionActive(*previous));
    EXPECT_FALSE(control.stopSession(*previous));
    EXPECT_TRUE(control.isSessionActive(*current));
    EXPECT_EQ(control.getControlMode(), ControlMode::SERVO_J);
    EXPECT_TRUE(control.stopSession(*current));
  }
}

TEST(ControlModeManager, RejectsSessionFromAnotherDriver)
{
  ControlModeManager first;
  ControlModeManager second;
  const auto a = first.tryStartSession(ControlMode::SERVO_J);
  const auto b = second.tryStartSession(ControlMode::SERVO_J);
  ASSERT_TRUE(a);
  ASSERT_TRUE(b);
  EXPECT_NE(a->id, b->id);
  EXPECT_FALSE(first.stopSession(*b));
  EXPECT_FALSE(second.isSessionActive(*a));
  EXPECT_TRUE(first.isSessionActive(*a));
  EXPECT_TRUE(second.isSessionActive(*b));
}

TEST(ControlModeManager, ForceStopWithoutSessionKeepsDefaultMode)
{
  ControlModeManager control;
  control.forceStopSession();
  EXPECT_EQ(control.getControlMode(), ControlMode::DEFAULT);
  EXPECT_TRUE(control.tryStartSession(ControlMode::SERVO_J));
}

TEST(ControlModeManager, ConcurrentClientsReceiveOnlyOneSession)
{
  ControlModeManager control;
  std::promise<void> start;
  const auto ready = start.get_future().share();
  const auto request = [&]() {
      ready.wait();
      return control.tryStartSession(ControlMode::SERVO_J);
    };
  auto first = std::async(std::launch::async, request);
  auto second = std::async(std::launch::async, request);
  start.set_value();
  const auto a = first.get();
  const auto b = second.get();
  ASSERT_NE(a.has_value(), b.has_value());
  const auto & winner = a ? *a : *b;
  EXPECT_TRUE(control.isSessionActive(winner));
}

}  // namespace
}  // namespace mg400_interface
