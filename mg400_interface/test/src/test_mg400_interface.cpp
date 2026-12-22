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

#include <array>
#include <string>

#include <mg400_msgs/msg/robot_mode.hpp>

#include "mg400_interface/mg400_interface.hpp"
#include "motion_conditions.hpp"

namespace mg400_interface
{

using RobotMode = mg400_msgs::msg::RobotMode;

TEST(MG400Interface, RejectsMotionWithoutFeedback)
{
  MG400Interface driver("127.0.0.1");
  EXPECT_FALSE(driver.canStartMotion());
  EXPECT_FALSE(driver.canStopJog());
  EXPECT_FALSE(driver.tryStartControlSession(ControlMode::SERVO_J));

  ASSERT_TRUE(driver.configure());
  std::string reason;
  EXPECT_FALSE(driver.canStartMotion(&reason));
  EXPECT_EQ(reason, "no realtime feedback");
  EXPECT_FALSE(driver.canStopJog(&reason));
  EXPECT_EQ(reason, "no realtime feedback");
}

TEST(MG400Interface, DefaultControlAllowsMotionOnlyWhenEnabled)
{
  EXPECT_TRUE(detail::canStartMotion(RobotMode::ENABLE, ControlMode::DEFAULT));
  EXPECT_TRUE(detail::canStopJog(RobotMode::ENABLE, ControlMode::DEFAULT));
  EXPECT_FALSE(detail::canStartMotion(RobotMode::JOG, ControlMode::DEFAULT));
  EXPECT_TRUE(detail::canStopJog(RobotMode::JOG, ControlMode::DEFAULT));
}

TEST(MG400Interface, ReservedControlOnlyAllowsStoppingAnActiveJog)
{
  EXPECT_FALSE(detail::canStartMotion(RobotMode::ENABLE, ControlMode::SERVO_J));
  EXPECT_FALSE(detail::canStopJog(RobotMode::ENABLE, ControlMode::SERVO_J));
  EXPECT_FALSE(detail::canStartMotion(RobotMode::JOG, ControlMode::SERVO_J));
  EXPECT_TRUE(detail::canStopJog(RobotMode::JOG, ControlMode::SERVO_J));
}

TEST(MG400Interface, OtherModesRejectAllMotionRequests)
{
  const std::array modes = {
    RobotMode::INIT, RobotMode::BRAKE_OPEN, RobotMode::DISABLED, RobotMode::BACKDRIVE,
    RobotMode::RUNNING, RobotMode::RECORDING, RobotMode::ERROR, RobotMode::PAUSE,
    RobotMode::INVALID, uint64_t{0},
  };
  for (const auto mode : modes) {
    for (const auto control : {ControlMode::DEFAULT, ControlMode::SERVO_J}) {
      EXPECT_FALSE(detail::canStartMotion(mode, control)) << mode;
      EXPECT_FALSE(detail::canStopJog(mode, control)) << mode;
    }
  }
}

}  // namespace mg400_interface
