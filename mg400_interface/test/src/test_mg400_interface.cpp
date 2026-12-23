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

TEST(MG400Interface, RejectsAuthorityWithoutFeedback)
{
  MG400Interface driver("127.0.0.1");
  EXPECT_FALSE(driver.tryAcquireMotionAuthority(MotionType::MOVE));
  ASSERT_TRUE(driver.configure());
  for (const auto type : {MotionType::MOVE, MotionType::JOG, MotionType::SERVO_J}) {
    EXPECT_FALSE(driver.tryAcquireMotionAuthority(type));
  }
  EXPECT_EQ(driver.getMotionType(), MotionType::NONE);
}

TEST(MG400Interface, RejectsMotionWithoutFeedback)
{
  MG400Interface driver("127.0.0.1");
  EXPECT_FALSE(driver.canStartMotion());
  EXPECT_FALSE(driver.canStopJog());
  EXPECT_FALSE(driver.canSendServoJ());

  ASSERT_TRUE(driver.configure());
  std::string reason;
  EXPECT_FALSE(driver.canStartMotion(&reason));
  EXPECT_EQ(reason, "no realtime feedback");
  EXPECT_FALSE(driver.canStopJog(&reason));
  EXPECT_EQ(reason, "no realtime feedback");
  EXPECT_FALSE(driver.canSendServoJ(&reason));
  EXPECT_EQ(reason, "no realtime feedback");
}

TEST(MG400Interface, AllowsMotionWhenEnabledAndOnlyStopDuringJog)
{
  EXPECT_TRUE(detail::canStartMotion(RobotMode::ENABLE));
  EXPECT_TRUE(detail::canStopJog(RobotMode::ENABLE));
  EXPECT_FALSE(detail::canStartMotion(RobotMode::JOG));
  EXPECT_TRUE(detail::canStopJog(RobotMode::JOG));
  EXPECT_FALSE(detail::canSendServoJ(RobotMode::JOG));
}

TEST(MG400Interface, AllowsServoJTargetsWhileEnabledOrRunning)
{
  EXPECT_TRUE(detail::canSendServoJ(RobotMode::ENABLE));
  EXPECT_TRUE(detail::canSendServoJ(RobotMode::RUNNING));
  EXPECT_FALSE(detail::canStartMotion(RobotMode::RUNNING));
  EXPECT_FALSE(detail::canStopJog(RobotMode::RUNNING));
}

TEST(MG400Interface, OtherModesRejectAllMotionRequests)
{
  const std::array modes = {
    RobotMode::INIT, RobotMode::BRAKE_OPEN, RobotMode::DISABLED, RobotMode::BACKDRIVE,
    RobotMode::RECORDING, RobotMode::ERROR, RobotMode::PAUSE,
    RobotMode::INVALID, uint64_t{0},
  };
  for (const auto mode : modes) {
    EXPECT_FALSE(detail::canStartMotion(mode)) << mode;
    EXPECT_FALSE(detail::canStopJog(mode)) << mode;
    EXPECT_FALSE(detail::canSendServoJ(mode)) << mode;
  }
}

}  // namespace mg400_interface
