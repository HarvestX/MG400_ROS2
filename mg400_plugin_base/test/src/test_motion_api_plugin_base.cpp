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

#include <mg400_msgs/msg/robot_mode.hpp>

#include "mg400_plugin_base/api_plugin_base.hpp"

namespace mg400_plugin_base
{

using RobotMode = mg400_msgs::msg::RobotMode;
using Policy = MotionApiPluginBase::CommandPolicy;

TEST(TestMotionApiPluginBase, StandardCommandRequiresEnable)
{
  EXPECT_TRUE(MotionApiPluginBase::isMotionModeReady(RobotMode::ENABLE));
  EXPECT_FALSE(MotionApiPluginBase::isMotionModeReady(RobotMode::JOG));
}

TEST(TestMotionApiPluginBase, JogStopAllowsEnableOrJog)
{
  EXPECT_TRUE(MotionApiPluginBase::isMotionModeReady(RobotMode::ENABLE, Policy::JOG_STOP));
  EXPECT_TRUE(MotionApiPluginBase::isMotionModeReady(RobotMode::JOG, Policy::JOG_STOP));
}

TEST(TestMotionApiPluginBase, OtherModesRejectAllMotionRequests)
{
  const std::array modes = {
    RobotMode::INIT, RobotMode::BRAKE_OPEN, RobotMode::DISABLED, RobotMode::BACKDRIVE,
    RobotMode::RUNNING, RobotMode::RECORDING, RobotMode::ERROR, RobotMode::PAUSE,
    RobotMode::INVALID, uint64_t{0},
  };
  for (const auto mode : modes) {
    EXPECT_FALSE(MotionApiPluginBase::isMotionModeReady(mode)) << mode;
    EXPECT_FALSE(MotionApiPluginBase::isMotionModeReady(mode, Policy::JOG_STOP)) << mode;
  }
}

}  // namespace mg400_plugin_base
