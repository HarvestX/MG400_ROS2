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

#ifndef MG400_INTERFACE__SRC__MOTION_CONDITIONS_HPP_
#define MG400_INTERFACE__SRC__MOTION_CONDITIONS_HPP_

#include <cstdint>

#include <mg400_msgs/msg/robot_mode.hpp>

#include "mg400_interface/control_mode_manager.hpp"

namespace mg400_interface::detail
{
inline bool canStartMotion(uint64_t robot_mode, ControlMode control_mode) noexcept
{
  return robot_mode == mg400_msgs::msg::RobotMode::ENABLE && control_mode == ControlMode::DEFAULT;
}

inline bool canStopJog(uint64_t robot_mode, ControlMode control_mode) noexcept
{
  // A session can start during a jog. The client must still be able to stop it.
  return robot_mode == mg400_msgs::msg::RobotMode::JOG || canStartMotion(robot_mode, control_mode);
}
}  // namespace mg400_interface::detail

#endif  // MG400_INTERFACE__SRC__MOTION_CONDITIONS_HPP_
