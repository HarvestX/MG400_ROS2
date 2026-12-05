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

#ifndef MG400_PLUGIN__MOTION_API__JOINT_GOAL_ERROR_HPP_
#define MG400_PLUGIN__MOTION_API__JOINT_GOAL_ERROR_HPP_

#include <array>
#include <cmath>

#include <mg400_interface/command_utils.hpp>
#include <rclcpp/rclcpp.hpp>

namespace mg400_plugin
{
struct JointGoalError
{
  JointGoalError(const std::array<double, 4> & actual, const std::array<double, 4> & goal)
  : j1(actual[0] - goal[0]),
    j2(actual[1] - goal[1]),
    j3(actual[2] - goal[2]),
    j4(actual[3] - goal[3])
  {}

  bool withinTolerance() const
  {
    return std::abs(j1) < joint_tolerance_rad && std::abs(j2) < joint_tolerance_rad &&
           std::abs(j3) < joint_tolerance_rad && std::abs(j4) < joint_tolerance_rad;
  }

  void logTimeout(
    const rclcpp::Logger & logger, const char * command,
    const std::array<double, 4> & actual) const
  {
    using mg400_interface::rad2degree;
    RCLCPP_ERROR(
      logger, "%s execution timeout: joints_in_tolerance=%s. Last checked J1-J4 (deg) = "
      "{%.3f, %.3f, %.3f, %.3f}. Actual minus goal (deg) = {%f, %f, %f, %f} "
      "(required absolute error per joint < %g deg)",
      command, withinTolerance() ? "true" : "false",
      rad2degree(actual[0]), rad2degree(actual[1]), rad2degree(actual[2]), rad2degree(actual[3]),
      rad2degree(j1), rad2degree(j2), rad2degree(j3), rad2degree(j4),
      rad2degree(joint_tolerance_rad));
  }

private:
  static constexpr double joint_tolerance_rad = mg400_interface::TO_RADIAN;  // 1 degree
  double j1, j2, j3, j4;
};
}  // namespace mg400_plugin
#endif  // MG400_PLUGIN__MOTION_API__JOINT_GOAL_ERROR_HPP_
