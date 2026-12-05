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

#ifndef MG400_PLUGIN__MOTION_API__POSE_GOAL_ERROR_HPP_
#define MG400_PLUGIN__MOTION_API__POSE_GOAL_ERROR_HPP_

#include <cmath>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mg400_interface/command_utils.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace mg400_plugin
{
struct PoseGoalError
{
  PoseGoalError(const geometry_msgs::msg::Pose & actual, const geometry_msgs::msg::Pose & goal)
  : x(actual.position.x - goal.position.x),
    y(actual.position.y - goal.position.y),
    z(actual.position.z - goal.position.z),
    yaw(tf2::getYaw(actual.orientation) - tf2::getYaw(goal.orientation))
  {}

  bool withinTolerance() const
  {
    return std::abs(x) < position_tolerance_m && std::abs(y) < position_tolerance_m &&
           std::abs(z) < position_tolerance_m && std::abs(yaw) < yaw_tolerance_rad;
  }

  void logTimeout(
    const rclcpp::Logger & logger, const char * command,
    const geometry_msgs::msg::PoseStamped & actual) const
  {
    const auto & position = actual.pose.position;
    RCLCPP_ERROR(
      logger, "%s execution timeout: pose_in_tolerance=%s. Last checked flange pose in %s: "
      "XYZ (mm) = {%.3f, %.3f, %.3f}, yaw (deg) = %.3f. "
      "Actual minus goal: XYZ (mm) = {%f, %f, %f}, yaw (deg) = %f "
      "(required absolute errors: each axis < %g mm, yaw < %g deg)",
      command, withinTolerance() ? "true" : "false", actual.header.frame_id.c_str(),
      mg400_interface::m2mm(position.x), mg400_interface::m2mm(position.y),
      mg400_interface::m2mm(position.z),
      mg400_interface::rad2degree(tf2::getYaw(actual.pose.orientation)),
      mg400_interface::m2mm(x), mg400_interface::m2mm(y), mg400_interface::m2mm(z),
      mg400_interface::rad2degree(yaw), mg400_interface::m2mm(position_tolerance_m),
      mg400_interface::rad2degree(yaw_tolerance_rad));
  }

private:
  static constexpr double position_tolerance_m = 5e-3;
  static constexpr double yaw_tolerance_rad = 1.74e-2;
  double x, y, z, yaw;
};
}  // namespace mg400_plugin
#endif  // MG400_PLUGIN__MOTION_API__POSE_GOAL_ERROR_HPP_
