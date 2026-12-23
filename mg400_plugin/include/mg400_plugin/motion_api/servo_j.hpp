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

#ifndef MG400_PLUGIN__MOTION_API__SERVO_J_HPP_
#define MG400_PLUGIN__MOTION_API__SERVO_J_HPP_

#include <chrono>

#include <mg400_msgs/msg/servo_j.hpp>
#include <mg400_msgs/srv/acquire_servo_j_authority.hpp>
#include <mg400_msgs/srv/release_servo_j_authority.hpp>
#include <mg400_plugin_base/api_plugin_base.hpp>

namespace mg400_plugin
{
class ServoJ final : public mg400_plugin_base::MotionApiPluginBase
{
public:
  void configure(
    const mg400_interface::MotionCommander::SharedPtr,
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr,
    const rclcpp::node_interfaces::NodeClockInterface::SharedPtr,
    const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr,
    const rclcpp::node_interfaces::NodeServicesInterface::SharedPtr,
    const rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr,
    const mg400_interface::MG400Interface::SharedPtr) override;
  void configureTopics(rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr) override;

private:
  using Target = mg400_msgs::msg::ServoJ;
  using AcquireAuthority = mg400_msgs::srv::AcquireServoJAuthority;
  using ReleaseAuthority = mg400_msgs::srv::ReleaseServoJAuthority;
  using Clock = std::chrono::steady_clock;

  rclcpp::Service<AcquireAuthority>::SharedPtr acquire_srv_;
  rclcpp::Service<ReleaseAuthority>::SharedPtr release_srv_;
  rclcpp::Subscription<Target>::SharedPtr target_sub_;
  rclcpp::TimerBase::SharedPtr authority_timer_;
  Clock::time_point authority_deadline_{};

  void checkAuthority();
  bool releaseAuthority();
  void onAcquireAuthority(
    const AcquireAuthority::Request::SharedPtr, AcquireAuthority::Response::SharedPtr);
  void onReleaseAuthority(
    const ReleaseAuthority::Request::SharedPtr, ReleaseAuthority::Response::SharedPtr);
  void onTarget(const Target & target);
};
}  // namespace mg400_plugin

#endif  // MG400_PLUGIN__MOTION_API__SERVO_J_HPP_
