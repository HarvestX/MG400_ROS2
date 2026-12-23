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

#include "mg400_plugin/motion_api/servo_j.hpp"

#include <exception>
#include <functional>

#include <mg400_common/kinematics.hpp>

namespace mg400_plugin
{
void ServoJ::configure(
  const mg400_interface::MotionCommander::SharedPtr commander,
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_if,
  const rclcpp::node_interfaces::NodeClockInterface::SharedPtr node_clock_if,
  const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr node_logging_if,
  const rclcpp::node_interfaces::NodeServicesInterface::SharedPtr node_services_if,
  const rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr node_waitables_if,
  const mg400_interface::MG400Interface::SharedPtr mg400_if)
{
  if (!this->configure_base(
      commander, node_base_if, node_clock_if,
      node_logging_if, node_services_if, node_waitables_if, mg400_if))
  {
    return;
  }

  using namespace std::placeholders;  // NOLINT
  const auto group = this->node_base_if_->get_default_callback_group();
  const auto qos = rclcpp::ServicesQoS().get_rmw_qos_profile();
  this->acquire_srv_ = rclcpp::create_service<AcquireAuthority>(
    this->node_base_if_, this->node_services_if_, "acquire_servo_j_authority",
    std::bind(&ServoJ::onAcquireAuthority, this, _1, _2), qos, group);
  this->release_srv_ = rclcpp::create_service<ReleaseAuthority>(
    this->node_base_if_, this->node_services_if_, "release_servo_j_authority",
    std::bind(&ServoJ::onReleaseAuthority, this, _1, _2), qos, group);
}

void ServoJ::configureTopics(rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics_if)
{
  this->target_sub_ = rclcpp::create_subscription<Target>(
    node_topics_if, "servo_j", rclcpp::QoS(1).best_effort(),
    std::bind(&ServoJ::onTarget, this, std::placeholders::_1));
}

void ServoJ::onAcquireAuthority(
  const AcquireAuthority::Request::SharedPtr, AcquireAuthority::Response::SharedPtr res)
{
  res->success = false;
  if (!this->isMotionCommandReady("ServoJ")) {
    return;
  }

  const auto authority =
    this->mg400_interface_->tryAcquireMotionAuthority(mg400_interface::MotionType::SERVO_J);
  if (!authority) {
    this->logMotionRejection("ServoJ", "motion authority unavailable");
    return;
  }

  this->authority_ = authority;
  res->id = authority->id;
  res->success = true;
}

void ServoJ::onReleaseAuthority(
  const ReleaseAuthority::Request::SharedPtr req, ReleaseAuthority::Response::SharedPtr res)
{
  if (!this->authority_ || this->authority_->id != req->id) {
    res->success = false;
    return;
  }

  res->success = this->mg400_interface_->releaseMotionAuthority(*this->authority_);
  this->authority_.reset();
}

void ServoJ::onTarget(const Target & target)
{
  if (!this->authority_ || target.id != this->authority_->id) {
    return;
  }

  const auto & driver = *this->mg400_interface_;
  if (!driver.isMotionAuthorityActive(*this->authority_) || !driver.canSendServoJ()) {
    return;
  }

  const Eigen::Vector4d joints(target.joint_angles.data());
  if (!mg400_common::kinematics::check_constraints(joints).allValid()) {
    RCLCPP_WARN_THROTTLE(
      this->node_logging_if_->get_logger(), *this->node_clock_if_->get_clock(), 1000,
      "ServoJ target is outside the joint limits");
    return;
  }

  try {
    this->commander_->servoJ(target.joint_angles, target.t);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(
      this->node_logging_if_->get_logger(), *this->node_clock_if_->get_clock(), 1000,
      "Failed to send ServoJ target: %s", e.what());
  }
}
}  // namespace mg400_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  mg400_plugin::ServoJ,
  mg400_plugin_base::MotionApiPluginBase)
