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

#include <functional>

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
  this->start_srv_ = rclcpp::create_service<StartSession>(
    this->node_base_if_, this->node_services_if_, "start_servo_j_session",
    std::bind(&ServoJ::onStartSession, this, _1, _2), qos, group);
  this->end_srv_ = rclcpp::create_service<EndSession>(
    this->node_base_if_, this->node_services_if_, "end_servo_j_session",
    std::bind(&ServoJ::onEndSession, this, _1, _2), qos, group);
}

void ServoJ::onStartSession(
  const StartSession::Request::SharedPtr, StartSession::Response::SharedPtr res)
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

void ServoJ::onEndSession(
  const EndSession::Request::SharedPtr req, EndSession::Response::SharedPtr res)
{
  if (!this->authority_ || this->authority_->id != req->id) {
    res->success = false;
    return;
  }

  res->success = this->mg400_interface_->releaseMotionAuthority(*this->authority_);
  this->authority_.reset();
}
}  // namespace mg400_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  mg400_plugin::ServoJ,
  mg400_plugin_base::MotionApiPluginBase)
