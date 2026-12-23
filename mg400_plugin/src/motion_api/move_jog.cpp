// Copyright 2022 HarvestX Inc.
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

#include "mg400_plugin/motion_api/move_jog.hpp"

#include <string>

namespace mg400_plugin
{
void MoveJog::configure(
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
  this->srv_ = rclcpp::create_service<ServiceT, CallbackT>(
    this->node_base_if_,
    this->node_services_if_,
    "move_jog",
    std::bind(&MoveJog::onServiceCall, this, _1, _2),
    rclcpp::ServicesQoS().get_rmw_qos_profile(),
    this->node_base_if_->get_default_callback_group());
}


void MoveJog::onServiceCall(
  const ServiceT::Request::SharedPtr req,
  ServiceT::Response::SharedPtr res)
{
  res->error_id = -1;
  const bool stop = req->jog.jog_mode.empty();
  if (stop) {
    std::string reason;
    if (!this->mg400_interface_ || !this->mg400_interface_->canStopJog(&reason)) {
      this->logMotionRejection("MoveJog", reason);
      return;
    }
  } else if (!this->isMotionCommandReady("MoveJog")) {
    return;
  }

  auto & driver = *this->mg400_interface_;
  // The plugin survives a reconnect, but the previous jog authority does not.
  const bool already_held = this->authority_ && driver.isMotionAuthorityActive(*this->authority_);
  if (already_held && !stop) {
    this->logMotionRejection("MoveJog", "jog already active");
    return;
  }
  if (!already_held) {
    this->authority_ = driver.tryAcquireMotionAuthority(mg400_interface::MotionType::JOG);
    if (!this->authority_) {
      this->logMotionRejection("MoveJog", "motion authority unavailable");
      return;
    }
  }

  try {
    this->commander_->moveJog(req->jog.jog_mode);
    res->error_id = 0;
  } catch (const std::runtime_error & ex) {
    RCLCPP_ERROR(this->node_logging_if_->get_logger(), "%s", ex.what());
  } catch (...) {
    RCLCPP_ERROR(this->node_logging_if_->get_logger(), "Interface Error");
  }

  const bool sent = res->error_id == 0;
  if ((sent && stop) || (!sent && !already_held)) {
    driver.releaseMotionAuthority(*this->authority_);
    this->authority_.reset();
  }
}
}  // namespace mg400_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  mg400_plugin::MoveJog,
  mg400_plugin_base::MotionApiPluginBase)
