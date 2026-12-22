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

#include "mg400_interface/mg400_interface.hpp"
#include "motion_conditions.hpp"

namespace mg400_interface
{

namespace
{
bool checkMotion(
  const MG400Interface & driver, bool (* allowed)(uint64_t, ControlMode) noexcept,
  std::string * rejection_reason)
{
  uint64_t robot_mode;
  if (!driver.ok() || !driver.realtime_tcp_interface->getRobotMode(robot_mode)) {
    if (rejection_reason) {
      *rejection_reason = "no realtime feedback";
    }
    return false;
  }

  const auto control_mode = driver.getControlMode();
  if (allowed(robot_mode, control_mode)) {
    return true;
  }
  if (rejection_reason) {
    *rejection_reason = "robot_mode=" + std::to_string(robot_mode) +
      ", control_mode=" + std::to_string(static_cast<unsigned int>(control_mode));
  }
  return false;
}
}  // namespace

MG400Interface::MG400Interface(const std::string & ip_address)
: IP(ip_address)
{
}

bool MG400Interface::configure(const std::string & frame_id_prefix)
{
  this->dashboard_tcp_if_ = std::make_unique<DashboardTcpInterface>(this->IP);
  this->motion_tcp_if_ = std::make_unique<MotionTcpInterface>(this->IP);
  this->realtime_tcp_interface = std::make_shared<RealtimeFeedbackTcpInterface>(
    this->IP, frame_id_prefix);

  this->controller_error_msg_generator =
    std::make_unique<ErrorMsgGenerator>("alarm_controller.json");
  this->servo_error_msg_generator =
    std::make_unique<ErrorMsgGenerator>("alarm_servo.json");

  this->dashboard_commander = std::make_shared<DashboardCommander>(this->dashboard_tcp_if_.get());
  this->motion_commander = std::make_shared<MotionCommander>(this->motion_tcp_if_.get());

  return this->controller_error_msg_generator->loadJsonFile() &&
         this->servo_error_msg_generator->loadJsonFile();
}


bool MG400Interface::activate()
{
  using namespace std::chrono_literals;  // NOLINT
  this->dashboard_tcp_if_->init();
  this->realtime_tcp_interface->init();
  this->motion_tcp_if_->init();

  // Wait for the connection to be established.
  auto clock = rclcpp::Clock();
  const auto start = clock.now();
  const auto timeout = rclcpp::Duration::from_seconds(10.0);
  while ((clock.now() - start) < timeout) {
    if (this->isConnected()) {
      break;
    }
    rclcpp::sleep_for(500ms);
    RCLCPP_INFO(this->getLogger(), "Connecting to DOBOT MG400 at %s ...", this->IP.c_str());
  }
  if (!this->isConnected()) {
    RCLCPP_ERROR(this->getLogger(), "Could not connect to DOBOT MG400.");
    this->deactivate();
    return false;
  }

  // Wait for the data to be received.
  const auto data_timeout = rclcpp::Duration::from_seconds(10.0);
  const auto data_start = clock.now();
  while ((clock.now() - data_start) < data_timeout) {
    if (this->ok()) {
      break;
    }
    rclcpp::sleep_for(500ms);
  }
  if (!this->ok()) {
    RCLCPP_ERROR(this->getLogger(), "Connection established but no data received.");
    this->deactivate();
    return false;
  }

  RCLCPP_INFO(this->getLogger(), "Connected to DOBOT MG400");
  return true;
}

bool MG400Interface::deactivate()
{
  // disconnect each interface in parallel because it takes time sometimes.
  std::thread discnt_dashboard_tcp_if_([this]() {this->dashboard_tcp_if_->disConnect();});
  std::thread discnt_realtime_tcp_if_([this]() {this->realtime_tcp_interface->disConnect();});
  std::thread discnt_motion_tcp_if_([this]() {this->motion_tcp_if_->disConnect();});
  discnt_dashboard_tcp_if_.join();
  discnt_realtime_tcp_if_.join();
  discnt_motion_tcp_if_.join();
  this->control_modes_.forceStopSession();

  return true;
}

bool MG400Interface::ok() const
{
  // When MG400 is being initialized when booting up, realtime tcp interface
  // will be connected but not active yet.
  // We assume MG400Interface is ok when realtime tcp interface is active.
  return this->isConnected() &&
         this->realtime_tcp_interface->isActive();
}

bool MG400Interface::canStartMotion(std::string * rejection_reason) const
{
  return checkMotion(*this, detail::canStartMotion, rejection_reason);
}

bool MG400Interface::canStopJog(std::string * rejection_reason) const
{
  return checkMotion(*this, detail::canStopJog, rejection_reason);
}

ControlMode MG400Interface::getControlMode() const
{
  return this->control_modes_.getControlMode();
}

std::optional<MG400Interface::ControlSession> MG400Interface::tryStartControlSession(
  ControlMode mode)
{
  if (!this->ok()) {
    return std::nullopt;
  }
  return this->control_modes_.tryStartSession(mode);
}

bool MG400Interface::isControlSessionActive(const ControlSession & session) const
{
  return this->control_modes_.isSessionActive(session);
}

bool MG400Interface::stopControlSession(const ControlSession & session)
{
  return this->control_modes_.stopSession(session);
}

const rclcpp::Logger MG400Interface::getLogger() noexcept
{
  return rclcpp::get_logger("MG400Interface");
}

bool MG400Interface::isConnected() const
{
  return this->dashboard_tcp_if_ && this->realtime_tcp_interface && this->motion_tcp_if_ &&
         this->dashboard_tcp_if_->isConnected() &&
         this->realtime_tcp_interface->isConnected() &&
         this->motion_tcp_if_->isConnected();
}
}  // namespace mg400_interface
