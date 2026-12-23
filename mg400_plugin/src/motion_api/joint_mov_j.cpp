// Copyright 2025 HarvestX Inc.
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

#include "mg400_plugin/motion_api/joint_mov_j.hpp"

#include <rcpputils/scope_exit.hpp>

#include "goal_error_joint.hpp"

namespace mg400_plugin
{

void JointMovJ::configure(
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

  this->action_server_ =
    rclcpp_action::create_server<ActionT>(
    this->node_base_if_,
    this->node_clock_if_,
    this->node_logging_if_,
    this->node_waitable_if_,
    "joint_mov_j",
    std::bind(&JointMovJ::handle_goal, this, _1, _2),
    std::bind(&JointMovJ::handle_cancel, this, _1),
    std::bind(&JointMovJ::handle_accepted, this, _1),
    rcl_action_server_get_default_options(),
    this->node_base_if_->get_default_callback_group());
}

rclcpp_action::GoalResponse JointMovJ::handle_goal(
  const rclcpp_action::GoalUUID & /*uuid*/, ActionT::Goal::ConstSharedPtr /*goal*/)
{
  if (!this->isMotionCommandReady("JointMovJ")) {
    return rclcpp_action::GoalResponse::REJECT;
  }

  std::lock_guard<std::mutex> lock(this->authority_mutex_);
  if (this->authority_) {
    return rclcpp_action::GoalResponse::REJECT;
  }
  this->authority_ =
    this->mg400_interface_->tryAcquireMotionAuthority(mg400_interface::MotionType::MOVE);
  if (!this->authority_) {
    this->logMotionRejection("JointMovJ", "motion authority unavailable");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse JointMovJ::handle_cancel(
  const std::shared_ptr<GoalHandle>)
{
  RCLCPP_INFO(
    this->node_logging_if_->get_logger(), "Received request to cancel goal");
  // TODO(anyone): Should stop movJ
  return rclcpp_action::CancelResponse::ACCEPT;
}

void JointMovJ::handle_accepted(
  const std::shared_ptr<GoalHandle> goal_handle)
{
  using namespace std::placeholders;  // NOLINT
  std::thread{std::bind(&JointMovJ::execute, this, _1), goal_handle}.detach();
}


void JointMovJ::execute(const std::shared_ptr<GoalHandle> goal_handle)
{
  auto release_authority = rcpputils::make_scope_exit(
    [this]() {
      std::lock_guard<std::mutex> lock(this->authority_mutex_);
      this->mg400_interface_->releaseMotionAuthority(*this->authority_);
      this->authority_.reset();
    });

  rclcpp::Rate control_freq(10);  // Hz

  const auto & goal = goal_handle->get_goal();

  auto feedback = std::make_shared<ActionT::Feedback>();
  auto result = std::make_shared<ActionT::Result>();
  result->result = false;

  // check if the requested goal is inside the mg400 range
  std::array<double, 4> goal_angles = {
    goal->joint_angles[0],
    goal->joint_angles[1],
    goal->joint_angles[2],
    goal->joint_angles[3]
  };

  if (!this->mg400_ik_util_.InMG400Range(
      std::vector<double>(
        goal_angles.begin(),
        goal_angles.end())))
  {
    RCLCPP_ERROR(this->node_logging_if_->get_logger(), "The angles are outside of the range.");
    result->result = false;
    result->error_id.controller.ids.emplace_back(18);
    goal_handle->abort(result);
    return;
  }

  if (!this->isMotionCommandReady("JointMovJ")) {
    goal_handle->abort(result);
    return;
  }

  // send JointMovJ command
  try {
    int8_t speed_j = -1;
    int8_t acc_j = -1;
    int8_t cp = -1;
    if (goal->set_speed_j) {
      speed_j = plugin_utils::clampWithWarning(
        goal->speed_j, plugin_utils::SPEED_J_MIN, plugin_utils::SPEED_J_MAX,
        this->node_logging_if_->get_logger(), "speed_j");
    }
    if (goal->set_acc_j) {
      acc_j = plugin_utils::clampWithWarning(
        goal->acc_j, plugin_utils::ACC_J_MIN, plugin_utils::ACC_J_MAX,
        this->node_logging_if_->get_logger(), "acc_j");
    }
    if (goal->set_cp) {
      cp = plugin_utils::clampWithWarning(
        goal->cp, plugin_utils::CP_MIN, plugin_utils::CP_MAX,
        this->node_logging_if_->get_logger(), "cp");
    }
    this->commander_->jointMovJ(
      goal_angles[0], goal_angles[1], goal_angles[2], goal_angles[3], speed_j, acc_j, cp);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      this->node_logging_if_->get_logger(), "%s", e.what());
    return;
  }

  const auto update_angles =
    [&](std::array<double, 4> & angles) -> void
    {
      this->mg400_interface_->realtime_tcp_interface->getCurrentJointStates(angles);
    };


  using RobotMode = mg400_msgs::msg::RobotMode;
  using ErrorID = mg400_msgs::msg::ErrorID;
  using namespace std::chrono_literals;   // NOLINT
  // TODO(anyone): Should calculate timeout with expectation goal time
  const auto timeout = rclcpp::Duration(10s);
  const auto start = this->node_clock_if_->get_clock()->now();
  update_angles(feedback->current_angles);

  bool running_observed = false;
  while (true) {
    if (this->mg400_interface_->realtime_tcp_interface->isRobotMode(RobotMode::RUNNING)) {
      running_observed = true;
      break;
    }

    if (this->node_clock_if_->get_clock()->now() - start > rclcpp::Duration(300ms)) {
      if (JointGoalError(feedback->current_angles, goal_angles).withinTolerance()) {
        RCLCPP_INFO(
          this->node_logging_if_->get_logger(),
          "Arm is already at the goal.");
        break;
      }

      RCLCPP_ERROR(
        this->node_logging_if_->get_logger(),
        "execution timeout: Robot mode did not become RUNNING.");
      result->error_id.ros_node.ids.push_back(ErrorID::TIMEOUT_WAITING_FOR_RUNNING);
      try {
        const std::array<std::vector<int>,
          6> error_id = this->mg400_interface_->dashboard_commander->getErrorId();
        this->mg400_interface_->dashboard_commander->convertToErrorIdMsg(
          error_id,
          result->error_id);
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->node_logging_if_->get_logger(), "Failed to get Error ID: %s", e.what());
      }
      goal_handle->abort(result);
      return;
    }

    if (this->mg400_interface_->realtime_tcp_interface->isRobotMode(RobotMode::ERROR)) {
      RCLCPP_ERROR(
        this->node_logging_if_->get_logger(), "Robot Mode Error while checking becoming RUNNING");
      try {
        const std::array<std::vector<int>, 6> error_id =
          this->mg400_interface_->dashboard_commander->getErrorId();
        this->mg400_interface_->dashboard_commander->convertToErrorIdMsg(
          error_id, result->error_id);
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->node_logging_if_->get_logger(), "Failed to get Error ID: %s", e.what());
      }
      goal_handle->abort(result);
      return;
    }

    control_freq.sleep();
  }

  while (true) {
    const JointGoalError goal_error(feedback->current_angles, goal_angles);
    const auto mode = this->getCompletionMode();
    running_observed = running_observed || mode == RobotMode::RUNNING;
    if (goal_error.withinTolerance() && mode == RobotMode::ENABLE) {
      break;
    }

    if (!this->mg400_interface_->ok()) {
      RCLCPP_ERROR(this->node_logging_if_->get_logger(), "MG400 Connection Error");
      try {
        const std::array<std::vector<int>, 6> error_id =
          this->mg400_interface_->dashboard_commander->getErrorId();
        this->mg400_interface_->dashboard_commander->convertToErrorIdMsg(
          error_id, result->error_id);
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->node_logging_if_->get_logger(), "Failed to get Error ID: %s", e.what());
      }
      goal_handle->abort(result);
      return;
    }

    if (this->mg400_interface_->realtime_tcp_interface->isRobotMode(RobotMode::ERROR)) {
      RCLCPP_ERROR(
        this->node_logging_if_->get_logger(), "Robot Mode Error while checking goal");
      try {
        const std::array<std::vector<int>, 6> error_id =
          this->mg400_interface_->dashboard_commander->getErrorId();
        this->mg400_interface_->dashboard_commander->convertToErrorIdMsg(
          error_id, result->error_id);
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->node_logging_if_->get_logger(), "Failed to get Error ID: %s", e.what());
      }
      goal_handle->abort(result);
      return;
    }

    if (this->node_clock_if_->get_clock()->now() - start > timeout) {
      if (running_observed) {
        result->error_id.ros_node.ids.push_back(ErrorID::TIMEOUT_COMPLETION_AFTER_RUNNING);
      }
      goal_error.logTimeout(
        this->node_logging_if_->get_logger(), "JointMovJ", feedback->current_angles);
      this->logCompletionMode(mode);
      try {
        const std::array<std::vector<int>, 6> error_id =
          this->mg400_interface_->dashboard_commander->getErrorId();
        this->mg400_interface_->dashboard_commander->convertToErrorIdMsg(
          error_id, result->error_id);
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->node_logging_if_->get_logger(), "Failed to get Error ID: %s", e.what());
      }
      goal_handle->abort(result);
      return;
    }

    update_angles(feedback->current_angles);
    goal_handle->publish_feedback(feedback);
    control_freq.sleep();
  }

  RCLCPP_INFO(this->node_logging_if_->get_logger(), "Execution succeeded");
  result->result = true;
  goal_handle->succeed(result);
}
}  // namespace mg400_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  mg400_plugin::JointMovJ,
  mg400_plugin_base::MotionApiPluginBase)
