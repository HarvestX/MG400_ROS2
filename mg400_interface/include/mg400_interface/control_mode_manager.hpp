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

#ifndef MG400_INTERFACE__CONTROL_MODE_MANAGER_HPP_
#define MG400_INTERFACE__CONTROL_MODE_MANAGER_HPP_

#include <cstdint>
#include <mutex>
#include <optional>

#include <mg400_msgs/msg/control_mode.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>

namespace mg400_interface
{

enum class ControlMode : uint8_t
{
  DEFAULT = mg400_msgs::msg::ControlMode::DEFAULT,
  SERVO_J = mg400_msgs::msg::ControlMode::SERVO_J,
};

class ControlModeManager
{
public:
  using SessionId = unique_identifier_msgs::msg::UUID;

  struct Session
  {
    SessionId id;
    ControlMode mode;
  };

  ControlMode get_mode() const;
  std::optional<Session> try_start_session(ControlMode mode);
  bool is_session_active(const Session & session) const;
  bool stop_session(const Session & session);
  void force_stop_session();

private:
  static SessionId issue_session_id();
  bool matches_session_locked(const Session & session) const;

  mutable std::mutex mutex_;
  std::optional<Session> session_;
};

}  // namespace mg400_interface

#endif  // MG400_INTERFACE__CONTROL_MODE_MANAGER_HPP_
