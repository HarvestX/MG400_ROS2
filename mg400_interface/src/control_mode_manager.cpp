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

#include "mg400_interface/control_mode_manager.hpp"

#include <algorithm>

#include <boost/uuid/random_generator.hpp>

namespace mg400_interface
{
ControlModeManager::SessionId ControlModeManager::issue_session_id()
{
  const auto uuid = boost::uuids::random_generator{}();
  SessionId id;
  std::copy(uuid.begin(), uuid.end(), id.uuid.begin());
  return id;
}

ControlMode ControlModeManager::get_mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return session_ ? session_->mode : ControlMode::DEFAULT;
}

std::optional<ControlModeManager::Session> ControlModeManager::try_start_session(ControlMode mode)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (mode != ControlMode::SERVO_J || session_) {
    return std::nullopt;
  }
  session_ = Session{issue_session_id(), mode};
  return session_;
}

bool ControlModeManager::matches_session_locked(const Session & session) const
{
  return session_ && session_->id == session.id && session_->mode == session.mode;
}

bool ControlModeManager::is_session_active(const Session & session) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return matches_session_locked(session);
}

bool ControlModeManager::stop_session(const Session & session)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!matches_session_locked(session)) {
    return false;
  }
  session_.reset();
  return true;
}

void ControlModeManager::force_stop_session()
{
  std::lock_guard<std::mutex> lock(mutex_);
  session_.reset();
}

}  // namespace mg400_interface
