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
ControlMode ControlModeManager::getControlMode() const
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  return this->session_ ? this->session_->mode : ControlMode::DEFAULT;
}

std::optional<ControlModeManager::Session> ControlModeManager::tryStartSession(ControlMode mode)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  if (mode != ControlMode::SERVO_J || this->session_) {
    return std::nullopt;
  }
  this->session_ = Session{this->issueSessionId(), mode};
  return this->session_;
}

bool ControlModeManager::isSessionActive(const Session & session) const
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  return this->matchesSessionLocked(session);
}

bool ControlModeManager::stopSession(const Session & session)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  if (!this->matchesSessionLocked(session)) {
    return false;
  }
  this->session_.reset();
  return true;
}

void ControlModeManager::forceStopSession()
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->session_.reset();
}

ControlModeManager::SessionId ControlModeManager::issueSessionId()
{
  const auto uuid = boost::uuids::random_generator{}();
  SessionId id;
  std::copy(uuid.begin(), uuid.end(), id.uuid.begin());
  return id;
}

bool ControlModeManager::matchesSessionLocked(const Session & session) const
{
  return this->session_ && this->session_->id == session.id &&
         this->session_->mode == session.mode;
}
}  // namespace mg400_interface
