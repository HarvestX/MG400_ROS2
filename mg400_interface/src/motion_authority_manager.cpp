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

#include "mg400_interface/motion_authority_manager.hpp"

#include <algorithm>

#include <boost/uuid/random_generator.hpp>

namespace mg400_interface
{

MotionType MotionAuthorityManager::getMotionType() const
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  return this->active_ ? this->active_->type : MotionType::NONE;
}

std::optional<MotionAuthority> MotionAuthorityManager::tryAcquire(MotionType type)
{
  if (type != MotionType::MOVE && type != MotionType::JOG && type != MotionType::SERVO_J) {
    return std::nullopt;
  }

  std::lock_guard<std::mutex> lock(this->mutex_);
  if (this->active_) {
    return std::nullopt;
  }

  const auto uuid = boost::uuids::random_generator{}();
  unique_identifier_msgs::msg::UUID id;
  std::copy(uuid.begin(), uuid.end(), id.uuid.begin());
  this->active_ = MotionAuthority{id, type};
  return this->active_;
}

bool MotionAuthorityManager::isActive(const MotionAuthority & authority) const
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  return this->matchesLocked(authority);
}

bool MotionAuthorityManager::release(const MotionAuthority & authority)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  if (!this->matchesLocked(authority)) {
    return false;
  }
  this->active_.reset();
  return true;
}

void MotionAuthorityManager::forceRelease()
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->active_.reset();
}

bool MotionAuthorityManager::matchesLocked(const MotionAuthority & authority) const
{
  return this->active_ && this->active_->id == authority.id &&
         this->active_->type == authority.type;
}

}  // namespace mg400_interface
