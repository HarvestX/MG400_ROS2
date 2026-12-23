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

#include <gtest/gtest.h>

#include <future>

#include "mg400_interface/motion_authority_manager.hpp"

namespace mg400_interface
{

TEST(MotionAuthorityManager, RejectsNoneAndUnknownTypes)
{
  MotionAuthorityManager manager;
  EXPECT_EQ(manager.getMotionType(), MotionType::NONE);
  EXPECT_FALSE(manager.tryAcquire(MotionType::NONE));
  EXPECT_FALSE(manager.tryAcquire(static_cast<MotionType>(255)));
  EXPECT_EQ(manager.getMotionType(), MotionType::NONE);
}

TEST(MotionAuthorityManager, HoldsOneGrantAcrossAllMotionTypes)
{
  MotionAuthorityManager manager;
  const auto types = {MotionType::MOVE, MotionType::JOG, MotionType::SERVO_J};
  for (const auto type : types) {
    const auto authority = manager.tryAcquire(type);
    ASSERT_TRUE(authority);
    EXPECT_EQ(authority->type, type);
    EXPECT_EQ(manager.getMotionType(), type);
    for (const auto other : types) {
      EXPECT_FALSE(manager.tryAcquire(other));
    }
    EXPECT_TRUE(manager.isActive(*authority));
    EXPECT_TRUE(manager.release(*authority));
    EXPECT_FALSE(manager.isActive(*authority));
    EXPECT_FALSE(manager.release(*authority));
    EXPECT_EQ(manager.getMotionType(), MotionType::NONE);
  }
}

TEST(MotionAuthorityManager, IssuesFreshUuidForEachGrantOfTheSameType)
{
  MotionAuthorityManager manager;
  const auto first = manager.tryAcquire(MotionType::MOVE);
  ASSERT_TRUE(first);
  ASSERT_TRUE(manager.release(*first));
  const auto second = manager.tryAcquire(MotionType::MOVE);
  ASSERT_TRUE(second);
  EXPECT_EQ(second->id.uuid[6] & 0xf0, 0x40);  // Version 4
  EXPECT_EQ(second->id.uuid[8] & 0xc0, 0x80);  // RFC 9562 variant
  EXPECT_NE(first->id, second->id);
  EXPECT_FALSE(manager.isActive(*first));
  EXPECT_FALSE(manager.release(*first));
  EXPECT_TRUE(manager.isActive(*second));
}

TEST(MotionAuthorityManager, RequiresBothIdAndTypeToMatch)
{
  MotionAuthorityManager manager;
  MotionAuthorityManager other;
  const auto authority = manager.tryAcquire(MotionType::JOG);
  const auto foreign = other.tryAcquire(MotionType::JOG);
  ASSERT_TRUE(authority);
  ASSERT_TRUE(foreign);
  auto modified = *authority;
  modified.type = MotionType::MOVE;
  for (const auto & invalid : {*foreign, modified}) {
    EXPECT_FALSE(manager.isActive(invalid));
    EXPECT_FALSE(manager.release(invalid));
  }
  EXPECT_TRUE(manager.isActive(*authority));
}

TEST(MotionAuthorityManager, ForceReleaseInvalidatesThePreviousGrant)
{
  MotionAuthorityManager manager;
  const auto previous = manager.tryAcquire(MotionType::SERVO_J);
  ASSERT_TRUE(previous);
  manager.forceRelease();
  EXPECT_EQ(manager.getMotionType(), MotionType::NONE);
  EXPECT_FALSE(manager.isActive(*previous));
  const auto current = manager.tryAcquire(MotionType::SERVO_J);
  ASSERT_TRUE(current);
  EXPECT_FALSE(manager.release(*previous));
  EXPECT_TRUE(manager.isActive(*current));
}

TEST(MotionAuthorityManager, GrantsOnlyOneConcurrentRequest)
{
  MotionAuthorityManager manager;
  std::promise<void> start;
  const auto ready = start.get_future().share();
  const auto acquire = [&manager, ready](MotionType type) {
      ready.wait();
      return manager.tryAcquire(type);
    };
  auto first = std::async(std::launch::async, acquire, MotionType::MOVE);
  auto second = std::async(std::launch::async, acquire, MotionType::JOG);
  start.set_value();
  const auto a = first.get();
  const auto b = second.get();
  ASSERT_NE(a.has_value(), b.has_value());
  EXPECT_TRUE(manager.isActive(a ? *a : *b));
}

}  // namespace mg400_interface
