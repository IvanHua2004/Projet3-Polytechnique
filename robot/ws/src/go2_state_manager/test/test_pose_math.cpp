// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>

#include "go2_state_manager/pose_math.hpp"

using go2_state_manager::GOAL_ID_SIZE;
using go2_state_manager::goal_key;
using go2_state_manager::is_unset;
using go2_state_manager::MAX_TILT_RAD;
using go2_state_manager::planar_distance;
using go2_state_manager::tilted_beyond;

namespace
{

geometry_msgs::msg::Quaternion roll_of(double angle)
{
  geometry_msgs::msg::Quaternion orientation;
  orientation.x = std::sin(angle / 2.0);
  orientation.w = std::cos(angle / 2.0);
  return orientation;
}

geometry_msgs::msg::Quaternion pitch_of(double angle)
{
  geometry_msgs::msg::Quaternion orientation;
  orientation.y = std::sin(angle / 2.0);
  orientation.w = std::cos(angle / 2.0);
  return orientation;
}

}  // namespace

TEST(PlanarDistance, IsTheEuclideanDistanceInTheGroundPlane)
{
  EXPECT_DOUBLE_EQ(planar_distance(1.0, 1.0, 4.0, 5.0), 5.0);
  EXPECT_DOUBLE_EQ(planar_distance(2.0, -3.0, 2.0, -3.0), 0.0);
}

TEST(TiltedBeyond, IgnoresALevelOrYawedBody)
{
  geometry_msgs::msg::Quaternion level;
  level.w = 1.0;
  geometry_msgs::msg::Quaternion yawed;
  yawed.z = std::sin(1.5);
  yawed.w = std::cos(1.5);

  EXPECT_FALSE(tilted_beyond(level, MAX_TILT_RAD));
  EXPECT_FALSE(tilted_beyond(yawed, MAX_TILT_RAD));
}

TEST(TiltedBeyond, DetectsARollOrPitchPastTheLimit)
{
  EXPECT_FALSE(tilted_beyond(roll_of(MAX_TILT_RAD - 0.1), MAX_TILT_RAD));
  EXPECT_TRUE(tilted_beyond(roll_of(MAX_TILT_RAD + 0.1), MAX_TILT_RAD));
  EXPECT_FALSE(tilted_beyond(pitch_of(-(MAX_TILT_RAD - 0.1)), MAX_TILT_RAD));
  EXPECT_TRUE(tilted_beyond(pitch_of(-(MAX_TILT_RAD + 0.1)), MAX_TILT_RAD));
}

TEST(IsUnset, IsTrueOnlyForTheAllZeroQuaternion)
{
  geometry_msgs::msg::Quaternion zero;
  zero.w = 0.0;
  EXPECT_TRUE(is_unset(zero));
  EXPECT_FALSE(is_unset(roll_of(0.0)));
}

TEST(GoalKey, KeepsEveryByteOfTheUuid)
{
  std::array<uint8_t, GOAL_ID_SIZE> uuid{};
  uuid[0] = 1;
  uuid[GOAL_ID_SIZE - 1] = 255;
  std::array<uint8_t, GOAL_ID_SIZE> other = uuid;
  other[7] = 9;

  EXPECT_EQ(goal_key(uuid).size(), GOAL_ID_SIZE);
  EXPECT_EQ(goal_key(uuid), goal_key(uuid));
  EXPECT_NE(goal_key(uuid), goal_key(other));
}
