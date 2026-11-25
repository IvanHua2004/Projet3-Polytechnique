// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "go2_state_manager/identify_gesture.hpp"

using go2_state_manager::IdentifyGesture;
using go2_state_manager::identify_pose;

namespace
{

constexpr IdentifyGesture GESTURE{3.0, 0.25, 1.0};
constexpr double TOLERANCE = 1e-9;
constexpr int SAMPLES = 3000;

double roll_of(const geometry_msgs::msg::Pose & pose)
{
  return 2.0 * std::atan2(pose.orientation.x, pose.orientation.w);
}

double max_abs_roll(const IdentifyGesture & gesture)
{
  double largest = 0.0;
  for (int i = 0; i <= SAMPLES; ++i) {
    const double elapsed = gesture.duration * i / SAMPLES;
    largest = std::max(largest, std::abs(roll_of(identify_pose(gesture, elapsed))));
  }
  return largest;
}

void expect_neutral(const geometry_msgs::msg::Pose & pose)
{
  EXPECT_NEAR(pose.orientation.x, 0.0, TOLERANCE);
  EXPECT_NEAR(pose.orientation.y, 0.0, TOLERANCE);
  EXPECT_NEAR(pose.orientation.z, 0.0, TOLERANCE);
  EXPECT_NEAR(pose.orientation.w, 1.0, TOLERANCE);
}

}  // namespace

TEST(IdentifyGesture, StartsFromTheNeutralPose)
{
  expect_neutral(identify_pose(GESTURE, 0.0));
}

TEST(IdentifyGesture, EndsOnTheNeutralPose)
{
  expect_neutral(identify_pose(GESTURE, GESTURE.duration));
  expect_neutral(identify_pose(GESTURE, GESTURE.duration + 1.0));
}

TEST(IdentifyGesture, RollsVisiblyWithoutExceedingTheAmplitude)
{
  const double largest = max_abs_roll(GESTURE);
  EXPECT_LE(largest, GESTURE.amplitude + TOLERANCE);
  EXPECT_GE(largest, 0.8 * GESTURE.amplitude);
}

TEST(IdentifyGesture, RollsBothWays)
{
  double lowest = 0.0;
  double highest = 0.0;
  for (int i = 0; i <= SAMPLES; ++i) {
    const double roll = roll_of(identify_pose(GESTURE, GESTURE.duration * i / SAMPLES));
    lowest = std::min(lowest, roll);
    highest = std::max(highest, roll);
  }
  EXPECT_LT(lowest, -0.5 * GESTURE.amplitude);
  EXPECT_GT(highest, 0.5 * GESTURE.amplitude);
}

TEST(IdentifyGesture, KeepsTheBodyAtItsNominalHeight)
{
  for (int i = 0; i <= SAMPLES; ++i) {
    const auto pose = identify_pose(GESTURE, GESTURE.duration * i / SAMPLES);
    EXPECT_DOUBLE_EQ(pose.position.x, 0.0);
    EXPECT_DOUBLE_EQ(pose.position.y, 0.0);
    EXPECT_DOUBLE_EQ(pose.position.z, 0.0);
  }
}
