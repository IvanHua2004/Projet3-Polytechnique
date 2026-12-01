// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "geometry_msgs/msg/quaternion.hpp"
#include "go2_state_manager/fall_detector.hpp"

namespace
{
constexpr int64_t MS = 1000000;

geometry_msgs::msg::Quaternion rolled(double roll)
{
  geometry_msgs::msg::Quaternion orientation;
  orientation.x = std::sin(roll / 2.0);
  orientation.w = std::cos(roll / 2.0);
  return orientation;
}
}  // namespace

TEST(FallDetectorTest, AnUprightRobotHasNotFallen)
{
  go2_state_manager::FallDetector detector;
  EXPECT_FALSE(detector.update(rolled(0.0), 0));
  EXPECT_FALSE(detector.update(rolled(0.0), 2000 * MS));
  EXPECT_FALSE(detector.reported());
}

TEST(FallDetectorTest, AShortTiltIsAStumble)
{
  go2_state_manager::FallDetector detector;
  EXPECT_FALSE(detector.update(rolled(1.5), 0));
  EXPECT_FALSE(detector.update(rolled(1.5), 400 * MS));
}

TEST(FallDetectorTest, StandingUpStartsTheCountAgain)
{
  go2_state_manager::FallDetector detector;
  EXPECT_FALSE(detector.update(rolled(1.5), 0));
  EXPECT_FALSE(detector.update(rolled(1.5), 400 * MS));
  EXPECT_FALSE(detector.update(rolled(0.0), 450 * MS));
  EXPECT_FALSE(detector.update(rolled(1.5), 500 * MS));
  EXPECT_FALSE(detector.update(rolled(1.5), 900 * MS));
}

TEST(FallDetectorTest, ALongTiltIsReportedOnce)
{
  go2_state_manager::FallDetector detector;
  EXPECT_FALSE(detector.update(rolled(1.5), 0));
  const auto fall = detector.update(rolled(1.5), 500 * MS);
  ASSERT_TRUE(fall);
  EXPECT_NEAR(fall->roll, 1.5, 1e-6);
  EXPECT_TRUE(detector.reported());
  EXPECT_FALSE(detector.update(rolled(1.5), 1500 * MS));
}
