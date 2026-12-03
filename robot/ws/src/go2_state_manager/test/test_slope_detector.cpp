// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>

#include "go2_state_manager/slope_detector.hpp"

namespace
{
using go2_state_manager::PlanarVector;
using go2_state_manager::Slope;
using go2_state_manager::SlopeDetector;

constexpr double DEG = M_PI / 180.0;
constexpr double PERIOD = 0.01;
constexpr double RAMP_DEG = 7.0;
constexpr double WALK = 0.2;

class SlopeDetectorTest : public ::testing::Test
{
protected:
  Slope walk(double nose_up_deg, double left_up_deg, double vx, double vy, double seconds)
  {
    const PlanarVector up{std::sin(nose_up_deg * DEG), std::sin(left_up_deg * DEG)};
    for (double t = 0.0; t < seconds; t += PERIOD) {
      now += PERIOD;
      detector.update(up, {vx, vy}, now);
    }
    return detector.slope();
  }

  Slope forward(double nose_up_deg, double seconds = 3.0)
  {
    return walk(nose_up_deg, 0.0, WALK, 0.0, seconds);
  }

  SlopeDetector detector{{4.0 * DEG, 2.0 * DEG, 0.5, 0.05}};
  double now{0.0};
};
}  // namespace

TEST(UpInBody, NoseUpPointsForwardAndRollLeftUpPointsLeft)
{
  geometry_msgs::msg::Quaternion nose_up;
  nose_up.w = std::cos(-RAMP_DEG * DEG / 2.0);
  nose_up.y = std::sin(-RAMP_DEG * DEG / 2.0);
  EXPECT_NEAR(go2_state_manager::up_in_body(nose_up).x, std::sin(RAMP_DEG * DEG), 1e-9);

  geometry_msgs::msg::Quaternion rolled;
  rolled.w = std::cos(RAMP_DEG * DEG / 2.0);
  rolled.x = std::sin(RAMP_DEG * DEG / 2.0);
  EXPECT_NEAR(go2_state_manager::up_in_body(rolled).y, std::sin(RAMP_DEG * DEG), 1e-9);
}

TEST_F(SlopeDetectorTest, StaysFlatOnTheFloor)
{
  EXPECT_EQ(forward(1.0, 5.0), Slope::FLAT);
}

TEST_F(SlopeDetectorTest, NoseUpWalkingForwardIsUphill)
{
  EXPECT_EQ(forward(RAMP_DEG), Slope::UP);
}

TEST_F(SlopeDetectorTest, NoseDownWalkingForwardIsDownhill)
{
  EXPECT_EQ(forward(-RAMP_DEG), Slope::DOWN);
}

TEST_F(SlopeDetectorTest, WalkingBackwardTurnsTheDirectionAround)
{
  EXPECT_EQ(walk(RAMP_DEG, 0.0, -WALK, 0.0, 3.0), Slope::DOWN);
  EXPECT_EQ(walk(-RAMP_DEG, 0.0, -WALK, 0.0, 6.0), Slope::UP);
}

TEST_F(SlopeDetectorTest, SidestepsUpTheSlope)
{
  EXPECT_EQ(walk(0.0, RAMP_DEG, 0.0, WALK, 3.0), Slope::UP);
}

TEST_F(SlopeDetectorTest, StandingUpTiltedIsNotASlope)
{
  EXPECT_EQ(walk(-RAMP_DEG, 0.0, 0.0, 0.0, 3.0), Slope::FLAT);
}

TEST_F(SlopeDetectorTest, AShortPitchOfTheGaitIsNotASlope)
{
  EXPECT_EQ(forward(8.0, 0.1), Slope::FLAT);
  EXPECT_EQ(forward(0.0, 1.0), Slope::FLAT);
}

TEST_F(SlopeDetectorTest, StoppingOnTheSlopeKeepsTheDirection)
{
  forward(-RAMP_DEG);
  EXPECT_EQ(walk(-RAMP_DEG, 0.0, 0.0, 0.0, 3.0), Slope::DOWN);
}

TEST_F(SlopeDetectorTest, TurningAcrossTheSlopeKeepsTheDirection)
{
  forward(-RAMP_DEG);
  EXPECT_EQ(walk(0.0, RAMP_DEG, 0.06, 0.0, 3.0), Slope::DOWN);
  EXPECT_EQ(walk(RAMP_DEG, 0.0, -WALK, 0.0, 3.0), Slope::DOWN);
}

TEST_F(SlopeDetectorTest, LeavesTheSlopeOnLevelGround)
{
  forward(RAMP_DEG);
  EXPECT_EQ(forward(3.0), Slope::UP);
  EXPECT_EQ(forward(0.5), Slope::FLAT);
}

TEST_F(SlopeDetectorTest, TurningAroundOnTheSlopeSwitchesDirection)
{
  forward(RAMP_DEG);
  EXPECT_EQ(forward(-RAMP_DEG), Slope::DOWN);
}
