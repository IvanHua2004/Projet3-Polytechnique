// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "go2_msgs/msg/robot_state.hpp"
#include "go2_state_manager/status_line.hpp"

namespace
{
using go2_msgs::msg::RobotState;
using go2_state_manager::Slope;
using go2_state_manager::StatusSnapshot;
using go2_state_manager::status_line;

constexpr double BATTERY = 87.34;
constexpr double THRESHOLD = 30.0;
constexpr double X = 1.234;
constexpr double Y = -0.456;
constexpr double TRAVELLED = 12.345;
constexpr double HOME = 4.2;
constexpr std::size_t WAYPOINT = 2;
constexpr std::size_t WAYPOINT_COUNT = 4;
constexpr double TOLERANCE = 1e-9;

StatusSnapshot exploring()
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = X;
  pose.position.y = Y;
  pose.orientation.w = 1.0;
  return StatusSnapshot{
    "go2_1", RobotState::EXPLORING, BATTERY, THRESHOLD, pose, TRAVELLED, HOME, Slope::UP,
    std::nullopt, false, ""};
}

TEST(StatusLine, TellsEveryFieldOnOneLine)
{
  EXPECT_EQ(
    status_line(exploring()),
    "[go2_1] EXPLORING | battery 87.3 % (returns at 30.0 %) | odom x=1.23 y=-0.46 yaw=0.00 rad"
    " | travelled 12.35 m | home 4.20 m | slope UP | ground station OK");
}

TEST(StatusLine, TellsWhatIsMissingAndWhatWentWrong)
{
  auto status = exploring();
  status.state = RobotState::ERROR;
  status.pose.reset();
  status.distance_to_home.reset();
  status.trajectory = go2_state_manager::TrajectoryProgress{WAYPOINT, WAYPOINT_COUNT};
  status.ground_station_lost = true;
  status.reason = "fall";

  const std::string line = status_line(status);
  EXPECT_NE(line.find("[go2_1] ERROR |"), std::string::npos);
  EXPECT_NE(line.find("| no odometry |"), std::string::npos);
  EXPECT_NE(line.find("| home unknown |"), std::string::npos);
  EXPECT_NE(line.find("| waypoint 2/4 |"), std::string::npos);
  EXPECT_NE(line.find("| ground station LOST | reason: fall"), std::string::npos);
}

TEST(StatusLine, NamesEveryState)
{
  EXPECT_STREQ(go2_state_manager::state_name(RobotState::NOT_READY), "NOT_READY");
  EXPECT_STREQ(go2_state_manager::state_name(RobotState::NAVIGATING), "NAVIGATING");
  EXPECT_STREQ(go2_state_manager::state_name(UINT8_MAX), "UNKNOWN");
}

TEST(StatusLine, ReadsTheYawOfAQuarterTurn)
{
  geometry_msgs::msg::Quaternion orientation;
  orientation.z = std::sin(M_PI / 4.0);
  orientation.w = std::cos(M_PI / 4.0);
  EXPECT_NEAR(go2_state_manager::yaw_of(orientation), M_PI / 2.0, TOLERANCE);
}

}  // namespace
