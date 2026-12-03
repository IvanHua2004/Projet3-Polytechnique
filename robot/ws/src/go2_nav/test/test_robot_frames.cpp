// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "go2_nav/map_reach.hpp"
#include "go2_nav/robot_frames.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"

namespace
{
constexpr double CLEARANCE = 0.35 + go2_nav::STEP_CLEARANCE_MARGIN;
constexpr double EPSILON = 1e-9;
// The grid's resolution is a float32: what is read off it is that close.
constexpr double GRID_EPSILON = 1e-6;

class RobotFrames : public ::testing::Test
{
protected:
  std::shared_ptr<rclcpp::Clock> clock{std::make_shared<rclcpp::Clock>()};
  tf2_ros::Buffer buffer{clock};

  void place(
    const std::string & frame, double x, double y, const rclcpp::Time & stamp,
    bool is_static = false)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.header.stamp = stamp;
    t.child_frame_id = frame;
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.rotation.w = 1.0;
    buffer.setTransform(t, "test", is_static);
  }

  // 10 m by 4 m in the frame go2_1/map, every cell free, at 0.1 m.
  static nav_msgs::msg::OccupancyGrid own_map()
  {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "go2_1/map";
    grid.info.width = 100;
    grid.info.height = 40;
    grid.info.resolution = 0.1;
    grid.data.assign(static_cast<size_t>(grid.info.width) * grid.info.height, 0);
    return grid;
  }
};

std::vector<std::string> names(const std::vector<go2_nav::NamedPoint> & robots)
{
  std::vector<std::string> found;
  for (const auto & robot : robots) {
    found.push_back(robot.name);
  }
  return found;
}
}  // namespace

TEST(RobotName, IsTheFramesNamespace)
{
  EXPECT_EQ(go2_nav::robot_name("go2_1/base_footprint"), "go2_1");
  EXPECT_EQ(go2_nav::robot_name("base_footprint"), "");
}

TEST(YawOf, ReadsTheRotationAboutZ)
{
  geometry_msgs::msg::Quaternion quarter_turn;
  quarter_turn.z = std::sin(M_PI / 4);
  quarter_turn.w = std::cos(M_PI / 4);
  EXPECT_NEAR(go2_nav::yaw_of(quarter_turn), M_PI / 2, EPSILON);
}

TEST_F(RobotFrames, TheOthersAreFoundNotThisOne)
{
  const rclcpp::Time now = clock->now();
  place("go2_1/base_footprint", 1.0, 2.0, now);
  place("go2_2/base_footprint", 3.0, 4.0, now);
  place("go2_2/odom", 9.0, 9.0, now);

  const auto robots = go2_nav::other_robots(buffer, "map", "go2_1", "base_footprint", now);

  ASSERT_EQ(names(robots), std::vector<std::string>{"go2_2"});
  EXPECT_NEAR(robots[0].point.x, 3.0, EPSILON);
  EXPECT_NEAR(robots[0].point.y, 4.0, EPSILON);
}

TEST_F(RobotFrames, ARobotThatStoppedPublishingIsLeftOutOnlyWhenAgesCount)
{
  const rclcpp::Time now = clock->now();
  place("go2_2/base_footprint", 3.0, 4.0, now);
  place(
    "go2_3/base_footprint", 5.0, 6.0,
    now - rclcpp::Duration::from_seconds(2.0 * go2_nav::OTHER_ROBOT_MAX_AGE_SEC));

  EXPECT_EQ(
    names(go2_nav::other_robots(buffer, "map", "go2_1", "base_footprint", now)),
    std::vector<std::string>{"go2_2"});
  EXPECT_EQ(
    names(go2_nav::other_robots(buffer, "map", "go2_1", "base_footprint")),
    (std::vector<std::string>{"go2_2", "go2_3"}));
}

TEST_F(RobotFrames, AStaticFrameIsFound)
{
  place("go2_2/map", 2.5, 0.0, rclcpp::Time(0, 0, clock->get_clock_type()), true);

  const auto robots = go2_nav::other_robots(buffer, "map", "go2_1", "map");

  ASSERT_EQ(names(robots), std::vector<std::string>{"go2_2"});
  EXPECT_NEAR(robots[0].point.x, 2.5, EPSILON);
}

TEST_F(RobotFrames, AGoalOffTheOwnMapIsStepped)
{
  place("go2_1/map", 10.0, 0.0, rclcpp::Time(0, 0, clock->get_clock_type()), true);
  const nav_msgs::msg::OccupancyGrid grid = own_map();

  const go2_nav::ZonePoint on =
    go2_nav::step_on_own_map(buffer, "map", &grid, {14.0, 2.0}, CLEARANCE);
  const go2_nav::ZonePoint off =
    go2_nav::step_on_own_map(buffer, "map", &grid, {40.0, 2.0}, CLEARANCE);

  EXPECT_NEAR(on.x, 14.0, GRID_EPSILON);
  EXPECT_NEAR(off.x, 19.95, GRID_EPSILON);
  EXPECT_NEAR(off.y, 2.0, 0.1);
}

TEST_F(RobotFrames, TheGoalStaysWithoutAMapOrItsTransform)
{
  const nav_msgs::msg::OccupancyGrid grid = own_map();

  const go2_nav::ZonePoint no_map =
    go2_nav::step_on_own_map(buffer, "map", nullptr, {40.0, 2.0}, CLEARANCE);
  const go2_nav::ZonePoint no_transform =
    go2_nav::step_on_own_map(buffer, "map", &grid, {40.0, 2.0}, CLEARANCE);

  EXPECT_NEAR(no_map.x, 40.0, EPSILON);
  EXPECT_NEAR(no_transform.x, 40.0, EPSILON);
}
