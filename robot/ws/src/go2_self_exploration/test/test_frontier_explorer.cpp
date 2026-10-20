// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include "go2_self_exploration/frontier_explorer.hpp"
#include "go2_self_exploration/robot_utils.hpp"

using go2_self_exploration::FrontierExplorer;
using robot_utils::CaseStatus;
using robot_utils::Point2D;

nav_msgs::msg::OccupancyGrid createTestMap()
{
  nav_msgs::msg::OccupancyGrid map;

  map.info.width = 5;
  map.info.height = 4;
  map.info.resolution = 0.05;

  map.info.origin.position.x = 0.0;
  map.info.origin.position.y = 0.0;

  map.data = {
    0, 0, 0, -1, -1,
    0, 0, 0, -1, -1,
    0, 0, 0, 0, -1,
    100, 0, 0, 0, -1
  };

  return map;
}

TEST(FrontierExplorerTest, DetectsFrontierCell)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();
  EXPECT_TRUE(explorer.isFrontierCell(map, Point2D{.x = 3, .y = 2}));
}

TEST(FrontierExplorerTest, DetectsNonFrontierCell)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  EXPECT_FALSE(explorer.isFrontierCell(map, Point2D{.x = 1, .y = 1}));
}

TEST(FrontierExplorerTest, RejectsCellsOutsideMap)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  EXPECT_FALSE(explorer.isFrontierCell(map, Point2D{.x = -1.0, .y = 0.0}));
  EXPECT_FALSE(explorer.isFrontierCell(map, Point2D{.x = 5.0, .y = 0.0}));
  EXPECT_FALSE(explorer.isFrontierCell(map, Point2D{.x = 0.0, .y = 4.0}));
}

TEST(FrontierExplorerTest, FindsFrontierCells)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();
  const auto frontier_cells = explorer.findFrontierCells(map);

  EXPECT_FALSE(frontier_cells.empty());
}

TEST(FrontierExplorerTest, CalculatesCentroid)
{
  FrontierExplorer explorer;
  const std::vector<Point2D> points = {
    {0.0, 0.0},
    {2.0, 0.0},
    {0.0, 2.0},
    {2.0, 2.0}
  };

  const Point2D centroid = explorer.calculateCentroid(points);
  EXPECT_DOUBLE_EQ(centroid.x, 1.0);
  EXPECT_DOUBLE_EQ(centroid.y, 1.0);
}

TEST(FrontierExplorerTest, CalculatesEmptyCentroidAtOrigin)
{
  FrontierExplorer explorer;

  const Point2D centroid = explorer.calculateCentroid({});

  EXPECT_DOUBLE_EQ(centroid.x, 0.0);
  EXPECT_DOUBLE_EQ(centroid.y, 0.0);
}

TEST(FrontierExplorerTest, ConvertsGridCellToWorldCoordinates)
{
  FrontierExplorer explorer;
  auto map = createTestMap();
  map.info.origin.position.x = -1.0;
  map.info.origin.position.y = 2.0;

  const Point2D world = explorer.cellToWorld(map, Point2D{.x = 2.0, .y = 3.0});

  EXPECT_NEAR(world.x, -0.875, 1e-8);
  EXPECT_NEAR(world.y, 2.175, 1e-8);
}

TEST(FrontierExplorerTest, FindsNearestValidGoalCell)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  const auto goal_cell = explorer.findValidGoalCell(map, Point2D{.x = 2.0, .y = 2.0});

  ASSERT_TRUE(goal_cell.has_value());
  EXPECT_EQ(goal_cell->x, 2.0);
  EXPECT_EQ(goal_cell->y, 2.0);
}

TEST(FrontierExplorerTest, ReturnsNoGoalWhenMapHasNoFrontier)
{
  FrontierExplorer explorer;
  auto map = createTestMap();
  std::fill(map.data.begin(), map.data.end(), static_cast<int>(CaseStatus::Free));

  const auto goal = explorer.findNextGoal(map, Point2D{.x = 1.0, .y = 1.0});

  EXPECT_FALSE(goal.has_value());
}

TEST(FrontierExplorerTest, GroupsFrontiersIntoClusters)
{
  FrontierExplorer explorer;

  const auto map = createTestMap();
  const auto frontier_cells = explorer.findFrontierCells(map);
  const auto clusters = explorer.clusterFrontiers(map, frontier_cells);

  EXPECT_FALSE(clusters.empty());
}

TEST(FrontierExplorerTest, FindsNextGoal)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();
  const Point2D robot_position{.x = 1.0, .y = 1.0};

  const auto goal = explorer.findNextGoal(map, robot_position);
  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->header.frame_id, map.header.frame_id);
  EXPECT_NE(goal->pose.position.x, robot_position.x);
  EXPECT_NE(goal->pose.position.y, robot_position.y);

  const double expected_yaw = std::atan2(
    goal->pose.position.y - robot_position.y,
    goal->pose.position.x - robot_position.x);
  EXPECT_DOUBLE_EQ(goal->pose.orientation.z, std::sin(expected_yaw / 2.0));
  EXPECT_DOUBLE_EQ(goal->pose.orientation.w, std::cos(expected_yaw / 2.0));
}

TEST(FrontierExplorerTest, BannedGoalsAreExcluded)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();
  const auto frontier_cells = explorer.findFrontierCells(map);
  std::vector<Point2D> banned_goals;
  banned_goals.reserve(frontier_cells.size());

  for (const auto & frontier_cell : frontier_cells) {
    banned_goals.push_back(explorer.cellToWorld(map, frontier_cell));
  }

  const auto goal = explorer.findNextGoal(
    map, Point2D{.x = 1.0, .y = 1.0}, banned_goals);

  EXPECT_FALSE(goal.has_value());
}

TEST(FrontierExplorerTest, FrontiersNearAnotherRobotGoalAreExcluded)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  const auto goal = explorer.findNextGoal(
    map, Point2D{.x = 1.0, .y = 1.0}, {}, {Point2D{.x = 0.1, .y = 0.1}});

  EXPECT_FALSE(goal.has_value());
}

TEST(FrontierExplorerTest, AnotherRobotGoalFarAwayIsIgnored)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  const auto goal = explorer.findNextGoal(
    map, Point2D{.x = 1.0, .y = 1.0}, {}, {Point2D{.x = 10.0, .y = 10.0}});

  EXPECT_TRUE(goal.has_value());
}

TEST(FrontierExplorerTest, DetectsPointNearACenter)
{
  const std::vector<Point2D> centers = {{0.0, 0.0}, {5.0, 5.0}};

  EXPECT_TRUE(FrontierExplorer::isNearAny(Point2D{.x = 4.0, .y = 5.0}, centers, 2.0));
  EXPECT_FALSE(FrontierExplorer::isNearAny(Point2D{.x = 2.5, .y = 2.5}, centers, 2.0));
  EXPECT_FALSE(FrontierExplorer::isNearAny(Point2D{.x = 0.0, .y = 0.0}, {}, 2.0));
}
