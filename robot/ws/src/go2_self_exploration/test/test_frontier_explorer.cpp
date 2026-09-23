#include <gtest/gtest.h>
#include <algorithm>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include "../include/go2_self_exploration/robot_utils.h"
#include "go2_self_exploration/frontier_explorer.hpp"


using namespace go2_self_exploration;
using namespace robot_utils;

nav_msgs::msg::OccupancyGrid createTestMap()
{
    nav_msgs::msg::OccupancyGrid map;

    map.info.width = 5;
    map.info.height = 4;
    map.info.resolution = 0.05;

    map.info.origin.position.x = 0.0;
    map.info.origin.position.y = 0.0;

    map.data = {
        0,   0,   0,  -1,  -1,
        0,   0,   0,  -1,  -1,
        0,   0,   0,   0,  -1,
      100,   0,   0,   0,  -1
   };

    return map;
}

TEST(FrontierExplorerTest, DetectsFrontierCell)
{
    FrontierExplorer explorer;
    const auto map = createTestMap();
    EXPECT_TRUE( explorer.isFrontierCell(map, Point2D{.x = 2, .y = 3}));
}

TEST(FrontierExplorerTest, DetectsNonFrontierCell)
{
    FrontierExplorer explorer;
    const auto map = createTestMap();

    EXPECT_FALSE(explorer.isFrontierCell(map, Point2D {.x = 1, .y = 1}));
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
}