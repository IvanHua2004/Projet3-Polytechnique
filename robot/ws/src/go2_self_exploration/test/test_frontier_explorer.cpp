#include <gtest/gtest.h>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include "go2_self_exploration/frontier_explorer.hpp"

TEST(FrontierExplorerTest, DetectsFrontierCell)
{
    nav_msgs::msg::OccupancyGrid map;

    map.info.width = 5;
    map.info.height = 5;

    map.data =
    {
        -1, -1, -1, -1, -1,
        -1,  0,  0,  0, -1,
        -1,  0,  0,  0, -1,
        -1,  0,  0,  0, -1,
        -1, -1, -1, -1, -1
    };

    go2_self_exploration::FrontierExplorer explorer;

    EXPECT_TRUE(explorer.isFrontierCell(map, 1, 1));
}