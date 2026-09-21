#pragma once

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <optional>
#include <vector>

#include "robot_utils.h"

using namespace robot_utils;

namespace go2_self_exploration
{
    class FrontierExplorer
    {
        public:
            bool isFrontierCell(const nav_msgs::msg::OccupancyGrid& grid, Point2D point) const;
            std::vector<Point2D> findFrontierCells(const nav_msgs::msg::OccupancyGrid& map) const;
            std::vector<FrontierCluster> clusterFrontiers(const nav_msgs::msg::OccupancyGrid& map,
                                                          const std::vector<Point2D>& frontier_cells) const;
            std::optional<geometry_msgs::msg::PoseStamped> findNextGoal(const nav_msgs::msg::OccupancyGrid& map, Point2D point) const;

        private:
            Point2D cellToWorld(const nav_msgs::msg::OccupancyGrid& map, Point2D cell) const;
            Point2D calculateCentroid(const std::vector<Point2D>& points) const;
        };

}  // namespace go2_self_exploration