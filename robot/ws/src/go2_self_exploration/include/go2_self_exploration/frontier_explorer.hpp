#pragma once

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <optional>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>

#include "robot_utils.h"

using namespace robot_utils;

namespace go2_self_exploration
{
    class FrontierExplorer
    {
        static constexpr int GOAL_SEARCH_RADIUS = 50;
        static constexpr int MIN_FRONTIER_CLUSTER_SIZE = 5;
        static constexpr double MIN_FRONTIER_DISTANCE = 0.5;  // en mètres


        public:
            bool isFrontierCell(const nav_msgs::msg::OccupancyGrid& grid, Point2D point) const;
            std::vector<Point2D> findFrontierCells(const nav_msgs::msg::OccupancyGrid& map) const;
            std::vector<FrontierCluster> clusterFrontiers(const nav_msgs::msg::OccupancyGrid& map,
                                                          const std::vector<Point2D>& frontier_cells) const;
            Point2D cellToWorld(const nav_msgs::msg::OccupancyGrid& map, Point2D cell) const;
            Point2D calculateCentroid(const std::vector<Point2D>& points) const;
            std::optional<Point2D> findValidGoalCell(const nav_msgs::msg::OccupancyGrid& map, const Point2D& centroid) const;
            std::optional<geometry_msgs::msg::PoseStamped> findNextGoal(const nav_msgs::msg::OccupancyGrid& map, const Point2D& robot_position, const std::vector<Point2D>& banned_goals = {}, double ban_radius = 0.3) const;
    
        private:
            double computeUtility(double distance, std::size_t cluster_size) const;
    
    };

}  // namespace go2_self_exploration