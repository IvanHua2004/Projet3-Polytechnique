// Copyright 2026 INF3995-102
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include "go2_self_exploration/robot_utils.hpp"

namespace go2_self_exploration
{
class FrontierExplorer
{
  static constexpr int GOAL_SEARCH_RADIUS = 10;
  static constexpr int MIN_FRONTIER_CLUSTER_SIZE = 3;
  static constexpr double MIN_FRONTIER_DISTANCE = 0.5;  // in meters
  static constexpr double NODE_BAN_RADIUS = 0.3;         // in meters
  static constexpr double K_EPSILON = 0.1;              // avoids division by zero

public:
  static constexpr double OTHER_ROBOT_GOAL_RADIUS = 2.0;

  bool isFrontierCell(
    const nav_msgs::msg::OccupancyGrid & grid,
    robot_utils::Point2D point) const;
  std::vector<robot_utils::Point2D> findFrontierCells(
    const nav_msgs::msg::OccupancyGrid & map) const;
  std::vector<robot_utils::FrontierCluster> clusterFrontiers(
    const nav_msgs::msg::OccupancyGrid & map,
    const std::vector<robot_utils::Point2D> & frontier_cells) const;
  robot_utils::Point2D cellToWorld(
    const nav_msgs::msg::OccupancyGrid & map,
    robot_utils::Point2D cell) const;
  robot_utils::Point2D calculateCentroid(
    const std::vector<robot_utils::Point2D> & points) const;
  std::optional<robot_utils::Point2D> findValidGoalCell(
    const nav_msgs::msg::OccupancyGrid & map,
    const robot_utils::Point2D & centroid) const;
  std::optional<geometry_msgs::msg::PoseStamped> findNextGoal(
    const nav_msgs::msg::OccupancyGrid & map,
    const robot_utils::Point2D & robot_position,
    const std::vector<robot_utils::Point2D> & banned_goals = {},
    const std::vector<robot_utils::Point2D> & other_robot_goals = {}) const;
  static bool isNearAny(
    const robot_utils::Point2D & point,
    const std::vector<robot_utils::Point2D> & centers,
    double radius);

private:
  double computeUtility(double distance, std::size_t cluster_size) const;
};

}  // namespace go2_self_exploration
