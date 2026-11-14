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
  // A frontier this close to a drop's edge, on its far side, is on the floor
  // below: seen from above, reachable only by falling. In meters.
  static constexpr double DROP_REACH = 8.0;

  static constexpr double K_EPSILON = 0.1;              // avoids division by zero
  // Nav2's robot_radius: its planner never puts the robot's centre nearer an
  // obstacle, so a goal there fails or is cut short.
  static constexpr double ROBOT_RADIUS = 0.35;          // in meters
  // How far from a frontier its goal may be.
  static constexpr double GOAL_REACH_RADIUS = 1.0;      // in meters

public:
  static constexpr double OTHER_ROBOT_GOAL_RADIUS = 2.0;
  // A frontier whose goal lies this near one already reached was not cleared
  // by standing there, and will not be by standing there again. In meters.
  static constexpr double VISITED_GOAL_RADIUS = 1.0;

  // The edge of a drop the robot was stopped at, and the unit vector from the
  // robot over it.
  struct Drop
  {
    robot_utils::Point2D edge;
    robot_utils::Point2D over;
    // Whether a robot sent back to it was stopped there again.
    bool confirmed{false};
  };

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
  // Cells the robot can stand on and reach from robot_position through known
  // free space, keeping ROBOT_RADIUS from every obstacle, row by row. Empty
  // when the robot is off the map or has no such cell around it.
  std::vector<bool> reachableCells(
    const nav_msgs::msg::OccupancyGrid & map,
    const robot_utils::Point2D & robot_position) const;
  // Free cells joined to a reachable one through free cells, side by side: a
  // wall's line stops it, diagonal steps included. Frontiers elsewhere were
  // seen through a wall.
  std::vector<bool> openCells(
    const nav_msgs::msg::OccupancyGrid & map,
    const std::vector<bool> & reachable) const;
  // The reachable cell nearest centroid, within GOAL_REACH_RADIUS.
  std::optional<robot_utils::Point2D> findReachableGoalCell(
    const nav_msgs::msg::OccupancyGrid & map,
    const std::vector<bool> & reachable,
    const robot_utils::Point2D & centroid) const;
  // The most useful frontier the robot can reach, aimed at a cell it can stand
  // on. A frontier outside the walls, or one only a wall's thickness away,
  // never gets a goal Nav2 would fail.
  std::optional<geometry_msgs::msg::PoseStamped> findNextGoal(
    const nav_msgs::msg::OccupancyGrid & map,
    const robot_utils::Point2D & robot_position,
    const std::vector<robot_utils::Point2D> & banned_goals = {},
    const std::vector<robot_utils::Point2D> & other_robot_goals = {},
    const std::vector<Drop> & drops = {},
    const std::vector<robot_utils::Point2D> & visited_goals = {}) const;
  // Whether position lies over a drop: on its far side, within DROP_REACH.
  static bool isPastDrop(const robot_utils::Point2D & position, const std::vector<Drop> & drops);
  static bool isNearAny(
    const robot_utils::Point2D & point,
    const std::vector<robot_utils::Point2D> & centers,
    double radius);

private:
  double computeUtility(double distance, std::size_t cluster_size) const;
  // The old goal choice, for a robot off the map: the nearest free cell to the
  // centroid, or the cluster's cell nearest it.
  robot_utils::Point2D fallbackGoalCell(
    const nav_msgs::msg::OccupancyGrid & map,
    const robot_utils::FrontierCluster & cluster) const;
};

}  // namespace go2_self_exploration
