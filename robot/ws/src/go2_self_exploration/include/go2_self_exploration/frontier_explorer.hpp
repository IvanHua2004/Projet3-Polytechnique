// Copyright 2026 INF3995-102
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include "go2_nav/geofence.hpp"
#include "go2_self_exploration/robot_utils.hpp"

namespace go2_self_exploration
{
class FrontierExplorer
{
  static constexpr int GOAL_SEARCH_RADIUS = 10;
  static constexpr int MIN_FRONTIER_CLUSTER_SIZE = 3;
  static constexpr double MIN_FRONTIER_DISTANCE = 0.5;  // in meters
  static constexpr double NODE_BAN_RADIUS = 0.3;         // in meters
  // Frontiers within this distance past a drop's edge are on the floor below,
  // reachable only by falling (m).
  static constexpr double DROP_REACH = 8.0;

  static constexpr double K_EPSILON = 0.1;              // avoids division by zero
  // How far from a frontier its goal may be.
  static constexpr double GOAL_REACH_RADIUS = 1.0;      // in meters

public:
  // Nav2's robot_radius: its planner never puts the robot's centre nearer an
  // obstacle, so a goal there fails or is cut short.
  static constexpr double ROBOT_RADIUS = 0.35;          // in meters
  // Goals are kept this much further than ROBOT_RADIUS inside the safety zone (m).
  static constexpr double ZONE_GOAL_MARGIN = 0.1;
  static constexpr double OTHER_ROBOT_GOAL_RADIUS = 2.0;
  // Goals this close to one already reached are skipped: reaching it did not
  // clear the frontier, and reaching it again will not either (m).
  static constexpr double VISITED_GOAL_RADIUS = 1.0;

  // An unknown pocket seen only through gaps no wider than this, however many, is the inside
  // of a wall or an obstacle seen through the lidar's leaks, not a way into anything (m).
  static constexpr double LEAK_WIDTH = 0.5;
  // An enclosed pocket smaller than this is the shadow of an obstacle (m²).
  static constexpr double SMALL_POCKET_AREA = 0.5;
  // An enclosed pocket with less of its border free than this is the inside of a wall or an
  // obstacle, whatever its size.
  static constexpr double WALLED_FREE_SHARE = 0.1;

  // Edge of a drop, and the unit vector pointing over it.
  struct Drop
  {
    robot_utils::Point2D edge;
    robot_utils::Point2D over;
  };

  // How much of the map is explored, in cells.
  struct Coverage
  {
    std::size_t known_cells{0};
    // Unknown cells in pockets the robots could still see into.
    std::size_t unexplored_cells{0};

    bool complete() const {return known_cells > 0 && unexplored_cells == 0;}
    double ratio() const
    {
      const auto total = known_cells + unexplored_cells;
      return total == 0 ? 0.0 : static_cast<double>(known_cells) / static_cast<double>(total);
    }
  };

  // Frontiers never quite run out: the inside of walls and obstacles stays unknown, seen
  // through the lidar's gaps, and so do the small shadows behind obstacles. Those pockets of
  // unknown cells are not counted as unexplored; a pocket on the map's edge, which goes on
  // past it, always is unless it is a leak: the inside of a wall joining the outer walls
  // reaches the edge too. Nor is a pocket whose openings are all within VISITED_GOAL_RADIUS of
  // a goal already reached, but for less than a leak's width: a robot stood there and still
  // could not see in, so it is a solid face the map drew free. With a safety zone (map frame),
  // only the cells inside it count. O(width * height).
  Coverage coverage(
    const nav_msgs::msg::OccupancyGrid & map,
    const std::optional<go2_nav::Geofence> & zone = std::nullopt,
    const std::vector<robot_utils::Point2D> & reached_goals = {}) const;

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
  // The cluster's cell nearest its centroid, a point on the frontier itself.
  // A frontier that wraps round the robot, as the first scan's does in the
  // open, has its centroid under the robot, nowhere near any unknown cell.
  robot_utils::Point2D nearestCellToCentroid(const robot_utils::FrontierCluster & cluster) const;
  std::optional<robot_utils::Point2D> findValidGoalCell(
    const nav_msgs::msg::OccupancyGrid & map,
    const robot_utils::Point2D & centroid) const;
  // Cells the robot can stand on and reach from robot_position through known
  // free space, keeping ROBOT_RADIUS from every obstacle, row by row. Empty
  // when the robot is off the map or has no such cell around it.
  std::vector<bool> reachableCells(
    const nav_msgs::msg::OccupancyGrid & map,
    const robot_utils::Point2D & robot_position,
    const std::optional<go2_nav::Geofence> & zone = std::nullopt) const;
  // Free cells 4-connected to a reachable cell through free cells (diagonal
  // steps would cross a wall's line). Frontiers outside were seen through a
  // wall. O(width * height).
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
  // never gets a goal Nav2 would fail. With a safety zone (map frame), only the
  // part of a frontier inside it counts, and the robot's body fits at the goal.
  std::optional<geometry_msgs::msg::PoseStamped> findNextGoal(
    const nav_msgs::msg::OccupancyGrid & map,
    const robot_utils::Point2D & robot_position,
    const std::vector<robot_utils::Point2D> & banned_goals = {},
    const std::vector<robot_utils::Point2D> & other_robot_goals = {},
    const std::vector<Drop> & drops = {},
    const std::vector<robot_utils::Point2D> & visited_goals = {},
    const std::optional<go2_nav::Geofence> & zone = std::nullopt) const;
  // Clears the cells whose centre is not inside zone shrunk by margin, row by row.
  static void keepInsideZone(
    const nav_msgs::msg::OccupancyGrid & map, const go2_nav::Geofence & zone, double margin,
    std::vector<bool> & cells);
  // Whether position lies past a drop, within DROP_REACH. O(drops).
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
