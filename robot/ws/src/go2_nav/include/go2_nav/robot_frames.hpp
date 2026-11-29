// Copyright 2026 INF3995-102
// The robots as TF and their own SLAM maps show them, for the state manager and the explorer
// alike.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/quaternion.hpp"
#include "go2_nav/geofence.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/time.hpp"
#include "tf2_ros/buffer.hpp"

namespace go2_nav
{
// Older than this (s), another robot's pose is not where it stands: it stopped publishing.
inline constexpr double OTHER_ROBOT_MAX_AGE_SEC = 5.0;

double yaw_of(const geometry_msgs::msg::Quaternion & rotation);

// "go2_1" of "go2_1/base_footprint"; empty for a frame without a namespace.
std::string robot_name(const std::string & frame);

// Where the <name>/frame of each robot but own_name lies in map_frame. Given now, only the
// robots that published it within OTHER_ROBOT_MAX_AGE_SEC; leave now out for a static frame
// such as <name>/map, which has no age.
std::vector<NamedPoint> other_robots(
  const tf2_ros::Buffer & buffer, const std::string & map_frame, const std::string & own_name,
  const std::string & frame, const std::optional<rclcpp::Time> & now = std::nullopt);

// In map_frame: where Nav2 can be sent toward goal when its global costmap is own_map, the robot's
// own SLAM map (see step_toward). The goal itself without that map, its transform, or a clear cell.
ZonePoint step_on_own_map(
  const tf2_ros::Buffer & buffer, const std::string & map_frame,
  const nav_msgs::msg::OccupancyGrid * own_map, const ZonePoint & goal, double clearance,
  const Geofence * allowed = nullptr);
}  // namespace go2_nav
