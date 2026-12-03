// Copyright 2026 INF3995-102
#pragma once

#include <optional>
#include <string>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "go2_nav/geofence.hpp"
#include "go2_state_manager/geofence_policy.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/robot_base.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go2_state_manager
{

// The operator's safety zone (R.F.19), published latched for the costmaps and the explorer.
class GeofenceGuard
{
public:
  struct Entry
  {
    geometry_msgs::msg::Point target;
    std::string reason;
  };

  GeofenceGuard(rclcpp::Node & node, RobotBase & base, GeofencePolicy & policy);

  // False for the zone already set.
  bool apply(std::optional<go2_nav::Geofence> zone);
  void clear();
  // Where to walk in, for a robot outside the zone.
  std::optional<Entry> entry_if_outside();
  // The point the robots agree on now, once it has moved away from the one aimed at.
  std::optional<geometry_msgs::msg::Point> moved_entry(
    const geometry_msgs::msg::Point & aimed) const;
  // Toward goal (map frame), as far as this robot's Nav2, which plans on its own map only, can go;
  // inside the zone, without leaving it.
  go2_nav::ZonePoint nav_step(const go2_nav::ZonePoint & goal) const;

STATE_MANAGER_INTERNALS:
  void publish();
  // Where this robot walks into the zone, clear of where the other robots walk in or stand.
  std::optional<go2_nav::ZonePoint> shared_entry_point(const go2_nav::ZonePoint & position) const;

  rclcpp::Node & node_;
  RobotBase & base_;
  GeofencePolicy & policy_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr publisher_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr own_map_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr own_map_subscription_;
};

}  // namespace go2_state_manager
