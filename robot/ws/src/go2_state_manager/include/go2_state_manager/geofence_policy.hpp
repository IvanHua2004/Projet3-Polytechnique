// Copyright 2026 INF3995-102
#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "go2_nav/geofence.hpp"
#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

class GeofencePolicy
{
public:
  void configure(double robot_radius, const std::vector<double> & operating_area_bounds);

  std::string refusal(
    const std::vector<geometry_msgs::msg::Point> & vertices,
    std::optional<go2_nav::Geofence> & parsed) const;

  bool same_as_current(const std::optional<go2_nav::Geofence> & candidate) const;
  void set_zone(go2_nav::Geofence zone);

  // Clears any active zone and pending reentry; returns true if a zone was previously active.
  bool clear();

  std::optional<std::size_t> first_waypoint_outside(
    const std::vector<geometry_msgs::msg::Point> & waypoints, std::size_t from = 0) const;

  bool can_reenter(
    bool idle_without_pending_mission, bool battery_unavailable, bool nav_ready) const;

  bool contains_robot(const go2_nav::ZonePoint & position) const;
  std::optional<go2_nav::Geofence> shrunk_if_inside(
    const std::optional<go2_nav::ZonePoint> & position) const;

  double robot_radius() const;
  const std::optional<go2_nav::Geofence> & zone() const;
  void set_operating_area(std::optional<go2_nav::Geofence> area);
  bool reentry_pending() const;
  void set_reentry_pending(bool pending);
  bool entering() const;
  void set_entering(bool entering);

private:
  double robot_radius_{defaults::ROBOT_RADIUS};
  std::optional<go2_nav::Geofence> zone_;
  // The lab's floor on the physical robot (R.O.2); none in simulation.
  std::optional<go2_nav::Geofence> operating_area_;
  // A new zone was set: an IDLE robot outside it walks in, once.
  bool reentry_pending_{false};
  bool entering_{false};
};

}  // namespace go2_state_manager
