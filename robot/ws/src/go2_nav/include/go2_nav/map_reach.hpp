// Copyright 2026 INF3995-102
// How far toward a goal Nav2 can be sent: its global costmap is the robot's own SLAM map, and a
// goal off that map fails at once ("outside bounds") though the other robot mapped it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include "go2_nav/geofence.hpp"

namespace go2_nav
{
// From a goal's edge (m): closer, a goal is taken as off the map.
inline constexpr double MAP_EDGE_MARGIN = 0.5;
// From any occupied cell, beyond the robot's radius (m).
inline constexpr double STEP_CLEARANCE_MARGIN = 0.15;

// A robot's own occupancy grid, its cells in rows from origin, unrotated in its frame, which
// lies at (frame_x, frame_y, frame_yaw) in the shared map frame. The cells are not copied: the
// caller keeps them alive for the call.
struct OwnMap
{
  const int8_t * cells{nullptr};
  std::size_t size{0};
  int width{0};
  int height{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  double frame_x{0.0};
  double frame_y{0.0};
  double frame_yaw{0.0};
};

// In the shared frame: the goal if the map covers it, else the free cell, clearance (m) from
// anything occupied, nearest the goal (inside allowed if given). Nothing if the map has no such
// cell.
std::optional<ZonePoint> step_toward(
  const OwnMap & map, const ZonePoint & goal, double clearance,
  const Geofence * allowed = nullptr);
}  // namespace go2_nav
