// Copyright 2026 INF3995-102
// Stop the robot short of the edges cliff_detector finds, whatever is driving it.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "go2_nav/cliff_detector.hpp"
#include "go2_nav/scan_filter.hpp"

namespace go2_nav
{
struct GuardParameters
{
  // The robot's centre comes no nearer than this to an edge, along its
  // motion, in metres: its front feet are 0.2 m ahead of its centre, it takes
  // 0.1 m to stop from 0.3 m/s, and from here the camera still sees the edge.
  double stop_distance{0.9};
  // Half the width of the lane the robot sweeps: half its 0.31 m body and
  // the gait's sway.
  double half_width{0.4};
  // Edges are remembered on a grid of this size, in metres.
  double cell{0.05};
  // An edge further than this from the robot is forgotten: odometry has
  // drifted by the time it comes back, and the camera will see it again.
  double forget_distance{3.0};
  // Ground seen unbroken this far past a remembered edge clears it.
  double clear_margin{0.15};
  // A column of the image vouches for edges this close to its direction, in
  // radians: two columns of the 160 across 85 degrees.
  double column_width{0.02};
  // Looks in a row that must find an edge at the same place before it is
  // remembered: a stumble shows a drop for a look or two, a ledge until the
  // robot turns away.
  int confirm_looks{3};
  // Commands slower than this are standing still, in m/s.
  double min_speed{0.005};
};

// A position and heading on the ground.
struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Velocity
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

class EdgeMemory
{
public:
  explicit EdgeMemory(const GuardParameters & parameters)
  : p_(parameters) {}

  // One look by the camera, everything in the odometry frame: the edges it
  // found, where it was, how far each column saw ground, and where the robot
  // was.
  void update(
    const std::vector<Point> & edges, const Point & camera,
    const std::vector<GroundReach> & ground, const Point & robot);

  std::vector<Point> edges() const;

  bool empty() const {return cells_.empty();}

private:
  GuardParameters p_;
  std::set<std::pair<std::int64_t, std::int64_t>> cells_;
  // Edges not yet confirmed: the look each was last seen at, and how many in
  // a row had seen it by then.
  struct Sighting
  {
    std::int64_t look;
    int streak;
  };
  std::map<std::pair<std::int64_t, std::int64_t>, Sighting> pending_;
  std::int64_t look_{0};
};

// How far along its motion the robot's centre is from the nearest edge that
// the command heads for, or nothing when it heads for none. edges and robot
// are in the same frame; the command is in the robot's own.
std::optional<double> edge_ahead(
  const Pose2 & robot, const Velocity & command, const std::vector<Point> & edges,
  const GuardParameters & p);

// The command with its translation taken out.
Velocity halted(const Velocity & command);
}  // namespace go2_nav
