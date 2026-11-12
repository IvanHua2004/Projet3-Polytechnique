// Copyright 2026 INF3995-102
//
// Stop the robot short of the edges cliff_detector finds, whatever is driving
// it: this stands between every velocity command and the gait.
//
// A command is let through unless it would carry the robot's centre to within
// stop_distance of an edge: then its translation is taken out, for as long as
// the command keeps asking. Turning on the spot is always let through, and so
// is walking away, so the robot is never held at an edge with no way out.
//
// The camera looks ahead, 85 degrees wide, and sees no ground nearer than
// 0.7 m from the robot's centre. So the edges it has seen are remembered, in
// the odometry frame, while the robot is near them: an edge that has passed
// under the camera's view, or that the robot has turned its back on, still
// stops a command that heads for it. An edge is forgotten when the robot has
// gone away from it, or when a later look sees unbroken ground where it was.
#pragma once

#include <cstdint>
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
