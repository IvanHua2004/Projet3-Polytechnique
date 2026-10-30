// Copyright 2026 INF3995-102
//
// Which way the escape recovery drives a robot whose centre has ended up too
// close to an obstacle, read from the costmaps.
//
// The gait drifts, turning on the spot most of all, so a robot can stop with
// its centre within robot_radius of a wall. The planner then refuses to start
// from there ("Start occupied"), and Nav2's own recoveries refuse to move it,
// since each first checks the footprint where the robot stands.
//
// The sensors see nothing nearer than 0.45 m, so an obstacle that close is in a
// costmap only if it was marked from further away: in the global costmap's
// map from SLAM, say, and not in the local one. The robot's clearance is
// therefore the least over every costmap given, each with the robot's pose in
// its own frame.
//
// Each candidate is one command held until the robot has covered the distance:
// forward or backward, straight or turning either way. The plan is the
// candidate that ends furthest from every lethal cell, provided it gains
// clearance and never comes closer on the way. Ties go to the first tried,
// forward and straight.
//
// Metres, radians and seconds.
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace go2_nav
{
// A costmap, its cells laid out as nav2_costmap_2d::Costmap2D lays them out.
struct Grid
{
  unsigned int width{0};
  unsigned int height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<uint8_t> cost;
};

struct Pose2D
{
  double x;
  double y;
  double yaw;
};

struct Motion
{
  double linear;   // m/s, negative backwards
  double angular;  // rad/s, positive to the left
};

constexpr uint8_t LETHAL = 254;

// A costmap, and the robot's pose in its frame.
struct View
{
  Grid grid;
  Pose2D pose;
};

// The distance from (x, y) to the centre of the nearest lethal cell, or reach
// when none is that close.
double clearance(const Grid & grid, double x, double y, double reach);

// The least clearance of the robot over the views.
double clearance(const std::vector<View> & views, double reach);

// The motion to hold, or none when no candidate gains clearance.
std::optional<Motion> escape_motion(
  const std::vector<View> & views, double distance, double speed, double turn_rate,
  double reach);
}  // namespace go2_nav
