// Copyright 2026 INF3995-102
//
// Which ways the escape recovery may drive a robot whose centre has ended up
// too close to an obstacle, read from the costmaps.
//
// The gait drifts, turning on the spot most of all, so a robot can stop with
// its centre within robot_radius of a wall. The planner then refuses to start
// from there ("Start occupied"), and Nav2's own recoveries refuse to move it,
// since each first checks the footprint where the robot stands.
//
// The sensors see nothing nearer than 0.45 m, so an obstacle that close is in a
// costmap only if it was marked from further away: in the global costmap's
// map from SLAM, say, and not in the local one. Each clearance is therefore the
// least over every costmap given, each with the robot's pose in its own frame.
//
// Each candidate is one command held until the robot has covered the distance:
// forward or backward, straight or turning either way, or a step to either
// side. A candidate must gain the centre clearance, never bring the centre
// closer on the way, and never bring the body, a rectangle, nearer an obstacle
// than the floor, or than it already is. A turn swings the body's ends
// sideways, so beside a wall the step aside is often the only one left. The
// candidates come best first: the furthest the centre ends from every lethal
// cell, ties to the first tried, forward and straight.
//
// Metres, radians and seconds.
#pragma once

#include <cstdint>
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
  double lateral;  // m/s, positive to the left
  double angular;  // rad/s, positive to the left
};

// The robot's body, a rectangle centred on it.
struct Body
{
  double length;
  double width;
};

// How the candidates move: the most they cover, at what speeds.
struct MotionLimits
{
  double distance;
  double speed;          // forward or backward
  double lateral_speed;  // to either side; 0 leaves the steps out
  double turn_rate;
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

// The least clearance of the robot's centre over the views.
double clearance(const std::vector<View> & views, double reach);

// The least clearance of the body's outline over the views: its corners and
// the middle of each side.
double body_clearance(const std::vector<View> & views, const Body & body, double reach);

// How near an obstacle the body may come from where it stands: the floor, or
// nearer when it already is, less a cell's rounding.
double body_limit(const std::vector<View> & views, const Body & body, double floor, double reach);

// The candidates that gain clearance safely, best first; empty when none does.
std::vector<Motion> escape_motions(
  const std::vector<View> & views, const Body & body, const MotionLimits & limits, double floor,
  double reach);
}  // namespace go2_nav
