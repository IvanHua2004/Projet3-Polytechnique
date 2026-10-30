// Copyright 2026 INF3995-102
//
// Which ways the escape recovery may drive a robot whose centre has ended up
// too close to an obstacle, read from the costmaps.
//
// Metres, radians and seconds.
#pragma once

#include <cstdint>
#include <vector>

namespace go2_nav
{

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


struct Body
{
  double length;
  double width;
};


struct MotionLimits
{
  double distance;
  double speed;          // forward or backward
  double lateral_speed;  // to either side; 0 leaves the steps out
  double turn_rate;
};

constexpr uint8_t LETHAL = 254;


struct View
{
  Grid grid;
  Pose2D pose;
};


double clearance(const Grid & grid, double x, double y, double reach);


double clearance(const std::vector<View> & views, double reach);


double body_clearance(const std::vector<View> & views, const Body & body, double reach);


double body_limit(const std::vector<View> & views, const Body & body, double floor, double reach);

std::vector<Motion> escape_motions(
  const std::vector<View> & views, const Body & body, const MotionLimits & limits, double floor,
  double reach);
}  // namespace go2_nav
