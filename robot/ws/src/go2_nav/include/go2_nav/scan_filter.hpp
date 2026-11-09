// Copyright 2026 INF3995-102
//
// Split a scan in two around the other robots, each a disc of safety radius:
// its body plus a safety margin.
//
// The masked scan is for SLAM: beams ending in a disc read as no return.
// slam_toolbox keeps every scan in its map, so a robot seen standing somewhere
// would stay there as an obstacle after it left.
//
// The painted scan is for Nav2: every beam crossing a disc stops at its edge.
// The lidar barely sees a Go2, whose body sits mostly under the scan's height
// band, so the disc is what makes the robots avoid each other and stop short of
// each other.
//
// Positions are in the scan's own frame, angles as the LaserScan gives them.
#pragma once

#include <utility>
#include <vector>

namespace go2_nav
{
// An (x, y) position, in metres.
using Point = std::pair<double, double>;

std::vector<float> mask_ranges(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  const std::vector<Point> & centres, double radius);

std::vector<float> paint_ranges(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  const std::vector<Point> & centres, double radius, double range_min);
}  // namespace go2_nav
