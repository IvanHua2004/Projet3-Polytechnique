// Copyright 2026 INF3995-102
// Split a scan in two around the other robots, each a disc of safety radius.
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
