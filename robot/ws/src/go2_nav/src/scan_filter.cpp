// Copyright 2026 INF3995-102
#include "go2_nav/scan_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace go2_nav
{
std::vector<float> mask_ranges(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  const std::vector<Point> & centres, double radius)
{
  std::vector<float> masked = ranges;
  for (std::size_t index = 0; index < ranges.size(); ++index) {
    const double distance = ranges[index];
    if (!std::isfinite(distance)) {
      continue;
    }
    const double angle = angle_min + index * angle_increment;
    const double x = distance * std::cos(angle);
    const double y = distance * std::sin(angle);
    for (const auto & [cx, cy] : centres) {
      if (std::hypot(x - cx, y - cy) <= radius) {
        masked[index] = std::numeric_limits<float>::infinity();
        break;
      }
    }
  }
  return masked;
}

std::vector<float> paint_ranges(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  const std::vector<Point> & centres, double radius, double range_min)
{
  std::vector<float> painted = ranges;
  for (std::size_t index = 0; index < ranges.size(); ++index) {
    const double angle = angle_min + index * angle_increment;
    const double cos = std::cos(angle);
    const double sin = std::sin(angle);
    for (const auto & [cx, cy] : centres) {
      const double along = cx * cos + cy * sin;   // closest approach to the centre
      const double gap_squared = cx * cx + cy * cy - along * along;
      if (along <= 0 || gap_squared > radius * radius) {
        continue;
      }
      const double entry = along - std::sqrt(radius * radius - gap_squared);
      // std::min keeps its first argument when the other compares false, so a
      // NaN range stays NaN, as it does in a Python min().
      painted[index] = std::min(painted[index], static_cast<float>(std::max(entry, range_min)));
    }
  }
  return painted;
}
}  // namespace go2_nav
