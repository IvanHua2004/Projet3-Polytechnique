// Copyright 2026 INF3995-102
#include "go2_nav/ground_filter.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace go2_nav
{
namespace
{
struct Sample
{
  double run;
  std::size_t index;
};
}  // namespace

GroundSplit split_ground(const std::vector<Point3> & points, const GroundFilterParameters & p)
{
  const int count = std::max(p.columns, 1);
  std::vector<std::vector<Sample>> columns(count);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Point3 & q = points[i];
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
      std::hypot(q.x, q.y) < p.self_radius)
    {
      continue;
    }
    const double dx = q.x - p.sensor_x;
    const double dy = q.y - p.sensor_y;
    const int column = static_cast<int>(
      std::floor((std::atan2(dy, dx) + M_PI) / (2 * M_PI) * count));
    columns[std::clamp(column, 0, count - 1)].push_back({std::hypot(dx, dy), i});
  }

  GroundSplit split;
  for (std::vector<Sample> & column : columns) {
    std::sort(
      column.begin(), column.end(),
      [](const Sample & a, const Sample & b) {return a.run < b.run;});
    // The ground starts under the sensor, where the robot stands.
    double ground_run = 0.0;
    double ground_z = 0.0;
    for (const Sample & sample : column) {
      const Point3 & q = points[sample.index];
      const double run = std::max(sample.run - ground_run, p.min_run);
      if (q.z - ground_z > p.max_slope * run) {
        split.obstacles.push_back(q);
      } else {
        // What follows in this column is judged against it.
        ground_run = sample.run;
        ground_z = q.z;
        ++split.ground;
      }
    }
  }
  return split;
}
}  // namespace go2_nav
