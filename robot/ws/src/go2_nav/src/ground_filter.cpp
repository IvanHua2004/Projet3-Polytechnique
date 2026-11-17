// Copyright 2026 INF3995-102
#include "go2_nav/ground_filter.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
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
  const std::size_t count = static_cast<std::size_t>(std::max(p.columns, 1));

  // Counting sort of the points into their azimuth column.
  constexpr std::size_t SKIPPED = static_cast<std::size_t>(-1);
  std::vector<std::size_t> column_of(points.size(), SKIPPED);
  std::vector<std::size_t> start(count + 1, 0);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Point3 & q = points[i];
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
      std::hypot(q.x, q.y) < p.self_radius)
    {
      continue;
    }
    const double azimuth = std::atan2(q.y - p.sensor_y, q.x - p.sensor_x);
    const auto column =
      static_cast<std::int64_t>(std::floor((azimuth + M_PI) / (2 * M_PI) * count));
    column_of[i] = static_cast<std::size_t>(
      std::clamp<std::int64_t>(column, 0, static_cast<std::int64_t>(count) - 1));
    ++start[column_of[i] + 1];
  }
  for (std::size_t column = 0; column < count; ++column) {
    start[column + 1] += start[column];
  }
  std::vector<Sample> samples(start[count]);
  std::vector<std::size_t> next(start.begin(), start.end() - 1);
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (column_of[i] != SKIPPED) {
      const double run = std::hypot(points[i].x - p.sensor_x, points[i].y - p.sensor_y);
      samples[next[column_of[i]]++] = {run, i};
    }
  }

  GroundSplit split;
  for (std::size_t column = 0; column < count; ++column) {
    const auto first = samples.begin() + static_cast<std::ptrdiff_t>(start[column]);
    const auto last = samples.begin() + static_cast<std::ptrdiff_t>(start[column + 1]);
    std::sort(first, last, [](const Sample & a, const Sample & b) {return a.run < b.run;});
    // Ground starts under the sensor; each point is judged against the last
    // ground point of its column.
    double ground_run = 0.0;
    double ground_z = 0.0;
    for (auto sample = first; sample != last; ++sample) {
      const Point3 & q = points[sample->index];
      if (q.z - ground_z > p.max_slope * std::max(sample->run - ground_run, p.min_run)) {
        split.obstacles.push_back(q);
      } else {
        ground_run = sample->run;
        ground_z = q.z;
        ++split.ground;
      }
    }
  }
  return split;
}
}  // namespace go2_nav
