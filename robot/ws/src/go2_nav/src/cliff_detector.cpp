// Copyright 2026 INF3995-102
#include "go2_nav/cliff_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

namespace go2_nav
{
namespace
{
// How many columns either side must agree before an edge is believed, and how
// far apart their edges may be, in metres: one column alone is a stray pixel.
constexpr std::size_t SUPPORT_COLUMNS = 2;
constexpr double SUPPORT_DISTANCE = 0.3;

struct Column
{
  std::optional<CliffEdge> edge;
  GroundReach ground;
};

Column walk(
  const Point3 & camera, const std::vector<DepthRay> & rays, std::size_t width,
  std::size_t height, std::size_t column, const CliffParameters & p)
{
  Column result;
  // The ground in hand starts as the robot's own footing, under the camera.
  bool seen = false;
  bool unbroken = true;
  double ground_run = 0.0;
  double ground_z = 0.0;
  double ground_x = camera.x;
  double ground_y = camera.y;

  for (std::size_t row = height; row-- > 0; ) {
    const DepthRay & ray = rays[row * width + column];
    const double level = std::hypot(ray.direction.x, ray.direction.y);
    if (row == height - 1) {
      result.ground.azimuth = std::atan2(ray.direction.y, ray.direction.x);
    }
    // Only a ray pointing down can tell where the ground is, and ground this
    // far out is judged when the robot is nearer.
    if (ray.direction.z >= 0.0 || level <= 0.0 || ground_run > p.max_edge_range) {
      break;
    }
    const double dive = -ray.direction.z / level;
    // Where this ray would have met ground level with what is in hand: the
    // edge, when nothing of the ground was seen before the drop.
    const auto at_ground_level = [&]() {
        const double run = (camera.z - ground_z) / dive;
        return CliffEdge{
        camera.x + run * ray.direction.x / level, camera.y + run * ray.direction.y / level, 0.0};
      };
    const auto edge = [&](double depth) {
        CliffEdge found = seen ? CliffEdge{ground_x, ground_y, 0.0} : at_ground_level();
        found.depth = depth;
        return found;
      };

    if (std::isnan(ray.range) || ray.range < 0.0) {
      continue;
    }
    if (std::isinf(ray.range)) {
      // Nothing came back. Ground falling away as steeply as is walked would
      // have been met here:
      if (dive > p.max_slope) {
        const double run = (camera.z - ground_z - p.max_slope * ground_run) /
          (dive - p.max_slope);
        if (run * std::hypot(1.0, dive) < p.sensor_range) {
          result.edge = edge(std::numeric_limits<double>::infinity());
        }
      }
      break;
    }

    const double x = camera.x + ray.range * ray.direction.x;
    const double y = camera.y + ray.range * ray.direction.y;
    const double z = camera.z + ray.range * ray.direction.z;
    const double run = std::hypot(x - camera.x, y - camera.y);
    const double gap = std::max(run - ground_run, p.min_run);
    const double fall = ground_z - z;
    if (-fall > p.max_rise * gap) {
      // Something standing on the ground: what is behind it is not ahead.
      break;
    }
    if (fall > (seen ? p.max_step : p.blind_step)) {
      if (fall > p.max_slope * gap) {
        result.edge = edge(fall);
        break;
      }
      // A fall a walkable slope explains: the far side of a crest. The ground
      // goes on from where the ray landed, but not unbroken.
      unbroken = false;
    }
    seen = true;
    ground_run = run;
    ground_z = z;
    ground_x = x;
    ground_y = y;
    if (unbroken) {
      result.ground.run = run;
    }
  }
  return result;
}
}  // namespace

CliffScan find_cliffs(
  const Point3 & camera, const std::vector<DepthRay> & rays, std::size_t width,
  std::size_t height, const CliffParameters & p)
{
  CliffScan scan;
  if (width == 0 || height == 0 || rays.size() < width * height) {
    return scan;
  }
  std::vector<Column> columns;
  columns.reserve(width);
  for (std::size_t column = 0; column < width; ++column) {
    columns.push_back(walk(camera, rays, width, height, column, p));
    scan.ground.push_back(columns.back().ground);
  }
  for (std::size_t column = 0; column < width; ++column) {
    const std::optional<CliffEdge> & edge = columns[column].edge;
    if (!edge) {
      continue;
    }
    std::size_t support = 0;
    const std::size_t first = column >= SUPPORT_COLUMNS ? column - SUPPORT_COLUMNS : 0;
    const std::size_t last = std::min(width - 1, column + SUPPORT_COLUMNS);
    for (std::size_t other = first; other <= last; ++other) {
      const std::optional<CliffEdge> & near = columns[other].edge;
      support += other != column && near &&
        std::hypot(near->x - edge->x, near->y - edge->y) <= SUPPORT_DISTANCE;
    }
    if (support >= SUPPORT_COLUMNS) {
      scan.edges.push_back(*edge);
    }
  }
  return scan;
}
}  // namespace go2_nav
