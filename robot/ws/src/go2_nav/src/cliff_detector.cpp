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
// An edge is kept only if SUPPORT_COLUMNS neighbouring columns found one
// within SUPPORT_DISTANCE (m) of it.
constexpr std::size_t SUPPORT_COLUMNS = 2;
constexpr double SUPPORT_DISTANCE = 0.3;

// Walks one column from the bottom row up. Returns its edge, if any, and
// stores in reach how far the ground was seen unbroken.
std::optional<CliffEdge> walk(
  const Point3 & camera, const std::vector<DepthRay> & rays, std::size_t width,
  std::size_t height, std::size_t column, const CliffParameters & p, GroundReach & reach)
{
  const Point3 & bottom = rays[(height - 1) * width + column].direction;
  reach.azimuth = std::atan2(bottom.y, bottom.x);

  // Last ground point, starting at the feet under the camera.
  bool seen = false;
  bool unbroken = true;
  double ground_run = 0.0;
  double ground_z = 0.0;
  double ground_x = camera.x;
  double ground_y = camera.y;

  for (std::size_t row = height; row-- > 0; ) {
    const DepthRay & ray = rays[row * width + column];
    const double level = std::hypot(ray.direction.x, ray.direction.y);
    // Stop at the horizon, or once the ground is too far to judge.
    if (ray.direction.z >= 0.0 || level <= 0.0 || ground_run > p.max_edge_range) {
      break;
    }
    if (std::isnan(ray.range) || ray.range < 0.0) {
      continue;
    }
    const double dive = -ray.direction.z / level;  // Descent per metre of run.
    // The last ground point or, if none yet, where this ray meets ground level.
    const auto edge = [&](double depth) {
        if (seen) {
          return CliffEdge{ground_x, ground_y, depth};
        }
        const double run = (camera.z - ground_z) / dive;
        return CliffEdge{
        camera.x + run * ray.direction.x / level, camera.y + run * ray.direction.y / level,
        depth};
      };

    if (std::isinf(ray.range)) {
      // No return: a drop if ground sloping down at max_slope would have been
      // hit within the sensor's range.
      if (dive > p.max_slope) {
        const double run = (camera.z - ground_z - p.max_slope * ground_run) /
          (dive - p.max_slope);
        if (run * std::hypot(1.0, dive) < p.sensor_range) {
          return edge(std::numeric_limits<double>::infinity());
        }
      }
      return std::nullopt;
    }

    const double x = camera.x + ray.range * ray.direction.x;
    const double y = camera.y + ray.range * ray.direction.y;
    const double z = camera.z + ray.range * ray.direction.z;
    const double run = std::hypot(x - camera.x, y - camera.y);
    const double gap = std::max(run - ground_run, p.min_run);
    const double fall = ground_z - z;
    if (-fall > p.max_rise * gap) {
      break;  // An obstacle hides what is behind it.
    }
    if (fall > (seen ? p.max_step : p.blind_step)) {
      if (fall > p.max_slope * gap) {
        return edge(fall);
      }
      // Walkable slope past a crest: ground continues, but not unbroken.
      unbroken = false;
    }
    seen = true;
    ground_run = run;
    ground_z = z;
    ground_x = x;
    ground_y = y;
    if (unbroken) {
      reach.run = run;
    }
  }
  return std::nullopt;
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
  std::vector<std::optional<CliffEdge>> edges(width);
  scan.ground.resize(width);
  for (std::size_t column = 0; column < width; ++column) {
    edges[column] = walk(camera, rays, width, height, column, p, scan.ground[column]);
  }
  for (std::size_t column = 0; column < width; ++column) {
    const std::optional<CliffEdge> & edge = edges[column];
    if (!edge) {
      continue;
    }
    std::size_t support = 0;
    const std::size_t first = column >= SUPPORT_COLUMNS ? column - SUPPORT_COLUMNS : 0;
    const std::size_t last = std::min(width - 1, column + SUPPORT_COLUMNS);
    for (std::size_t other = first; other <= last; ++other) {
      const std::optional<CliffEdge> & near = edges[other];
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
