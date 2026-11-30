// Copyright 2026 INF3995-102
#include "go2_nav/map_reach.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace go2_nav
{
namespace
{
constexpr int8_t OCCUPIED_FROM = 50;

bool free_cell(int8_t value)
{
  return value >= 0 && value < OCCUPIED_FROM;
}
}  // namespace

std::optional<ZonePoint> step_toward(
  const OwnMap & map, const ZonePoint & goal, double clearance, const Geofence * allowed)
{
  if (map.cells == nullptr || map.width <= 0 || map.height <= 0 || map.resolution <= 0.0 ||
    map.size != static_cast<std::size_t>(map.width) * map.height || clearance < 0.0 ||
    !std::isfinite(clearance))
  {
    return std::nullopt;
  }
  const double cos_yaw = std::cos(map.frame_yaw);
  const double sin_yaw = std::sin(map.frame_yaw);
  const double dx = goal.x - map.frame_x;
  const double dy = goal.y - map.frame_y;
  const double local_x = cos_yaw * dx + sin_yaw * dy - map.origin_x;
  const double local_y = -sin_yaw * dx + cos_yaw * dy - map.origin_y;
  const double extent_x = map.width * map.resolution;
  const double extent_y = map.height * map.resolution;
  if (local_x >= MAP_EDGE_MARGIN && local_y >= MAP_EDGE_MARGIN &&
    local_x <= extent_x - MAP_EDGE_MARGIN && local_y <= extent_y - MAP_EDGE_MARGIN)
  {
    return goal;
  }

  const int reach = static_cast<int>(std::ceil(clearance / map.resolution));
  const auto cell = [&](int column, int row) {
      return map.cells[static_cast<std::size_t>(row) * map.width + column];
    };
  const auto clear = [&](int column, int row) {
      for (int r = std::max(0, row - reach); r <= std::min(map.height - 1, row + reach); ++r) {
        for (int c = std::max(0, column - reach); c <= std::min(map.width - 1, column + reach);
          ++c)
        {
          const bool near = (c - column) * (c - column) + (r - row) * (r - row) <= reach * reach;
          if (near && cell(c, r) >= OCCUPIED_FROM) {
            return false;
          }
        }
      }
      return true;
    };
  const auto shared = [&](int column, int row) {
      const double x = map.origin_x + (column + 0.5) * map.resolution;
      const double y = map.origin_y + (row + 0.5) * map.resolution;
      return ZonePoint{
      map.frame_x + cos_yaw * x - sin_yaw * y, map.frame_y + sin_yaw * x + cos_yaw * y};
    };

  // The nearest the goal of the free, clear cells (lowest index on a tie). p, the map's point
  // nearest the goal, is how it is found without visiting every cell: a cell's distance to the
  // goal, squared, is at least its distance to p plus p's to the goal, both squared. So cells
  // are visited ring by ring around p's cell, until no further ring can hold a nearer one.
  const double px = std::clamp(local_x, 0.0, extent_x);
  const double py = std::clamp(local_y, 0.0, extent_y);
  const int pc = std::min(map.width - 1, static_cast<int>(px / map.resolution));
  const int pr = std::min(map.height - 1, static_cast<int>(py / map.resolution));
  const double gap = (local_x - px) * (local_x - px) + (local_y - py) * (local_y - py);
  double best_distance = std::numeric_limits<double>::infinity();
  int best_index = -1;
  const auto visit = [&](int column, int row) {
      const int index = row * map.width + column;
      if (!free_cell(map.cells[index])) {
        return;
      }
      const double x = (column + 0.5) * map.resolution - local_x;
      const double y = (row + 0.5) * map.resolution - local_y;
      const double distance = x * x + y * y;
      if (distance > best_distance || (distance == best_distance && index > best_index)) {
        return;
      }
      if ((allowed != nullptr && !allowed->contains(shared(column, row))) || !clear(column, row)) {
        return;
      }
      best_distance = distance;
      best_index = index;
    };
  const int last_ring = std::max({pc, map.width - 1 - pc, pr, map.height - 1 - pr});
  for (int ring = 0; ring <= last_ring; ++ring) {
    // A cell of this ring lies at least (ring - 0.5) cells from p along one axis.
    const double from_p = std::max(0.0, (ring - 0.5) * map.resolution);
    if (gap + from_p * from_p > best_distance) {
      break;
    }
    const int low_row = pr - ring;
    const int high_row = pr + ring;
    for (int column = std::max(0, pc - ring); column <= std::min(map.width - 1, pc + ring);
      ++column)
    {
      if (low_row >= 0) {
        visit(column, low_row);
      }
      if (ring > 0 && high_row < map.height) {
        visit(column, high_row);
      }
    }
    for (int row = std::max(0, low_row + 1); row <= std::min(map.height - 1, high_row - 1); ++row) {
      if (ring > 0 && pc - ring >= 0) {
        visit(pc - ring, row);
      }
      if (ring > 0 && pc + ring < map.width) {
        visit(pc + ring, row);
      }
    }
  }
  if (best_index < 0) {
    return std::nullopt;
  }
  return shared(best_index % map.width, best_index / map.width);
}
}  // namespace go2_nav
