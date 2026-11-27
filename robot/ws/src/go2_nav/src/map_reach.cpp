// Copyright 2026 INF3995-102
#include "go2_nav/map_reach.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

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
  const OwnMap & map, const ZonePoint & goal, const Geofence * allowed)
{
  if (map.width <= 0 || map.height <= 0 || map.resolution <= 0.0 ||
    map.cells.size() != static_cast<size_t>(map.width) * map.height)
  {
    return std::nullopt;
  }
  const double cos_yaw = std::cos(map.frame_yaw);
  const double sin_yaw = std::sin(map.frame_yaw);
  const double dx = goal.x - map.frame_x;
  const double dy = goal.y - map.frame_y;
  const double local_x = cos_yaw * dx + sin_yaw * dy - map.origin_x;
  const double local_y = -sin_yaw * dx + cos_yaw * dy - map.origin_y;
  if (local_x >= MAP_EDGE_MARGIN && local_y >= MAP_EDGE_MARGIN &&
    local_x <= map.width * map.resolution - MAP_EDGE_MARGIN &&
    local_y <= map.height * map.resolution - MAP_EDGE_MARGIN)
  {
    return goal;
  }

  const auto shared = [&](int column, int row) {
      const double x = map.origin_x + (column + 0.5) * map.resolution;
      const double y = map.origin_y + (row + 0.5) * map.resolution;
      return ZonePoint{
        map.frame_x + cos_yaw * x - sin_yaw * y, map.frame_y + sin_yaw * x + cos_yaw * y};
    };
  // Nearest first, so the clearance is only checked until one passes.
  std::vector<std::pair<double, int>> candidates;
  for (int index = 0; index < static_cast<int>(map.cells.size()); ++index) {
    if (free_cell(map.cells[index])) {
      const double x = (index % map.width + 0.5) * map.resolution - local_x;
      const double y = (index / map.width + 0.5) * map.resolution - local_y;
      candidates.emplace_back(x * x + y * y, index);
    }
  }
  std::sort(candidates.begin(), candidates.end());

  const int reach = static_cast<int>(std::ceil(STEP_CLEARANCE / map.resolution));
  const auto clear = [&](int column, int row) {
      for (int r = std::max(0, row - reach); r <= std::min(map.height - 1, row + reach); ++r) {
        for (int c = std::max(0, column - reach); c <= std::min(map.width - 1, column + reach);
          ++c)
        {
          const bool near = (c - column) * (c - column) + (r - row) * (r - row) <= reach * reach;
          if (near && map.cells[static_cast<size_t>(r) * map.width + c] >= OCCUPIED_FROM) {
            return false;
          }
        }
      }
      return true;
    };
  for (const auto & [distance, index] : candidates) {
    const int column = index % map.width;
    const int row = index / map.width;
    const ZonePoint point = shared(column, row);
    if ((allowed == nullptr || allowed->contains(point)) && clear(column, row)) {
      return point;
    }
  }
  return std::nullopt;
}
}  // namespace go2_nav
