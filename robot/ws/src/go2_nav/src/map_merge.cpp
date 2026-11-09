// Copyright 2026 INF3995-102
#include "go2_nav/map_merge.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace go2_nav
{
namespace
{
template<typename Visit>
void for_each_known_cell(const PlacedGrid & grid, Visit visit)
{
  const double cos_yaw = std::cos(grid.yaw);
  const double sin_yaw = std::sin(grid.yaw);
  for (size_t index = 0; index < grid.cells.size(); ++index) {
    if (grid.cells[index] == UNKNOWN_CELL) {
      continue;
    }
    const double local_x = (static_cast<double>(index % grid.width) + 0.5) * grid.resolution;
    const double local_y = (static_cast<double>(index / grid.width) + 0.5) * grid.resolution;
    visit(
      grid.x + cos_yaw * local_x - sin_yaw * local_y,
      grid.y + sin_yaw * local_x + cos_yaw * local_y,
      grid.cells[index]);
  }
}

int8_t cell_under(
  const PlacedGrid & grid, double cos_yaw, double sin_yaw, double x, double y)
{
  const double dx = x - grid.x;
  const double dy = y - grid.y;
  const int column = static_cast<int>(std::floor((cos_yaw * dx + sin_yaw * dy) / grid.resolution));
  const int row = static_cast<int>(std::floor((cos_yaw * dy - sin_yaw * dx) / grid.resolution));
  if (column < 0 || column >= grid.width || row < 0) {
    return UNKNOWN_CELL;
  }
  const size_t index = static_cast<size_t>(row) * grid.width + column;
  return index < grid.cells.size() ? grid.cells[index] : UNKNOWN_CELL;
}
}  // namespace

bool MergedGrid::operator==(const MergedGrid & other) const
{
  return x == other.x && y == other.y && width == other.width && height == other.height &&
         cells == other.cells;
}

bool MergedGrid::operator!=(const MergedGrid & other) const
{
  return !(*this == other);
}

double yaw_of(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

PlacedGrid place_grid(
  std::vector<int8_t> cells, int width, double resolution, double origin_x, double origin_y,
  double origin_yaw, double frame_x, double frame_y, double frame_yaw)
{
  const double cos_yaw = std::cos(frame_yaw);
  const double sin_yaw = std::sin(frame_yaw);
  return PlacedGrid{
    std::move(cells),
    width,
    resolution,
    frame_x + cos_yaw * origin_x - sin_yaw * origin_y,
    frame_y + sin_yaw * origin_x + cos_yaw * origin_y,
    frame_yaw + origin_yaw};
}

std::optional<MergedGrid> merge_grids(const std::vector<PlacedGrid> & grids, double resolution)
{
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  for (const PlacedGrid & grid : grids) {
    for_each_known_cell(
      grid, [&](double x, double y, int8_t) {
        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x);
        max_y = std::max(max_y, y);
      });
  }
  if (!std::isfinite(min_x)) {
    return std::nullopt;
  }

  const double origin_x = std::floor(min_x / resolution) * resolution;
  const double origin_y = std::floor(min_y / resolution) * resolution;
  const int width = static_cast<int>(std::floor((max_x - origin_x) / resolution)) + 1;
  const int height = static_cast<int>(std::floor((max_y - origin_y) / resolution)) + 1;

  MergedGrid merged{
    std::vector<int8_t>(static_cast<size_t>(width) * height, UNKNOWN_CELL),
    width, height, origin_x, origin_y};
  for (const PlacedGrid & grid : grids) {
    for_each_known_cell(
      grid, [&](double x, double y, int8_t value) {
        const int column = static_cast<int>(std::floor((x - origin_x) / resolution));
        const int row = static_cast<int>(std::floor((y - origin_y) / resolution));
        int8_t & cell = merged.cells[static_cast<size_t>(row) * width + column];
        cell = std::max(cell, value);
      });
    if (grid.yaw == 0.0) {
      continue;
    }
    const double cos_yaw = std::cos(grid.yaw);
    const double sin_yaw = std::sin(grid.yaw);
    for (int row = 0; row < height; ++row) {
      for (int column = 0; column < width; ++column) {
        int8_t & cell = merged.cells[static_cast<size_t>(row) * width + column];
        cell = std::max(
          cell, cell_under(
            grid, cos_yaw, sin_yaw,
            origin_x + (column + 0.5) * resolution, origin_y + (row + 0.5) * resolution));
      }
    }
  }
  return merged;
}
}  // namespace go2_nav
