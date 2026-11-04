// Copyright 2026 INF3995-102
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace go2_nav
{
constexpr int8_t UNKNOWN_CELL = -1;

struct PlacedGrid
{
  std::vector<int8_t> cells;
  int width;
  double resolution;
  double x;
  double y;
  double yaw;
};

struct MergedGrid
{
  std::vector<int8_t> cells;
  int width;
  int height;
  double x;
  double y;

  bool operator==(const MergedGrid & other) const;
  bool operator!=(const MergedGrid & other) const;
};

double yaw_of(double x, double y, double z, double w);

PlacedGrid place_grid(
  std::vector<int8_t> cells, int width, double resolution, double origin_x, double origin_y,
  double origin_yaw, double frame_x, double frame_y, double frame_yaw);

std::optional<MergedGrid> merge_grids(const std::vector<PlacedGrid> & grids, double resolution);
}  // namespace go2_nav
