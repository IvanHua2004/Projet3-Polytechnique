// Copyright 2026 INF3995-102
//
// How far a map made by exploring matches the reference map_world made of the
// same world: how much of the floor it covers, and whether its walls sit where
// the reference's do. Free of ROS, so compare_maps and the tests share it.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace go2_sim_tools
{
namespace maps
{
enum class Cell { UNKNOWN, FREE, OCCUPIED };


Cell classify(std::int8_t value);

struct Grid
{
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_yaw{0.0};
  int width{0};
  int height{0};
  std::vector<std::int8_t> data;

  Cell at(double x, double y) const;

  void centre(int i, int j, double & x, double & y) const;
};

struct Pose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Placed
{
  Grid grid;
  Pose pose;
};

struct Comparison
{
  std::size_t reference_free{0};
  std::size_t reference_walls{0};
  std::size_t floor_explored{0};
  std::size_t floor_missed{0};
  std::size_t walls_found{0};
  std::size_t mapped_walls{0};
  std::size_t walls_confirmed{0};
  double cell_area{0.0};

  double ratio(std::size_t part, std::size_t whole) const
  {
    return whole == 0 ? 0.0 : static_cast<double>(part) / static_cast<double>(whole);
  }
};

Comparison compare(const Grid & reference, const std::vector<Placed> & maps, double tolerance);

std::string picture(const Grid & reference, const std::vector<Placed> & maps, double tolerance);
}  // namespace maps
}  // namespace go2_sim_tools
