// Copyright 2026 INF3995-102
//
// How far a map made by exploring matches the reference map_world made of the
// same world: how much of the floor it covers, and whether its walls sit where
// the reference's do. Free of ROS, so compare_maps and the tests share it.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace go2_nav
{
namespace maps
{
enum class Cell { UNKNOWN, FREE, OCCUPIED };

// What an occupancy value means, with map_server's default thresholds: -1
// unknown, 25 or less free, 65 or more occupied, anything between unknown.
Cell classify(std::int8_t value);

// An occupancy grid as nav_msgs/OccupancyGrid lays it out: row by row from the
// corner at origin, x along a row.
struct Grid
{
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_yaw{0.0};
  int width{0};
  int height{0};
  std::vector<std::int8_t> data;

  // The cell holding (x, y), in the grid's own frame; unknown outside it.
  Cell at(double x, double y) const;
  // The centre of cell (i, j), in the grid's own frame.
  void centre(int i, int j, double & x, double & y) const;
};

// Where a grid's frame sits in the reference's frame.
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
  std::size_t floor_explored{0};    // reference free cells the maps also show free
  std::size_t floor_missed{0};      // reference free cells every map still has unknown
  std::size_t walls_found{0};       // reference walls with a mapped wall within tolerance
  std::size_t mapped_walls{0};      // mapped wall cells, sampled on the reference grid
  std::size_t walls_confirmed{0};   // of those, with a reference wall within tolerance
  double cell_area{0.0};            // square metres per cell

  double ratio(std::size_t part, std::size_t whole) const
  {
    return whole == 0 ? 0.0 : static_cast<double>(part) / static_cast<double>(whole);
  }
};

// Every reference cell against the maps merged. Floor counts as explored when
// any map has it as floor, so one robot's stray mark does not hide what
// another saw; a cell is a mapped wall when any map has one there. Walls
// match within tolerance metres, since two SLAM runs never draw one in the
// same cells.
Comparison compare(const Grid & reference, const std::vector<Placed> & maps, double tolerance);

// The same comparison as a binary PPM picture, north up: white floor both
// have, orange floor the maps missed, black walls both have, red reference
// walls the maps missed, blue mapped walls the reference does not have, grey
// unknown to the reference.
std::string picture(const Grid & reference, const std::vector<Placed> & maps, double tolerance);
}  // namespace maps
}  // namespace go2_nav
