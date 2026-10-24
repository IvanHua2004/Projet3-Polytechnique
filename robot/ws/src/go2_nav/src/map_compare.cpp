// Copyright 2026 INF3995-102
#include "go2_nav/map_compare.hpp"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace go2_nav
{
namespace maps
{
Cell classify(std::int8_t value)
{
  if (value < 0) {
    return Cell::UNKNOWN;
  }
  if (value <= 25) {
    return Cell::FREE;
  }
  return value >= 65 ? Cell::OCCUPIED : Cell::UNKNOWN;
}

Cell Grid::at(double x, double y) const
{
  const double dx = x - origin_x;
  const double dy = y - origin_y;
  const double along = dx * std::cos(origin_yaw) + dy * std::sin(origin_yaw);
  const double across = -dx * std::sin(origin_yaw) + dy * std::cos(origin_yaw);
  const int i = static_cast<int>(std::floor(along / resolution));
  const int j = static_cast<int>(std::floor(across / resolution));
  if (i < 0 || j < 0 || i >= width || j >= height) {
    return Cell::UNKNOWN;
  }
  return classify(data[static_cast<std::size_t>(j) * width + i]);
}

void Grid::centre(int i, int j, double & x, double & y) const
{
  const double along = (i + 0.5) * resolution;
  const double across = (j + 0.5) * resolution;
  x = origin_x + along * std::cos(origin_yaw) - across * std::sin(origin_yaw);
  y = origin_y + along * std::sin(origin_yaw) + across * std::cos(origin_yaw);
}

namespace
{
// The reference and the merged maps, cell for cell on the reference grid.
struct Layers
{
  std::vector<Cell> reference;
  std::vector<Cell> mapped;      // a wall if any map has one there
  std::vector<bool> seen_free;   // floor if any map has floor there
};

Layers layers(const Grid & reference, const std::vector<Placed> & maps)
{
  Layers result;
  const std::size_t cells = static_cast<std::size_t>(reference.width) * reference.height;
  result.reference.resize(cells);
  result.mapped.resize(cells, Cell::UNKNOWN);
  result.seen_free.resize(cells, false);
  for (int j = 0; j < reference.height; ++j) {
    for (int i = 0; i < reference.width; ++i) {
      const std::size_t index = static_cast<std::size_t>(j) * reference.width + i;
      result.reference[index] = classify(reference.data[index]);
      double x = 0.0;
      double y = 0.0;
      reference.centre(i, j, x, y);
      for (const Placed & map : maps) {
        // Into the map's own frame.
        const double dx = x - map.pose.x;
        const double dy = y - map.pose.y;
        const Cell cell = map.grid.at(
          dx * std::cos(map.pose.yaw) + dy * std::sin(map.pose.yaw),
          -dx * std::sin(map.pose.yaw) + dy * std::cos(map.pose.yaw));
        if (cell == Cell::OCCUPIED) {
          result.mapped[index] = Cell::OCCUPIED;
        } else if (cell == Cell::FREE) {
          result.seen_free[index] = true;
          if (result.mapped[index] == Cell::UNKNOWN) {
            result.mapped[index] = Cell::FREE;
          }
        }
      }
    }
  }
  return result;
}

// Whether layer has a wall within radius cells of (i, j).
bool wall_near(const std::vector<Cell> & layer, const Grid & grid, int i, int j, int radius)
{
  for (int dj = -radius; dj <= radius; ++dj) {
    for (int di = -radius; di <= radius; ++di) {
      const int ni = i + di;
      const int nj = j + dj;
      if (di * di + dj * dj > radius * radius || ni < 0 || nj < 0 || ni >= grid.width ||
        nj >= grid.height)
      {
        continue;
      }
      if (layer[static_cast<std::size_t>(nj) * grid.width + ni] == Cell::OCCUPIED) {
        return true;
      }
    }
  }
  return false;
}

int radius_cells(const Grid & grid, double tolerance)
{
  return static_cast<int>(std::ceil(tolerance / grid.resolution - 1e-9));
}
}  // namespace

Comparison compare(const Grid & reference, const std::vector<Placed> & maps, double tolerance)
{
  const Layers both = layers(reference, maps);
  const int radius = radius_cells(reference, tolerance);
  Comparison result;
  result.cell_area = reference.resolution * reference.resolution;
  for (int j = 0; j < reference.height; ++j) {
    for (int i = 0; i < reference.width; ++i) {
      const std::size_t index = static_cast<std::size_t>(j) * reference.width + i;
      const Cell ours = both.reference[index];
      const Cell theirs = both.mapped[index];
      if (ours == Cell::FREE) {
        // Floor any robot mapped counts, even where another drew a wall.
        ++result.reference_free;
        result.floor_explored += both.seen_free[index];
        result.floor_missed += theirs == Cell::UNKNOWN;
      } else if (ours == Cell::OCCUPIED) {
        ++result.reference_walls;
        result.walls_found += wall_near(both.mapped, reference, i, j, radius);
      }
      if (theirs == Cell::OCCUPIED) {
        ++result.mapped_walls;
        result.walls_confirmed += wall_near(both.reference, reference, i, j, radius);
      }
    }
  }
  return result;
}

std::string picture(const Grid & reference, const std::vector<Placed> & maps, double tolerance)
{
  const Layers both = layers(reference, maps);
  const int radius = radius_cells(reference, tolerance);
  std::string image = "P6\n" + std::to_string(reference.width) + " " +
    std::to_string(reference.height) + "\n255\n";
  // Image rows run top down, grid rows bottom up.
  for (int j = reference.height - 1; j >= 0; --j) {
    for (int i = 0; i < reference.width; ++i) {
      const std::size_t index = static_cast<std::size_t>(j) * reference.width + i;
      const Cell ours = both.reference[index];
      const Cell theirs = both.mapped[index];
      // Grey: unknown to the reference.
      std::string rgb = "\xcd\xcd\xcd";
      if (theirs == Cell::OCCUPIED && !wall_near(both.reference, reference, i, j, radius)) {
        rgb = "\x28\x5a\xe6";   // blue: a wall only the maps have
      } else if (ours == Cell::OCCUPIED) {
        // black: a wall both have; red: one the maps missed
        rgb = wall_near(both.mapped, reference, i, j, radius) ? std::string(3, '\0') :
          std::string("\xc8\0\0", 3);
      } else if (ours == Cell::FREE) {
        // white: floor both have; orange: floor the maps missed
        rgb = theirs == Cell::UNKNOWN ? "\xff\xa0\x28" : "\xff\xff\xff";
      }
      image += rgb;
    }
  }
  return image;
}
}  // namespace maps
}  // namespace go2_nav
