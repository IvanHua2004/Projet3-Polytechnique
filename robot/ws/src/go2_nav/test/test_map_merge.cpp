// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "go2_nav/map_merge.hpp"

namespace
{
using go2_nav::merge_grids;
using go2_nav::PlacedGrid;
using Cells = std::vector<int8_t>;

constexpr int8_t FREE = 0;
constexpr int8_t OCCUPIED = 100;
constexpr int8_t UNKNOWN = go2_nav::UNKNOWN_CELL;

PlacedGrid grid(Cells cells, int width, double x = 0.0, double y = 0.0, double yaw = 0.0)
{
  return PlacedGrid{cells, width, 1.0, x, y, yaw};
}
}  // namespace

TEST(MergeGrids, a_single_map_comes_out_unchanged)
{
  const auto merged = merge_grids({grid({FREE, OCCUPIED, FREE, FREE}, 2)}, 1.0);
  ASSERT_TRUE(merged);
  EXPECT_EQ(merged->cells, (Cells{FREE, OCCUPIED, FREE, FREE}));
  EXPECT_EQ(merged->width, 2);
  EXPECT_EQ(merged->height, 2);
  EXPECT_DOUBLE_EQ(merged->x, 0.0);
  EXPECT_DOUBLE_EQ(merged->y, 0.0);
}

TEST(MergeGrids, two_maps_side_by_side_are_joined)
{
  const auto merged = merge_grids({grid({FREE}, 1), grid({OCCUPIED}, 1, 2.0)}, 1.0);
  ASSERT_TRUE(merged);
  EXPECT_EQ(merged->cells, (Cells{FREE, UNKNOWN, OCCUPIED}));
}

TEST(MergeGrids, a_wall_seen_by_one_robot_wins_over_free_space)
{
  const auto merged = merge_grids({grid({FREE}, 1), grid({OCCUPIED}, 1)}, 1.0);
  ASSERT_TRUE(merged);
  EXPECT_EQ(merged->cells, Cells{OCCUPIED});
}

TEST(MergeGrids, free_space_seen_by_one_robot_wins_over_unknown)
{
  const auto merged = merge_grids({grid({UNKNOWN, FREE}, 2), grid({FREE, UNKNOWN}, 2)}, 1.0);
  ASSERT_TRUE(merged);
  EXPECT_EQ(merged->cells, (Cells{FREE, FREE}));
}

TEST(MergeGrids, a_map_turned_a_quarter_turn_is_rotated)
{
  const auto merged = merge_grids({grid({FREE, OCCUPIED}, 2, 0.0, 0.0, M_PI / 2)}, 1.0);
  ASSERT_TRUE(merged);
  EXPECT_EQ(merged->width, 1);
  EXPECT_EQ(merged->height, 2);
  EXPECT_EQ(merged->cells, (Cells{FREE, OCCUPIED}));
}

TEST(MergeGrids, the_merged_map_starts_at_the_lowest_known_cell)
{
  const auto merged = merge_grids({grid({FREE}, 1, -3.0, 2.0)}, 1.0);
  ASSERT_TRUE(merged);
  EXPECT_DOUBLE_EQ(merged->x, -3.0);
  EXPECT_DOUBLE_EQ(merged->y, 2.0);
}

TEST(MergeGrids, nothing_comes_out_before_any_cell_is_known)
{
  EXPECT_FALSE(merge_grids({grid({UNKNOWN}, 1)}, 1.0));
  EXPECT_FALSE(merge_grids({}, 1.0));
}

TEST(MergedGrid, the_same_map_merged_twice_is_recognised)
{
  EXPECT_EQ(
    merge_grids({grid({FREE, OCCUPIED}, 2)}, 1.0),
    merge_grids({grid({FREE, OCCUPIED}, 2)}, 1.0));
}

TEST(MergedGrid, a_map_with_a_new_cell_is_different)
{
  EXPECT_NE(
    merge_grids({grid({FREE, UNKNOWN}, 2)}, 1.0),
    merge_grids({grid({FREE, FREE}, 2)}, 1.0));
}

TEST(MergedGrid, a_map_that_moved_is_different)
{
  EXPECT_NE(
    merge_grids({grid({FREE}, 1)}, 1.0),
    merge_grids({grid({FREE}, 1, 1.0)}, 1.0));
}

TEST(PlaceGrid, the_map_origin_turns_and_shifts_with_its_frame)
{
  const PlacedGrid placed = go2_nav::place_grid(
    {FREE}, 1, 0.05, 1.0, 0.0, 0.25, 2.5, -1.0, M_PI / 2);
  EXPECT_NEAR(placed.x, 2.5, 1e-9);
  EXPECT_NEAR(placed.y, 0.0, 1e-9);
  EXPECT_NEAR(placed.yaw, M_PI / 2 + 0.25, 1e-9);
}

TEST(YawOf, reads_the_heading_from_a_quaternion)
{
  EXPECT_NEAR(go2_nav::yaw_of(0.0, 0.0, 0.0, 1.0), 0.0, 1e-9);
  EXPECT_NEAR(go2_nav::yaw_of(0.0, 0.0, std::sqrt(0.5), std::sqrt(0.5)), M_PI / 2, 1e-9);
}

namespace
{
constexpr double TURN = M_PI / 6;
constexpr int SIDE = 40;

bool inside_source(double x, double y, double margin)
{
  const double local_x = std::cos(TURN) * x + std::sin(TURN) * y;
  const double local_y = -std::sin(TURN) * x + std::cos(TURN) * y;
  return local_x > margin && local_x < SIDE - margin && local_y > margin && local_y < SIDE - margin;
}

int8_t cell_at(const go2_nav::MergedGrid & merged, double x, double y)
{
  const int column = static_cast<int>(std::floor(x - merged.x));
  const int row = static_cast<int>(std::floor(y - merged.y));
  return merged.cells[static_cast<size_t>(row) * merged.width + column];
}
}  // namespace

TEST(MergeGrids, a_map_turned_at_any_angle_keeps_no_holes)
{
  const auto merged = merge_grids({grid(Cells(SIDE * SIDE, FREE), SIDE, 0.0, 0.0, TURN)}, 1.0);
  ASSERT_TRUE(merged);
  int holes = 0;
  for (int row = 0; row < merged->height; ++row) {
    for (int column = 0; column < merged->width; ++column) {
      const double x = merged->x + column + 0.5;
      const double y = merged->y + row + 0.5;
      if (inside_source(x, y, 1.0) && cell_at(*merged, x, y) == UNKNOWN) {
        ++holes;
      }
    }
  }
  EXPECT_EQ(holes, 0);
}

TEST(MergeGrids, a_wall_in_a_turned_map_loses_no_cell)
{
  Cells cells(SIDE * SIDE, FREE);
  for (int column = 0; column < SIDE; ++column) {
    cells[20 * SIDE + column] = OCCUPIED;
  }
  const auto merged = merge_grids({grid(cells, SIDE, 0.0, 0.0, TURN)}, 1.0);
  ASSERT_TRUE(merged);
  for (int column = 0; column < SIDE; ++column) {
    const double local_x = column + 0.5;
    const double local_y = 20.5;
    const double x = std::cos(TURN) * local_x - std::sin(TURN) * local_y;
    const double y = std::sin(TURN) * local_x + std::cos(TURN) * local_y;
    EXPECT_EQ(cell_at(*merged, x, y), OCCUPIED) << "wall cell " << column;
  }
}
