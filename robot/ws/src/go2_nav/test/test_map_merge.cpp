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
