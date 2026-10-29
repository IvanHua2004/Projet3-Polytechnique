// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "go2_sim_tools/map_compare.hpp"

namespace maps = go2_sim_tools::maps;

namespace
{
// A 2 x 1 m room at 0.1 m: a wall round the edge, free floor inside.
maps::Grid room()
{
  maps::Grid grid;
  grid.resolution = 0.1;
  grid.width = 20;
  grid.height = 10;
  grid.data.assign(200, 0);
  for (int j = 0; j < 10; ++j) {
    for (int i = 0; i < 20; ++i) {
      if (i == 0 || j == 0 || i == 19 || j == 9) {
        grid.data[j * 20 + i] = 100;
      }
    }
  }
  return grid;
}

// The room with its east half still unknown, as a half-done exploration.
maps::Grid west_half()
{
  maps::Grid grid = room();
  for (int j = 0; j < 10; ++j) {
    for (int i = 10; i < 20; ++i) {
      grid.data[j * 20 + i] = -1;
    }
  }
  return grid;
}
}  // namespace

TEST(Classify, uses_map_servers_thresholds)
{
  EXPECT_EQ(maps::classify(-1), maps::Cell::UNKNOWN);
  EXPECT_EQ(maps::classify(0), maps::Cell::FREE);
  EXPECT_EQ(maps::classify(25), maps::Cell::FREE);
  EXPECT_EQ(maps::classify(50), maps::Cell::UNKNOWN);
  EXPECT_EQ(maps::classify(65), maps::Cell::OCCUPIED);
  EXPECT_EQ(maps::classify(100), maps::Cell::OCCUPIED);
}

TEST(Compare, a_map_identical_to_the_reference_matches_everywhere)
{
  const auto result = maps::compare(room(), {{room(), {}}}, 0.1);
  EXPECT_EQ(result.reference_free, 8u * 18u);
  EXPECT_EQ(result.floor_explored, result.reference_free);
  EXPECT_EQ(result.floor_missed, 0u);
  EXPECT_EQ(result.walls_found, result.reference_walls);
  EXPECT_EQ(result.walls_confirmed, result.mapped_walls);
}

TEST(Compare, half_explored_covers_half_the_floor)
{
  const auto result = maps::compare(room(), {{west_half(), {}}}, 0.1);
  EXPECT_EQ(result.floor_explored, 8u * 9u);
  EXPECT_EQ(result.floor_missed, 8u * 9u);
  EXPECT_NEAR(result.ratio(result.floor_explored, result.reference_free), 0.5, 1e-9);
}

// Two robots, each with its own half, together cover it all.
TEST(Compare, two_maps_together_cover_what_each_covers)
{
  maps::Grid east = room();
  for (int j = 0; j < 10; ++j) {
    for (int i = 0; i < 10; ++i) {
      east.data[j * 20 + i] = -1;
    }
  }
  const auto result = maps::compare(room(), {{west_half(), {}}, {east, {}}}, 0.1);
  EXPECT_EQ(result.floor_explored, result.reference_free);
}

// A robot spawned 0.5 m east has its map frame there: placed at that offset
// it lines up, left at the origin it does not.
TEST(Compare, a_map_from_another_spawn_is_placed_by_its_pose)
{
  maps::Grid shifted = room();
  shifted.origin_x = -0.5;
  const auto placed = maps::compare(room(), {{shifted, {0.5, 0.0, 0.0}}}, 0.1);
  EXPECT_EQ(placed.walls_confirmed, placed.mapped_walls);
  const auto unplaced = maps::compare(room(), {{shifted, {}}}, 0.1);
  EXPECT_LT(unplaced.walls_confirmed, unplaced.mapped_walls);
}

TEST(Compare, a_wall_one_cell_off_matches_within_tolerance_only)
{
  maps::Grid moved = room();
  moved.origin_y = 0.1;   // every wall drawn 0.1 m north
  const auto loose = maps::compare(room(), {{moved, {}}}, 0.1);
  const auto strict = maps::compare(room(), {{moved, {}}}, 0.0);
  EXPECT_GT(loose.ratio(loose.walls_confirmed, loose.mapped_walls), 0.95);
  EXPECT_LT(strict.ratio(strict.walls_confirmed, strict.mapped_walls), 0.8);
}

TEST(Compare, a_phantom_wall_is_not_confirmed)
{
  maps::Grid phantom = room();
  phantom.data[5 * 20 + 10] = 100;   // a mark in the middle of the floor
  const auto result = maps::compare(room(), {{phantom, {}}}, 0.1);
  EXPECT_EQ(result.walls_confirmed + 1, result.mapped_walls);
}

TEST(Picture, is_a_ppm_of_the_reference_size_with_missed_floor_in_orange)
{
  const std::string image = maps::picture(room(), {{west_half(), {}}}, 0.1);
  const std::string header = "P6\n20 10\n255\n";
  ASSERT_EQ(image.substr(0, header.size()), header);
  ASSERT_EQ(image.size(), header.size() + 20u * 10u * 3u);
  // Row 5 from the top is grid row 4; cell 15 is east, unexplored floor.
  const std::size_t east = header.size() + (5 * 20 + 15) * 3;
  EXPECT_EQ(static_cast<unsigned char>(image[east]), 0xff);
  EXPECT_EQ(static_cast<unsigned char>(image[east + 1]), 0xa0);
  const std::size_t west = header.size() + (5 * 20 + 5) * 3;
  EXPECT_EQ(static_cast<unsigned char>(image[west + 1]), 0xff);
}

// One robot's stray mark over floor the other mapped must not lower the
// floor score, though it still counts against walls confirmed.
TEST(Compare, floor_either_robot_mapped_counts_despite_the_others_stray_mark)
{
  maps::Grid stray = room();
  stray.data[5 * 20 + 10] = 100;
  const auto result = maps::compare(room(), {{room(), {}}, {stray, {}}}, 0.1);
  EXPECT_EQ(result.floor_explored, result.reference_free);
  EXPECT_EQ(result.walls_confirmed + 1, result.mapped_walls);
}
