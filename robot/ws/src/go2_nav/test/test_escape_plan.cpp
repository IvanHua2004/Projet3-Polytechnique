// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "go2_nav/escape_plan.hpp"

using go2_nav::Body;
using go2_nav::clearance;
using go2_nav::escape_motions;
using go2_nav::Grid;
using go2_nav::LETHAL;
using go2_nav::Motion;
using go2_nav::MotionLimits;
using go2_nav::Pose2D;
using go2_nav::View;

namespace
{
constexpr double PI = 3.141592653589793;
constexpr Body GO2{0.70, 0.31};
constexpr MotionLimits LIMITS{0.30, 0.10, 0.04, 0.2};
constexpr MotionLimits NO_STEPS{0.30, 0.10, 0.0, 0.2};
constexpr double FLOOR = 0.05;
constexpr double REACH = 1.0;

// 5 x 5 m of free space in 5 cm cells, from (0, 0).
Grid open_grid()
{
  Grid grid;
  grid.width = 100;
  grid.height = 100;
  grid.resolution = 0.05;
  grid.cost.assign(100 * 100, 0);
  return grid;
}

void lethal(Grid & grid, int i, int j)
{
  grid.cost[static_cast<size_t>(j) * grid.width + static_cast<size_t>(i)] = LETHAL;
}

// A wall along x, its cells' centres at y = 2.525.
Grid wall_grid()
{
  Grid grid = open_grid();
  for (int i = 0; i < 100; ++i) {
    lethal(grid, i, 50);
  }
  return grid;
}

// The robot's centre `gap` from the wall's cells.
Pose2D from_wall(double gap, double yaw)
{
  return Pose2D{2.5, 2.525 - gap, yaw};
}

std::vector<View> one(const Grid & grid, const Pose2D & pose)
{
  return {View{grid, pose}};
}

std::vector<Motion> plan(const std::vector<View> & views, const MotionLimits & limits = LIMITS)
{
  return escape_motions(views, GO2, limits, FLOOR, REACH);
}
}  // namespace

TEST(Clearance, is_the_reach_with_nothing_near)
{
  EXPECT_DOUBLE_EQ(clearance(open_grid(), 2.5, 2.5, REACH), REACH);
}

TEST(Clearance, is_the_distance_to_the_nearest_lethal_cell_centre)
{
  Grid grid = open_grid();
  lethal(grid, 60, 50);
  lethal(grid, 70, 50);
  EXPECT_NEAR(clearance(grid, 2.525, 2.525, REACH), 0.5, 1e-9);
}

TEST(EscapeMotions, back_away_from_a_wall_ahead)
{
  // Its nose 5 cm from the wall.
  const auto motions = plan(one(wall_grid(), from_wall(0.40, PI / 2)));
  ASSERT_FALSE(motions.empty());
  EXPECT_DOUBLE_EQ(motions.front().linear, -0.10);
  EXPECT_DOUBLE_EQ(motions.front().angular, 0.0);
}

TEST(EscapeMotions, walk_away_from_a_wall_behind)
{
  const auto motions = plan(one(wall_grid(), from_wall(0.40, -PI / 2)));
  ASSERT_FALSE(motions.empty());
  EXPECT_DOUBLE_EQ(motions.front().linear, 0.10);
  EXPECT_DOUBLE_EQ(motions.front().angular, 0.0);
}

TEST(EscapeMotions, step_aside_from_a_wall_alongside)
{
  // The wall on the left, the body's side 8 cm from it: any turn swings an end
  // into it, and straight on gains nothing, so only a step right is left.
  const auto motions = plan(one(wall_grid(), from_wall(0.23, 0.0)));
  ASSERT_EQ(motions.size(), 1u);
  EXPECT_DOUBLE_EQ(motions.front().linear, 0.0);
  EXPECT_DOUBLE_EQ(motions.front().lateral, -0.04);
  EXPECT_DOUBLE_EQ(motions.front().angular, 0.0);
}

TEST(EscapeMotions, never_swing_an_end_into_a_wall)
{
  EXPECT_TRUE(plan(one(wall_grid(), from_wall(0.23, 0.0)), NO_STEPS).empty());
}

TEST(EscapeMotions, turn_away_from_a_wall_with_room_to_swing)
{
  // The body's side 15 cm from the wall: an end may swing in to the floor.
  const auto motions = plan(one(wall_grid(), from_wall(0.30, 0.0)), NO_STEPS);
  ASSERT_FALSE(motions.empty());
  EXPECT_LT(motions.front().linear * motions.front().angular, 0.0);
}

TEST(EscapeMotions, have_nothing_to_gain_in_open_space)
{
  EXPECT_TRUE(plan(one(open_grid(), Pose2D{2.5, 2.5, 0.0})).empty());
}

TEST(EscapeMotions, find_no_way_out_of_a_tight_box)
{
  // Walls 0.2 m from the centre all round: every candidate comes closer to one.
  Grid grid = open_grid();
  for (int k = 46; k <= 54; ++k) {
    lethal(grid, k, 46);
    lethal(grid, k, 54);
    lethal(grid, 46, k);
    lethal(grid, 54, k);
  }
  EXPECT_TRUE(plan(one(grid, Pose2D{2.525, 2.525, 0.3})).empty());
}

TEST(EscapeMotions, heed_a_wall_only_one_costmap_holds)
{
  // The wall too near for the sensors is only in the map: the local costmap,
  // in a frame shifted by (1, 1), shows open space.
  std::vector<View> views = one(wall_grid(), from_wall(0.40, PI / 2));
  views.push_back(View{open_grid(), Pose2D{3.5, 3.125, PI / 2}});
  EXPECT_NEAR(clearance(views, REACH), std::hypot(0.40, 0.025), 1e-9);
  const auto motions = plan(views);
  ASSERT_FALSE(motions.empty());
  EXPECT_DOUBLE_EQ(motions.front().linear, -0.10);
}
