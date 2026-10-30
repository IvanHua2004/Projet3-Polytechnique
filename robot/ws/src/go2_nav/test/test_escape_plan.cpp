// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <vector>

#include "go2_nav/escape_plan.hpp"

using go2_nav::clearance;
using go2_nav::escape_motion;
using go2_nav::Grid;
using go2_nav::LETHAL;
using go2_nav::Pose2D;
using go2_nav::View;

namespace
{
constexpr double PI = 3.141592653589793;
constexpr double SPEED = 0.10;
constexpr double TURN = 0.2;
constexpr double DISTANCE = 0.30;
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

// The robot's centre 0.175 m from the wall, well inside a 0.35 m radius.
Pose2D near_wall(double yaw)
{
  return Pose2D{2.5, 2.35, yaw};
}

std::vector<View> one(const Grid & grid, const Pose2D & pose)
{
  return {View{grid, pose}};
}

std::optional<go2_nav::Motion> plan(const std::vector<View> & views)
{
  return escape_motion(views, DISTANCE, SPEED, TURN, REACH);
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

TEST(EscapeMotion, backs_away_from_a_wall_ahead)
{
  const auto motion = plan(one(wall_grid(), near_wall(PI / 2)));
  ASSERT_TRUE(motion);
  EXPECT_DOUBLE_EQ(motion->linear, -SPEED);
  EXPECT_DOUBLE_EQ(motion->angular, 0.0);
}

TEST(EscapeMotion, walks_away_from_a_wall_behind)
{
  const auto motion = plan(one(wall_grid(), near_wall(-PI / 2)));
  ASSERT_TRUE(motion);
  EXPECT_DOUBLE_EQ(motion->linear, SPEED);
  EXPECT_DOUBLE_EQ(motion->angular, 0.0);
}

TEST(EscapeMotion, turns_away_from_a_wall_alongside)
{
  // The wall on the robot's left: straight on gains nothing. Forward turning
  // right and backward turning left both leave it, equally.
  const auto motion = plan(one(wall_grid(), near_wall(0.0)));
  ASSERT_TRUE(motion);
  EXPECT_NE(motion->angular, 0.0);
  EXPECT_LT(motion->linear * motion->angular, 0.0);
}

TEST(EscapeMotion, has_nothing_to_gain_in_open_space)
{
  EXPECT_FALSE(plan(one(open_grid(), Pose2D{2.5, 2.5, 0.0})));
}

TEST(EscapeMotion, finds_no_way_out_of_a_tight_box)
{
  // Walls 0.2 m away all round: every candidate comes closer to one of them.
  Grid grid = open_grid();
  for (int k = 46; k <= 54; ++k) {
    lethal(grid, k, 46);
    lethal(grid, k, 54);
    lethal(grid, 46, k);
    lethal(grid, 54, k);
  }
  EXPECT_FALSE(plan(one(grid, Pose2D{2.525, 2.525, 0.3})));
}

TEST(EscapeMotion, heeds_a_wall_only_one_costmap_holds)
{
  // The wall too near for the sensors is only in the map: the local costmap,
  // in a frame shifted by (1, 1), shows open space.
  std::vector<View> views = one(wall_grid(), near_wall(PI / 2));
  views.push_back(View{open_grid(), Pose2D{3.5, 3.35, PI / 2}});
  EXPECT_NEAR(go2_nav::clearance(views, REACH), std::hypot(0.175, 0.025), 1e-9);
  const auto motion = plan(views);
  ASSERT_TRUE(motion);
  EXPECT_DOUBLE_EQ(motion->linear, -SPEED);
}
