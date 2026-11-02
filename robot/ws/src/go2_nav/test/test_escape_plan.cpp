// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/footprint.hpp>

#include "go2_nav/escape_plan.hpp"

using geometry_msgs::msg::Twist;
using go2_nav::BodyCheck;
using go2_nav::clearance;
using go2_nav::escape_motions;
using go2_nav::inscribed;
using go2_nav::MotionLimits;
using go2_nav::Pose2D;
using go2_nav::View;
using nav2_costmap_2d::Costmap2D;

namespace
{
constexpr double PI = 3.141592653589793;
constexpr MotionLimits LIMITS{0.30, 0.10, 0.04, 0.2};
constexpr MotionLimits NO_STEPS{0.30, 0.10, 0.0, 0.2};
constexpr double FLOOR = 0.05;
constexpr double REACH = 1.0;

// The Go2's 0.70 x 0.31 m body.
nav2_costmap_2d::Footprint go2()
{
  nav2_costmap_2d::Footprint footprint;
  nav2_costmap_2d::makeFootprintFromString(
    "[[0.35, 0.155], [0.35, -0.155], [-0.35, -0.155], [-0.35, 0.155]]", footprint);
  return footprint;
}

// 5 x 5 m of free space in 5 cm cells, from (0, 0).
std::shared_ptr<Costmap2D> open_costmap()
{
  return std::make_shared<Costmap2D>(100, 100, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
}

void lethal(Costmap2D & costmap, unsigned int i, unsigned int j)
{
  costmap.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
}

// A wall along x, its cells' centres at y = 2.525.
std::shared_ptr<Costmap2D> wall_costmap()
{
  auto costmap = open_costmap();
  for (unsigned int i = 0; i < 100; ++i) {
    lethal(*costmap, i, 50);
  }
  return costmap;
}

// The robot's centre `gap` from the wall's cells.
Pose2D from_wall(double gap, double yaw)
{
  return Pose2D{2.5, 2.525 - gap, yaw};
}

std::vector<View> one(std::shared_ptr<Costmap2D> costmap, const Pose2D & pose)
{
  return {View{std::move(costmap), pose}};
}

std::vector<Twist> plan(const std::vector<View> & views, const MotionLimits & limits = LIMITS)
{
  return escape_motions(views, BodyCheck(views, go2(), FLOOR), limits, REACH);
}
}  // namespace

TEST(Clearance, is_the_reach_with_nothing_near)
{
  EXPECT_DOUBLE_EQ(clearance(*open_costmap(), 2.5, 2.5, REACH), REACH);
}

TEST(Clearance, is_the_distance_to_the_nearest_lethal_cell_centre)
{
  auto costmap = open_costmap();
  lethal(*costmap, 60, 50);
  lethal(*costmap, 70, 50);
  EXPECT_NEAR(clearance(*costmap, 2.525, 2.525, REACH), 0.5, 1e-9);
}

TEST(Inscribed, is_an_inscribed_or_lethal_cell_under_the_robot_but_not_an_unknown_one)
{
  auto costmap = open_costmap();
  const std::vector<View> views = one(costmap, Pose2D{2.525, 2.525, 0.0});
  EXPECT_FALSE(inscribed(views));
  costmap->setCost(50, 50, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_TRUE(inscribed(views));
  costmap->setCost(50, 50, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_FALSE(inscribed(views));
  costmap->setCost(50, 50, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1);
  EXPECT_FALSE(inscribed(views));
}

TEST(BodyCheck, sees_a_thin_obstacle_midway_along_the_side)
{
  // A one-cell pole 5 cm off the body's left side, half way along it: 0.19 m
  // from the nearest corner and from the middle of the side.
  auto costmap = open_costmap();
  const std::vector<View> views = one(costmap, Pose2D{2.5, 2.5, 0.0});
  const BodyCheck check(views, go2(), FLOOR);
  EXPECT_TRUE(check.clear(views));
  lethal(*costmap, 53, 54);
  EXPECT_FALSE(check.clear(views));
}

TEST(EscapeMotions, back_away_from_a_wall_ahead)
{
  // Its nose 5 cm from the wall.
  const auto motions = plan(one(wall_costmap(), from_wall(0.40, PI / 2)));
  ASSERT_FALSE(motions.empty());
  EXPECT_DOUBLE_EQ(motions.front().linear.x, -0.10);
  EXPECT_DOUBLE_EQ(motions.front().angular.z, 0.0);
}

TEST(EscapeMotions, walk_away_from_a_wall_behind)
{
  const auto motions = plan(one(wall_costmap(), from_wall(0.40, -PI / 2)));
  ASSERT_FALSE(motions.empty());
  EXPECT_DOUBLE_EQ(motions.front().linear.x, 0.10);
  EXPECT_DOUBLE_EQ(motions.front().angular.z, 0.0);
}

TEST(EscapeMotions, step_aside_from_a_wall_alongside)
{
  // The wall on the left, the body's side 8 cm from it: any turn swings an end
  // into it, and straight on gains nothing, so only a step right is left.
  const auto motions = plan(one(wall_costmap(), from_wall(0.23, 0.0)));
  ASSERT_EQ(motions.size(), 1u);
  EXPECT_DOUBLE_EQ(motions.front().linear.x, 0.0);
  EXPECT_DOUBLE_EQ(motions.front().linear.y, -0.04);
  EXPECT_DOUBLE_EQ(motions.front().angular.z, 0.0);
}

TEST(EscapeMotions, never_swing_an_end_into_a_wall)
{
  EXPECT_TRUE(plan(one(wall_costmap(), from_wall(0.23, 0.0)), NO_STEPS).empty());
}

TEST(EscapeMotions, turn_away_from_a_wall_with_room_to_swing)
{
  // The body's side 20 cm from the wall: an end swinging in stays outside the floor.
  const auto motions = plan(one(wall_costmap(), from_wall(0.35, 0.0)), NO_STEPS);
  ASSERT_FALSE(motions.empty());
  EXPECT_LT(motions.front().linear.x * motions.front().angular.z, 0.0);
}

TEST(EscapeMotions, have_nothing_to_gain_in_open_space)
{
  EXPECT_TRUE(plan(one(open_costmap(), Pose2D{2.5, 2.5, 0.0})).empty());
}

TEST(EscapeMotions, find_no_way_out_of_a_tight_box)
{
  // Walls 0.2 m from the centre all round: every candidate comes closer to one.
  auto costmap = open_costmap();
  for (unsigned int k = 46; k <= 54; ++k) {
    lethal(*costmap, k, 46);
    lethal(*costmap, k, 54);
    lethal(*costmap, 46, k);
    lethal(*costmap, 54, k);
  }
  EXPECT_TRUE(plan(one(costmap, Pose2D{2.525, 2.525, 0.3})).empty());
}

TEST(EscapeMotions, heed_a_wall_only_one_costmap_holds)
{
  // The wall too near for the sensors is only in the map: the local costmap,
  // in a frame shifted by (1, 1), shows open space.
  std::vector<View> views = one(wall_costmap(), from_wall(0.40, PI / 2));
  views.push_back(View{open_costmap(), Pose2D{3.5, 3.125, PI / 2}});
  EXPECT_NEAR(clearance(views, REACH), std::hypot(0.40, 0.025), 1e-9);
  const auto motions = plan(views);
  ASSERT_FALSE(motions.empty());
  EXPECT_DOUBLE_EQ(motions.front().linear.x, -0.10);
}
