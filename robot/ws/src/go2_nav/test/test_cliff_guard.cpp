// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "go2_nav/cliff_guard.hpp"

using go2_nav::EdgeMemory;
using go2_nav::GroundReach;
using go2_nav::GuardParameters;
using go2_nav::Point;
using go2_nav::Pose2;
using go2_nav::Velocity;

namespace
{
// An edge across the way: points 2 cm apart from (x, -1) to (x, 1).
std::vector<Point> edge_across(double x)
{
  std::vector<Point> points;
  for (double y = -1.0; y <= 1.0; y += 0.02) {
    points.emplace_back(x, y);
  }
  return points;
}

// An edge along the way, to the robot's left: from (0, y) to (2, y).
std::vector<Point> edge_along(double y)
{
  std::vector<Point> points;
  for (double x = 0.0; x <= 2.0; x += 0.02) {
    points.emplace_back(x, y);
  }
  return points;
}

// What the camera's 160 columns vouch for when each has seen unbroken ground
// out to run: a fan 85 degrees wide about the direction it faces.
std::vector<GroundReach> fan(double facing, double run, double half_width = 0.74)
{
  std::vector<GroundReach> ground;
  for (double azimuth = facing - half_width; azimuth <= facing + half_width; azimuth += 0.0093) {
    ground.push_back({azimuth, run});
  }
  return ground;
}

const Velocity FORWARD{0.25, 0.0, 0.0};

// For the tests that are about something else than confirming an edge.
GuardParameters at_first_sight()
{
  GuardParameters p;
  p.confirm_looks = 1;
  return p;
}
}  // namespace

TEST(EdgeAhead, a_command_toward_an_edge_is_caught_with_its_distance)
{
  const auto ahead = go2_nav::edge_ahead(Pose2{}, FORWARD, edge_across(0.8), GuardParameters{});
  ASSERT_TRUE(ahead.has_value());
  EXPECT_NEAR(*ahead, 0.8, 1e-9);
}

TEST(EdgeAhead, an_edge_past_the_stop_distance_lets_the_robot_come)
{
  EXPECT_FALSE(go2_nav::edge_ahead(Pose2{}, FORWARD, edge_across(1.0), GuardParameters{}));
}

// With the edge 0.5 m ahead: never held there with no way out.
TEST(EdgeAhead, turning_and_walking_away_are_let_through)
{
  const std::vector<Point> edges = edge_across(0.5);
  const GuardParameters p;
  EXPECT_TRUE(go2_nav::edge_ahead(Pose2{}, FORWARD, edges, p));
  EXPECT_FALSE(go2_nav::edge_ahead(Pose2{}, Velocity{0.0, 0.0, 0.45}, edges, p));
  EXPECT_FALSE(go2_nav::edge_ahead(Pose2{}, Velocity{-0.1, 0.0, 0.0}, edges, p));
  EXPECT_FALSE(go2_nav::edge_ahead(Pose2{}, Velocity{-0.1, 0.0, 0.3}, edges, p));
}

// The camera does not look behind or sideways: the memory does.
TEST(EdgeAhead, backing_or_stepping_sideways_into_an_edge_is_caught)
{
  const GuardParameters p;
  EXPECT_TRUE(go2_nav::edge_ahead(Pose2{}, Velocity{-0.1, 0.0, 0.0}, edge_across(-0.6), p));
  EXPECT_TRUE(go2_nav::edge_ahead(Pose2{}, Velocity{0.0, 0.04, 0.0}, edge_along(0.6), p));
  EXPECT_FALSE(go2_nav::edge_ahead(Pose2{}, Velocity{0.0, -0.04, 0.0}, edge_along(0.6), p));
}

TEST(EdgeAhead, walking_along_an_edge_outside_the_lane_is_let_through)
{
  const GuardParameters p;
  EXPECT_FALSE(go2_nav::edge_ahead(Pose2{}, FORWARD, edge_along(0.6), p));
  EXPECT_TRUE(go2_nav::edge_ahead(Pose2{}, FORWARD, edge_along(0.3), p));
}

// Edges are in the odometry frame, the command in the robot's.
TEST(EdgeAhead, the_lane_turns_with_the_robot)
{
  const GuardParameters p;
  const std::vector<Point> north{{2.0, 3.7}, {2.02, 3.7}, {1.98, 3.7}};
  const Pose2 facing_north{2.0, 3.0, M_PI / 2};
  const Pose2 facing_east{2.0, 3.0, 0.0};
  EXPECT_TRUE(go2_nav::edge_ahead(facing_north, FORWARD, north, p));
  EXPECT_FALSE(go2_nav::edge_ahead(facing_east, FORWARD, north, p));
  EXPECT_TRUE(go2_nav::edge_ahead(facing_east, Velocity{0.0, 0.04, 0.0}, north, p));
}

TEST(EdgeAhead, a_command_too_slow_to_move_heads_nowhere)
{
  EXPECT_FALSE(
    go2_nav::edge_ahead(
      Pose2{}, Velocity{0.001, 0.0, 0.0}, edge_across(0.5), GuardParameters{}));
}

TEST(Halted, keeps_the_turn_and_drops_the_rest)
{
  const Velocity out = go2_nav::halted(Velocity{0.25, -0.04, 0.3});
  EXPECT_EQ(out.x, 0.0);
  EXPECT_EQ(out.y, 0.0);
  EXPECT_EQ(out.yaw, 0.3);
}

TEST(EdgeMemory, remembers_edges_once_each)
{
  EdgeMemory memory{at_first_sight()};
  EXPECT_TRUE(memory.empty());
  memory.update({{1.01, 0.01}, {1.02, 0.02}, {1.2, 0.5}}, {0.28, 0.0}, {}, {0.0, 0.0});
  // The first two share a 5 cm cell.
  EXPECT_EQ(memory.edges().size(), 2u);
  memory.update({{1.01, 0.01}}, {0.28, 0.0}, {}, {0.0, 0.0});
  EXPECT_EQ(memory.edges().size(), 2u);
}

// Turned away from the edge, the camera sees none of it: it is still there.
TEST(EdgeMemory, keeps_an_edge_the_camera_no_longer_sees)
{
  EdgeMemory memory{at_first_sight()};
  memory.update(edge_across(0.8), {0.28, 0.0}, {}, {0.0, 0.0});
  const std::size_t before = memory.edges().size();
  ASSERT_GT(before, 0u);
  // Looking north now, at whole ground.
  memory.update({}, {0.0, 0.28}, fan(M_PI / 2, 2.5), {0.0, 0.0});
  EXPECT_EQ(memory.edges().size(), before);
  EXPECT_TRUE(go2_nav::edge_ahead(Pose2{}, FORWARD, memory.edges(), GuardParameters{}));
}

TEST(EdgeMemory, forgets_an_edge_the_robot_has_left_behind)
{
  EdgeMemory memory{at_first_sight()};
  memory.update(edge_across(0.9), {0.28, 0.0}, {}, {0.0, 0.0});
  memory.update({}, {-2.5, 0.0}, {}, {-2.8, 0.0});
  EXPECT_TRUE(memory.empty());
}

// A look that sees whole ground where an edge was remembered clears it: a
// false alarm, or odometry that has drifted since.
TEST(EdgeMemory, forgets_an_edge_that_ground_is_later_seen_over)
{
  EdgeMemory memory{at_first_sight()};
  const Point camera{0.28, 0.0};
  memory.update({{1.0, 0.0}}, camera, {}, {0.0, 0.0});
  // Looking at it and seeing ground to just short of it, as at a real edge:
  // kept.
  memory.update({}, camera, fan(0.0, 0.70), {0.0, 0.0});
  EXPECT_FALSE(memory.empty());
  // Ground seen far out, but by columns looking 30 degrees and more to the
  // left of it: kept.
  memory.update({}, camera, fan(1.0, 2.5, 0.48), {0.0, 0.0});
  EXPECT_FALSE(memory.empty());
  // Ground seen 2.5 m out, straight over it: gone.
  memory.update({}, camera, fan(0.0, 2.5), {0.0, 0.0});
  EXPECT_TRUE(memory.empty());
}

// A stumble shows a drop for a look or two; a ledge stays.
TEST(EdgeMemory, remembers_an_edge_only_once_several_looks_in_a_row_agree)
{
  EdgeMemory memory{GuardParameters{}};
  const Point camera{0.28, 0.0};
  memory.update({{1.0, 0.0}}, camera, {}, {0.0, 0.0});
  memory.update({{1.0, 0.0}}, camera, {}, {0.0, 0.0});
  EXPECT_TRUE(memory.empty());
  // A look without it: the count starts over.
  memory.update({}, camera, {}, {0.0, 0.0});
  memory.update({{1.0, 0.0}}, camera, {}, {0.0, 0.0});
  memory.update({{1.0, 0.0}}, camera, {}, {0.0, 0.0});
  EXPECT_TRUE(memory.empty());
  // The third in a row, a few centimetres off as the robot walks.
  memory.update({{1.03, 0.02}}, camera, {}, {0.0, 0.0});
  EXPECT_FALSE(memory.empty());
}
