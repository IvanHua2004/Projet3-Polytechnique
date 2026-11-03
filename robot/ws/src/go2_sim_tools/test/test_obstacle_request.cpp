// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "go2_sim_tools/obstacle_request.hpp"
#include "go2_sim_tools/world_geometry.hpp"

namespace bridge = go2_sim_tools::bridge;
using go2_sim_tools::Point;
using go2_sim_tools::Shape;
using go2_sim_tools::avoidance::Sample;

namespace
{
// A 10 x 8 m walled room, empty inside.
go2_sim_tools::World room()
{
  go2_sim_tools::World world;
  world.name = "room";
  world.shapes = {
    Shape::box("wall_north", 0.0, 4.15, 10.6, 0.3, 0.0),
    Shape::box("wall_south", 0.0, -4.15, 10.6, 0.3, 0.0),
    Shape::box("wall_east", 5.15, 0.0, 0.3, 8.0, 0.0),
    Shape::box("wall_west", -5.15, 0.0, 0.3, 8.0, 0.0)};
  world.half_x = 5.3;
  world.half_y = 4.3;
  return world;
}

// One second of a robot walking east from (-2, 0), its body yawed 20 degrees
// off, as a trotting Go2's is.
std::vector<Sample> walking_east()
{
  std::vector<Sample> samples;
  for (int i = 0; i <= 10; ++i) {
    samples.push_back({0.1 * i, -2.0 + 0.025 * i, 0.0, 0.35, 0.25});
  }
  return samples;
}

// A robot standing at the origin, facing north.
std::vector<Sample> standing_north()
{
  return {{0.0, 0.0, 0.0, M_PI / 2, 0.0}, {1.0, 0.0, 0.0, M_PI / 2, 0.0}};
}

bridge::Placement place(const bridge::Request & request, const std::vector<Sample> & robot)
{
  std::vector<Point> robots;
  if (!robot.empty()) {
    robots.emplace_back(robot.back().x, robot.back().y);
  }
  return bridge::place(request, robot, room(), robots, {}, "obstacle_1");
}
}  // namespace

TEST(Place, an_empty_request_drops_a_box_ahead_along_the_direction_of_travel)
{
  const auto placement = place({}, walking_east());
  ASSERT_TRUE(placement.shape) << placement.reason;
  // Near face 1.5 m ahead of (-1.75, 0), so the 0.5 m box's centre is 1.75 m.
  EXPECT_NEAR(placement.shape->x, 0.0, 1e-9);
  EXPECT_NEAR(placement.shape->y, 0.0, 1e-9);
  EXPECT_NEAR(placement.shape->yaw, 0.0, 1e-9);
  EXPECT_EQ(placement.shape->kind, Shape::Kind::BOX);
  EXPECT_DOUBLE_EQ(placement.shape->size_x, 0.5);
  EXPECT_DOUBLE_EQ(placement.height, 1.0);
  EXPECT_EQ(placement.shape->name, "obstacle_1");
}

TEST(Place, a_standing_robot_gets_it_along_its_body)
{
  const auto placement = place({}, standing_north());
  ASSERT_TRUE(placement.shape) << placement.reason;
  EXPECT_NEAR(placement.shape->x, 0.0, 1e-9);
  EXPECT_NEAR(placement.shape->y, 1.75, 1e-9);
}

TEST(Place, lead_offset_shape_and_size_are_taken_as_given)
{
  bridge::Request request;
  request.shape = "cylinder";
  request.size = 0.3;
  request.height = 0.25;
  request.lead = 2.0;
  request.offset = 0.4;
  const auto placement = place(request, walking_east());
  ASSERT_TRUE(placement.shape) << placement.reason;
  EXPECT_EQ(placement.shape->kind, Shape::Kind::CYLINDER);
  EXPECT_DOUBLE_EQ(placement.shape->radius, 0.15);
  EXPECT_DOUBLE_EQ(placement.height, 0.25);
  EXPECT_NEAR(placement.shape->x, -1.75 + 2.0 + 0.15, 1e-9);
  EXPECT_NEAR(placement.shape->y, 0.4, 1e-9);
}

TEST(Place, at_a_point_needs_no_robot)
{
  bridge::Request request;
  request.at_position = true;
  request.x = 2.0;
  request.y = 1.0;
  const auto placement = place(request, {});
  ASSERT_TRUE(placement.shape) << placement.reason;
  EXPECT_DOUBLE_EQ(placement.shape->x, 2.0);
  EXPECT_DOUBLE_EQ(placement.shape->y, 1.0);
  EXPECT_DOUBLE_EQ(placement.shape->yaw, 0.0);
}

TEST(Place, a_wall_refuses_it_unless_forced)
{
  bridge::Request request;
  request.at_position = true;
  request.x = 4.9;
  const auto refused = place(request, {});
  EXPECT_FALSE(refused.shape);
  EXPECT_NE(refused.reason.find("wall_east"), std::string::npos) << refused.reason;
  request.force = true;
  EXPECT_TRUE(place(request, {}).shape);
}

TEST(Place, a_lead_under_keep_away_lands_on_the_robot_unless_forced)
{
  bridge::Request request;
  request.lead = 0.5;
  EXPECT_FALSE(place(request, walking_east()).shape);
  request.force = true;
  EXPECT_TRUE(place(request, walking_east()).shape);
}

TEST(Place, bad_input_is_refused_even_forced)
{
  bridge::Request request;
  request.force = true;
  request.shape = "pyramid";
  EXPECT_FALSE(place(request, walking_east()).shape);
  request.shape = "box";
  request.size = -1.0;
  EXPECT_FALSE(place(request, walking_east()).shape);
  EXPECT_FALSE(place({}, {}).shape);   // in front of a robot with no pose yet
}

TEST(ChooseRobot, by_name_or_the_only_one)
{
  EXPECT_EQ(*bridge::choose_robot("go2_2", {"go2_1", "go2_2"}).first, "go2_2");
  EXPECT_EQ(*bridge::choose_robot("", {"go2_1"}).first, "go2_1");
  EXPECT_EQ(*bridge::choose_robot("", {""}).first, "");
}

TEST(ChooseRobot, refuses_when_it_cannot_tell)
{
  const auto several = bridge::choose_robot("", {"go2_1", "go2_2"});
  EXPECT_FALSE(several.first);
  EXPECT_NE(several.second.find("go2_1, go2_2"), std::string::npos) << several.second;
  EXPECT_FALSE(bridge::choose_robot("go2_3", {"go2_1"}).first);
  EXPECT_FALSE(bridge::choose_robot("", {}).first);
}

TEST(Registry, a_refused_request_uses_no_name)
{
  bridge::Registry registry;
  EXPECT_EQ(registry.candidate(), "obstacle_1");
  // Asked again, as after a refusal: still the same name.
  EXPECT_EQ(registry.candidate(), "obstacle_1");
  registry.add(Shape::box(registry.candidate(), 0.0, 0.0, 0.5, 0.5, 0.0));
  EXPECT_EQ(registry.candidate(), "obstacle_2");
}

TEST(Registry, skipping_names_gazebo_holds_continues_after_the_one_used)
{
  bridge::Registry registry;
  // Gazebo refused obstacle_1 and obstacle_2, left over from a restart.
  EXPECT_EQ(registry.candidate(2), "obstacle_3");
  registry.add(Shape::box("obstacle_3", 0.0, 0.0, 0.5, 0.5, 0.0));
  EXPECT_EQ(registry.candidate(), "obstacle_4");
  registry.forget("obstacle_3");
  EXPECT_EQ(registry.candidate(), "obstacle_4");
}

TEST(Registry, removes_one_by_name_or_all)
{
  bridge::Registry registry;
  registry.add(Shape::box("obstacle_1", 0.0, 0.0, 0.5, 0.5, 0.0));
  registry.add(Shape::box("obstacle_2", 1.0, 0.0, 0.5, 0.5, 0.0));
  EXPECT_EQ(registry.to_remove("obstacle_2").first, (std::vector<std::string>{"obstacle_2"}));
  EXPECT_TRUE(registry.to_remove("obstacle_9").first.empty());
  EXPECT_FALSE(registry.to_remove("obstacle_9").second.empty());
  EXPECT_EQ(registry.to_remove("").first.size(), 2u);
  registry.forget("obstacle_1");
  EXPECT_FALSE(registry.holds("obstacle_1"));
  EXPECT_TRUE(registry.holds("obstacle_2"));
  registry.forget("obstacle_2");
  EXPECT_TRUE(registry.to_remove("").first.empty());
  EXPECT_TRUE(registry.to_remove("").second.empty());
}

TEST(Place, the_color_is_kept_and_an_unknown_one_refused)
{
  bridge::Request request;
  request.color = "green";
  const auto green = place(request, walking_east());
  ASSERT_TRUE(green.shape) << green.reason;
  EXPECT_DOUBLE_EQ(green.color.g, 0.6);
  EXPECT_DOUBLE_EQ(place({}, walking_east()).color.r, go2_sim_tools::avoidance::DEFAULT_COLOR.r);
  request.color = "mauve";
  request.force = true;
  const auto refused = place(request, walking_east());
  EXPECT_FALSE(refused.shape);
  EXPECT_NE(refused.reason.find("mauve"), std::string::npos);
}

TEST(Place, even_forced_it_never_lands_on_a_robot)
{
  bridge::Request request;
  request.at_position = true;
  request.x = -1.9;   // the walking robot ends at (-1.75, 0)
  request.force = true;
  const auto refused = place(request, walking_east());
  EXPECT_FALSE(refused.shape);
  EXPECT_NE(refused.reason.find("on a robot"), std::string::npos) << refused.reason;
  request.x = -1.0;   // 0.5 m from its centre to the box's face
  EXPECT_TRUE(place(request, walking_east()).shape);
}
