// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>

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
  EXPECT_NE(refused.reason.find("sur un robot"), std::string::npos) << refused.reason;
  request.x = -1.0;   // 0.5 m from its centre to the box's face
  EXPECT_TRUE(place(request, walking_east()).shape);
}

TEST(PanelObstacle, the_two_models_and_their_renamed_repeats)
{
  const auto box = bridge::panel_obstacle("obstacle_box", 1.0, 2.0, 0.3);
  ASSERT_TRUE(box);
  EXPECT_EQ(box->kind, Shape::Kind::BOX);
  EXPECT_DOUBLE_EQ(box->size_x, bridge::DEFAULT_SIZE);
  EXPECT_DOUBLE_EQ(box->x, 1.0);
  EXPECT_DOUBLE_EQ(box->yaw, 0.3);
  EXPECT_TRUE(bridge::panel_obstacle("obstacle_box_12", 0.0, 0.0, 0.0));
  const auto cylinder = bridge::panel_obstacle("obstacle_cylinder_0", 1.0, 2.0, 0.0);
  ASSERT_TRUE(cylinder);
  EXPECT_EQ(cylinder->kind, Shape::Kind::CYLINDER);
  EXPECT_DOUBLE_EQ(cylinder->radius, bridge::DEFAULT_SIZE / 2);
}

// Gazebo's poses cover every entity: the bridge's own obstacles, the robots'
// links and the world's models are not the panel's.
TEST(PanelObstacle, nothing_else_is_taken_for_one)
{
  for (const char * name :
    {"obstacle_3", "obstacle_box_", "obstacle_box_a", "obstacle_boxes", "link", "go2_1",
      "wall_north", ""})
  {
    EXPECT_FALSE(bridge::panel_obstacle(name, 0.0, 0.0, 0.0)) << name;
  }
}

TEST(Registry, removes_the_panels_obstacles_too)
{
  bridge::Registry registry;
  registry.add(Shape::box("obstacle_1", 0.0, 0.0, 0.5, 0.5, 0.0));
  const std::vector<Shape> panel = {*bridge::panel_obstacle("obstacle_box", 2.0, 0.0, 0.0)};
  EXPECT_EQ(
    registry.to_remove("", panel).first,
    (std::vector<std::string>{"obstacle_1", "obstacle_box"}));
  EXPECT_EQ(
    registry.to_remove("obstacle_box", panel).first, (std::vector<std::string>{"obstacle_box"}));
  EXPECT_FALSE(registry.to_remove("obstacle_box_0", panel).second.empty());
}

TEST(Place, keeps_off_an_obstacle_dropped_from_the_panel)
{
  bridge::Request request;
  request.at_position = true;
  request.x = 2.5;
  const std::vector<Shape> panel = {*bridge::panel_obstacle("obstacle_box", 2.0, 0.0, 0.0)};
  const auto refused = bridge::place(request, {}, room(), {}, panel, "obstacle_1");
  EXPECT_FALSE(refused.shape);
  EXPECT_NE(refused.reason.find("obstacle_box"), std::string::npos) << refused.reason;
}

// The panel's models are what panel_obstacle takes them for, the default
// /spawn_obstacle, standing on the floor.
TEST(PanelModels, match_what_the_bridge_assumes)
{
  for (const std::string model : {bridge::PANEL_BOX, bridge::PANEL_CYLINDER}) {
    sdf::Root root;
    const sdf::Errors errors = root.Load(std::string(PANEL_MODELS) + "/" + model + "/model.sdf");
    ASSERT_TRUE(errors.empty()) << errors.front().Message();
    const sdf::Model * sdf_model = root.Model();
    ASSERT_NE(sdf_model, nullptr);
    EXPECT_EQ(sdf_model->Name(), model);
    EXPECT_TRUE(sdf_model->Static());
    const sdf::Link * link = sdf_model->LinkByIndex(0);
    ASSERT_NE(link, nullptr);
    EXPECT_NEAR(link->RawPose().Pos().Z(), bridge::DEFAULT_HEIGHT / 2, 1e-9);
    const sdf::Geometry & geometry = *link->CollisionByIndex(0)->Geom();
    const Shape expected = *bridge::panel_obstacle(model, 0.0, 0.0, 0.0);
    if (expected.kind == Shape::Kind::BOX) {
      ASSERT_NE(geometry.BoxShape(), nullptr) << model;
      EXPECT_NEAR(geometry.BoxShape()->Size().X(), expected.size_x, 1e-9);
      EXPECT_NEAR(geometry.BoxShape()->Size().Y(), expected.size_y, 1e-9);
      EXPECT_NEAR(geometry.BoxShape()->Size().Z(), bridge::DEFAULT_HEIGHT, 1e-9);
    } else {
      ASSERT_NE(geometry.CylinderShape(), nullptr) << model;
      EXPECT_NEAR(geometry.CylinderShape()->Radius(), expected.radius, 1e-9);
      EXPECT_NEAR(geometry.CylinderShape()->Length(), bridge::DEFAULT_HEIGHT, 1e-9);
    }
  }
}

TEST(Place, a_model_is_kept_clear_as_the_disc_it_reaches)
{
  bridge::Request request;
  request.at_position = true;
  request.x = 2.0;
  request.y = 1.0;
  request.model = "construction_cone";
  request.model_reach = 0.25;
  const auto placement = place(request, {});
  ASSERT_TRUE(placement.shape) << placement.reason;
  EXPECT_EQ(placement.model, "construction_cone");
  EXPECT_EQ(placement.shape->kind, Shape::Kind::CYLINDER);
  EXPECT_DOUBLE_EQ(placement.shape->radius, 0.25);
}

TEST(Place, a_model_ignores_shape_and_color)
{
  bridge::Request request;
  request.at_position = true;
  request.shape = "pyramid";
  request.color = "not a colour";
  request.model = "chair_red";
  request.model_reach = 0.32;
  EXPECT_TRUE(place(request, {}).shape);
}

TEST(Place, an_unknown_model_is_refused_even_forced)
{
  bridge::Request request;
  request.at_position = true;
  request.force = true;
  request.model = "no_such_model";
  const auto placement = place(request, {});
  EXPECT_FALSE(placement.shape);
  EXPECT_NE(placement.reason.find("no_such_model"), std::string::npos) << placement.reason;
}

TEST(Place, a_model_still_keeps_off_the_walls)
{
  bridge::Request request;
  request.at_position = true;
  request.x = 4.5;
  request.model = "cardboard_box";
  request.model_reach = 0.64;
  const auto refused = place(request, {});
  EXPECT_FALSE(refused.shape);
  EXPECT_NE(refused.reason.find("wall_east"), std::string::npos) << refused.reason;
}
