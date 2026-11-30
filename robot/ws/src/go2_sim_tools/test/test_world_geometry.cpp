// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "go2_sim_tools/world_geometry.hpp"

using go2_sim_tools::Floor;
using go2_sim_tools::Shape;

namespace
{
std::filesystem::path scratch(const std::string & name)
{
  const auto directory = std::filesystem::temp_directory_path() /
    ("go2_sim_tools_test_world_geometry_" +
    std::to_string(::testing::UnitTest::GetInstance()->random_seed()));
  std::filesystem::create_directories(directory);
  return directory / name;
}

// A world from the random generator, the same file a launch with
// randomize:=true would load.
Floor generated(int seed)
{
  const auto path = scratch("seed_" + std::to_string(seed) + ".sdf");
  const std::string command = std::string("python3 ") + GENERATE_WORLD + " --seed " +
    std::to_string(seed) + " --output " + path.string() + " > /dev/null";
  EXPECT_EQ(std::system(command.c_str()), 0) << command;
  return Floor(path.string());
}

std::string box_model(
  const std::string & name, double x, double y, double size_x, double size_y)
{
  const std::string size = std::to_string(size_x) + " " + std::to_string(size_y) + " 1.5";
  return "<model name=\"" + name + "\"><static>true</static><pose>" + std::to_string(x) + " " +
         std::to_string(y) + " 0.75 0 0 0</pose><link name=\"link\"><collision name=\"c\">"
         "<geometry><box><size>" + size + "</size></box></geometry></collision></link></model>";
}

Floor arena()
{
  return Floor(ARENA_SDF);
}

// The grid is filled shape by shape, so check it marks exactly the cells that
// testing every shape at every cell would.
void expect_grid_matches_obstructed(const Floor & floor)
{
  for (int ix = 0; ix < floor.nx(); ++ix) {
    for (int iy = 0; iy < floor.ny(); ++iy) {
      const auto [x, y] = floor.to_world(ix, iy);
      ASSERT_EQ(
        floor.occupied(ix, iy),
        floor.obstructed(x, y, go2_sim_tools::ROBOT_RADIUS) != nullptr) <<
        "cell " << ix << ", " << iy;
    }
  }
}
}  // namespace

class GeneratedWorld : public ::testing::TestWithParam<int> {};

// Anything --suggest prints has to be somewhere Nav2 will actually go.
TEST_P(GeneratedWorld, suggested_points_are_reachable_and_clear)
{
  Floor floor = generated(GetParam());
  const auto points = floor.waypoints();
  EXPECT_GE(points.size(), 3u);
  for (const auto & [x, y] : points) {
    const auto [ok, reason] = floor.status(x, y);
    EXPECT_TRUE(ok) << reason;
    EXPECT_EQ(floor.obstructed(x, y, go2_sim_tools::WAYPOINT_CLEARANCE), nullptr);
  }
}

// Generated worlds turn their crates, which the arena does not.
TEST_P(GeneratedWorld, the_grid_matches_obstructed_everywhere)
{
  expect_grid_matches_obstructed(generated(GetParam()));
}

INSTANTIATE_TEST_SUITE_P(Seeds, GeneratedWorld, ::testing::Values(3, 42, 1234));

// arena.sdf is hand-written, so it exercises a different shape of file. It
// predates the generator and names its models differently, so this catches a
// reader that only ever worked on generated worlds.
TEST(Arena, parses_and_is_fully_connected)
{
  Floor floor = arena();
  EXPECT_EQ(floor.shapes().size(), 11u);
  EXPECT_EQ(floor.obstructed(0.0, 0.0, go2_sim_tools::ROBOT_RADIUS), nullptr);

  const auto & seen = floor.reachable_from({0.0, 0.0});
  int free = 0;
  int reachable = 0;
  for (int ix = 0; ix < floor.nx(); ++ix) {
    for (int iy = 0; iy < floor.ny(); ++iy) {
      if (!floor.occupied(ix, iy)) {
        ++free;
        reachable += seen[ix][iy];
      }
    }
  }
  EXPECT_GT(free, 0);
  EXPECT_EQ(reachable, free);
}

// The message has to identify the obstacle, not just refuse.
TEST(Arena, a_point_inside_a_wall_is_named)
{
  Floor floor = arena();
  const auto [ok, reason] = floor.status(-2.5, -3.0);
  EXPECT_FALSE(ok);
  EXPECT_NE(reason.find("wall_inner_1"), std::string::npos) << reason;
}

// Cylinders take the other branch of the reader, so check one too.
TEST(Arena, a_point_inside_a_pillar_is_named)
{
  Floor floor = arena();
  const auto [ok, reason] = floor.status(3.5, -2.5);
  EXPECT_FALSE(ok);
  EXPECT_NE(reason.find("pillar_south_east"), std::string::npos) << reason;
}

// Outside and walled off are different failures and read differently.
TEST(Arena, a_point_outside_the_arena_says_so)
{
  Floor floor = arena();
  const auto [ok, reason] = floor.status(50.0, 50.0);
  EXPECT_FALSE(ok);
  EXPECT_NE(reason.find("outside the world"), std::string::npos) << reason;
}

// The distinction that matters: clear floor the robot cannot get to. Two
// full-height walls leave three pockets. The spawn is in the middle one, so a
// point in an outer pocket is open floor and still unreachable.
TEST(Sealed, a_walled_off_point_says_so)
{
  const auto path = scratch("sealed.sdf");
  std::ofstream(path) << "<sdf version=\"1.9\"><world name=\"sealed\">" <<
    box_model("wall_north", 0.0, 4.15, 10.6, 0.3) <<
    box_model("wall_south", 0.0, -4.15, 10.6, 0.3) <<
    box_model("wall_east", 5.15, 0.0, 0.3, 8.0) <<
    box_model("wall_west", -5.15, 0.0, 0.3, 8.0) <<
    box_model("wall_inner_1", -2.0, 0.0, 0.3, 8.0) <<
    box_model("wall_inner_2", 2.0, 0.0, 0.3, 8.0) <<
    "</world></sdf>";
  Floor floor(path.string());

  EXPECT_EQ(floor.obstructed(-4.0, 0.0, go2_sim_tools::ROBOT_RADIUS), nullptr);
  const auto [ok, reason] = floor.status(-4.0, 0.0, {0.0, 0.0});
  EXPECT_FALSE(ok);
  EXPECT_NE(reason.find("walled off"), std::string::npos) << reason;
  EXPECT_TRUE(floor.status(0.0, 3.0, {0.0, 0.0}).first);
}

// A start inside the padding must not report the whole world unreachable. A
// robot merely near a wall rasterises as occupied, and flooding from there
// naively returns nothing, so every goal comes back "walled off".
TEST(Arena, standing_close_to_a_wall_still_floods)
{
  Floor floor = arena();
  const go2_sim_tools::Point near_wall{0.0, 4.8};
  EXPECT_EQ(floor.obstructed(near_wall.first, near_wall.second), nullptr);
  EXPECT_NE(floor.obstructed(near_wall.first, near_wall.second, go2_sim_tools::ROBOT_RADIUS),
    nullptr);
  const auto [ok, reason] = floor.status(0.0, 0.0, near_wall);
  EXPECT_TRUE(ok) << reason;
}

TEST(Arena, the_grid_matches_obstructed_everywhere)
{
  expect_grid_matches_obstructed(arena());
}

// The course's world: a floor slab, roofs, terrain meshes and paint, none of
// which stands in the way on the floor, around a centre far from the origin.
TEST(Tunnels, only_walls_and_the_gallery_stand_in_the_way)
{
  const go2_sim_tools::World world = go2_sim_tools::read_world(TUNNELS_SDF);
  EXPECT_EQ(world.name, "tunnels_terrain");
  int walls = 0;
  for (const Shape & shape : world.shapes) {
    walls += go2_sim_tools::is_wall(shape);
    EXPECT_TRUE(
      go2_sim_tools::is_wall(shape) || shape.name == "upper_gallery" ||
      shape.name == "upper_turn") << shape.name;
  }
  EXPECT_EQ(walls, 166);
  EXPECT_NEAR(world.center_x, 32.0, 1e-6);
  EXPECT_NEAR(world.center_y, 8.0, 1e-6);
}

// go2_1 and go2_2 started at either end of the network in the course's copy.
TEST(Tunnels, the_course_start_points_are_joined)
{
  Floor floor(TUNNELS_SDF);
  EXPECT_EQ(floor.obstructed(44.0, 0.0, go2_sim_tools::ROBOT_RADIUS), nullptr);
  EXPECT_EQ(floor.obstructed(-6.4, 14.4, go2_sim_tools::ROBOT_RADIUS), nullptr);
  const auto [ok, reason] = floor.status(-6.4, 14.4, {44.0, 0.0});
  EXPECT_TRUE(ok) << reason;
  // Inside the block of rock the corridors run around.
  const auto [inside_ok, inside_reason] = floor.status(16.0, 8.0, {44.0, 0.0});
  EXPECT_FALSE(inside_ok);
  EXPECT_NE(inside_reason.find("walled off"), std::string::npos) << inside_reason;
}

// waypoints() and status() both flood; doing it twice is wasted work.
TEST(Arena, the_same_floor_is_not_reflooded)
{
  Floor floor = arena();
  floor.reachable_from({0.0, 0.0});
  const std::size_t before = floor.floods();
  floor.reachable_from({0.02, 0.02});
  EXPECT_EQ(floor.floods(), before);
}

TEST(ReadWorld, a_missing_file_is_reported_not_crashed_on)
{
  EXPECT_THROW(go2_sim_tools::read_world("/nonexistent/world.sdf"), std::runtime_error);
}

TEST(ReadWorld, the_arena_keeps_its_name_and_shapes)
{
  const go2_sim_tools::World world = go2_sim_tools::read_world(ARENA_SDF);
  EXPECT_EQ(world.name, "arena");
  const Shape * pillar = nullptr;
  for (const Shape & shape : world.shapes) {
    pillar = shape.name == "pillar_south_east" ? &shape : pillar;
  }
  ASSERT_NE(pillar, nullptr);
  EXPECT_EQ(pillar->kind, Shape::Kind::CYLINDER);
  EXPECT_NEAR(pillar->radius, 0.4, 1e-9);
  EXPECT_NEAR(world.half_x, 6.3, 1e-9);
  EXPECT_NEAR(world.half_y, 5.3, 1e-9);
}

// A crate whose link and collision are offset from the model, as Gazebo places it.
TEST(ReadWorld, link_and_collision_poses_count)
{
  const auto path = scratch("offsets.sdf");
  std::ofstream(path) << "<sdf version=\"1.9\"><world name=\"offsets\">" <<
    box_model("wall_north", 0.0, 4.15, 10.6, 0.3) <<
    "<model name=\"crate\"><static>true</static><pose>1 0 0 0 0 1.5707963267948966</pose>"
    "<link name=\"link\"><pose>2 0 0 0 0 0</pose><collision name=\"c\"><pose>0 1 0 0 0 0</pose>"
    "<geometry><box><size>0.4 0.2 1</size></box></geometry></collision></link></model>"
    "</world></sdf>";
  const go2_sim_tools::World world = go2_sim_tools::read_world(path.string());
  ASSERT_EQ(world.shapes.size(), 2u);
  const Shape & crate = world.shapes[1];
  EXPECT_NEAR(crate.x, 0.0, 1e-9);
  EXPECT_NEAR(crate.y, 2.0, 1e-9);
  EXPECT_NEAR(crate.yaw, M_PI / 2, 1e-9);
  EXPECT_NEAR(crate.size_x, 0.4, 1e-9);
}

// Only what stands on the floor up to the robot's height is in its way.
TEST(ReadWorld, floor_roof_terrain_and_paint_are_left_out)
{
  const auto path = scratch("layers.sdf");
  std::ofstream(path) << "<sdf version=\"1.9\"><world name=\"layers\">" <<
    box_model("wall_north", 0.0, 4.15, 10.6, 0.3) <<
    "<model name=\"slab\"><static>true</static><pose>0 0 -0.1 0 0 0</pose>"
    "<link name=\"link\"><collision name=\"c\"><geometry><box><size>12 10 0.2</size></box>"
    "</geometry></collision></link></model>"
    "<model name=\"roof\"><static>true</static><pose>0 0 4.7 0 0 0</pose>"
    "<link name=\"link\"><collision name=\"c\"><geometry><box><size>3 3 0.2</size></box>"
    "</geometry></collision></link></model>"
    "<model name=\"hill\"><static>true</static><link name=\"link\"><collision name=\"c\">"
    "<geometry><mesh><uri>model://nowhere/hill.obj</uri></mesh></geometry></collision>"
    "</link></model>"
    "<model name=\"paint\"><static>true</static><link name=\"link\"><visual name=\"v\">"
    "<geometry><box><size>0.3 0.3 0.004</size></box></geometry></visual></link></model>"
    "</world></sdf>";
  const go2_sim_tools::World world = go2_sim_tools::read_world(path.string());
  ASSERT_EQ(world.shapes.size(), 1u);
  EXPECT_EQ(world.shapes[0].name, "wall_north");
}

// tunnels.sdf's walls are collisions of one model, each with its own pose.
TEST(ReadWorld, a_model_of_several_parts_gives_one_shape_a_collision)
{
  const auto path = scratch("parts.sdf");
  std::ofstream(path) << "<sdf version=\"1.9\"><world name=\"parts\">"
    "<model name=\"structure\"><static>true</static><pose>1 0 0 0 0 0</pose>"
    "<link name=\"body\">"
    "<collision name=\"wall_north\"><pose>0 4 0.75 0 0 0</pose>"
    "<geometry><box><size>10 0.3 1.5</size></box></geometry></collision>"
    "<collision name=\"pillar\"><pose>2 1 0.75 0 0 0</pose>"
    "<geometry><cylinder><radius>0.4</radius><length>1.5</length></cylinder></geometry>"
    "</collision>"
    "<collision name=\"slab\"><pose>0 0 -0.1 0 0 0</pose>"
    "<geometry><box><size>12 10 0.2</size></box></geometry></collision>"
    "</link></model></world></sdf>";
  const go2_sim_tools::World world = go2_sim_tools::read_world(path.string());
  ASSERT_EQ(world.shapes.size(), 2u);
  EXPECT_EQ(world.shapes[0].name, "wall_north");
  EXPECT_TRUE(go2_sim_tools::is_wall(world.shapes[0]));
  EXPECT_NEAR(world.shapes[0].x, 1.0, 1e-9);
  EXPECT_NEAR(world.shapes[0].y, 4.0, 1e-9);
  EXPECT_EQ(world.shapes[1].name, "pillar");
  EXPECT_NEAR(world.shapes[1].x, 3.0, 1e-9);
}

TEST(ReadWorld, a_shape_it_cannot_rasterise_is_refused)
{
  const auto path = scratch("sphere.sdf");
  std::ofstream(path) << "<sdf version=\"1.9\"><world name=\"sphere\">"
    "<model name=\"ball\"><static>true</static><link name=\"link\"><collision name=\"c\">"
    "<geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link></model>"
    "</world></sdf>";
  EXPECT_THROW(go2_sim_tools::read_world(path.string()), std::runtime_error);
}

// overlaps samples the first shape against the second, padded, exactly as
// _overlaps in generate_world.py does.
TEST(Overlaps, within_the_pad_and_no_further)
{
  const go2_sim_tools::Shape pillar = go2_sim_tools::Shape::cylinder("pillar", 0.0, 0.0, 0.5);
  const go2_sim_tools::Shape crate = go2_sim_tools::Shape::box("crate", 2.0, 0.0, 1.0, 1.0, 0.0);
  // 1.0 m from the pillar's rim to the crate's west face.
  EXPECT_FALSE(go2_sim_tools::overlaps(crate, pillar, 0.9));
  EXPECT_TRUE(go2_sim_tools::overlaps(crate, pillar, 1.1));
  EXPECT_FALSE(go2_sim_tools::overlaps(pillar, crate, 0.9));
  EXPECT_TRUE(go2_sim_tools::overlaps(pillar, crate, 1.1));
  EXPECT_TRUE(go2_sim_tools::overlaps(crate,
    go2_sim_tools::Shape::box("on_top", 2.2, 0.1, 0.5, 0.5, 0.7)));
}

TEST(IsWall, walls_by_name_whatever_their_shape)
{
  const go2_sim_tools::World world = go2_sim_tools::read_world(ARENA_SDF);
  int walls = 0;
  for (const go2_sim_tools::Shape & shape : world.shapes) {
    walls += go2_sim_tools::is_wall(shape);
    if (shape.name.rfind("pillar", 0) == 0 || shape.name.rfind("crate", 0) == 0) {
      EXPECT_FALSE(go2_sim_tools::is_wall(shape)) << shape.name;
    }
  }
  EXPECT_EQ(walls, 7);
}

// GZ_SIM_RESOURCE_PATH points at go2_sim_world/models (CMakeLists.txt).
TEST(ModelReach, each_object_of_interest_reaches_its_collision_footprint)
{
  EXPECT_NEAR(*go2_sim_tools::model_reach("construction_cone"), 0.25, 1e-6);
  EXPECT_NEAR(*go2_sim_tools::model_reach("fire_extinguisher"), 0.08, 1e-6);
  EXPECT_NEAR(*go2_sim_tools::model_reach("cardboard_box"), std::hypot(0.5, 0.4), 1e-6);
  EXPECT_NEAR(*go2_sim_tools::model_reach("chair_red"), std::hypot(0.23, 0.22), 1e-6);
}

TEST(ModelReach, an_unknown_model_or_a_path_has_none)
{
  EXPECT_FALSE(go2_sim_tools::model_reach("no_such_model"));
  EXPECT_FALSE(go2_sim_tools::model_reach("../models/cardboard_box"));
  EXPECT_FALSE(go2_sim_tools::model_reach(""));
}

TEST(ReadWorld, an_included_model_counts_by_its_collision)
{
  const auto path = scratch("included.sdf");
  std::ofstream(path) << "<sdf version=\"1.9\"><world name=\"included\">" <<
    box_model("wall_north", 0.0, 4.15, 10.6, 0.3) <<
    "<include><uri>model://construction_cone</uri><name>cone</name>"
    "<pose>1 2 0 0 0 0</pose></include></world></sdf>";
  const go2_sim_tools::World world = go2_sim_tools::read_world(path.string());
  const Shape * cone = nullptr;
  for (const Shape & shape : world.shapes) {
    cone = shape.name == "cone" ? &shape : cone;
  }
  ASSERT_NE(cone, nullptr);
  EXPECT_EQ(cone->kind, Shape::Kind::CYLINDER);
  EXPECT_NEAR(cone->x, 1.0, 1e-9);
  EXPECT_NEAR(cone->y, 2.0, 1e-9);
}
