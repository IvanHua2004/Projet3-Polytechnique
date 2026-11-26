// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "go2_sim_tools/avoidance.hpp"
#include "go2_sim_tools/world_geometry.hpp"

namespace av = go2_sim_tools::avoidance;
using av::Drop;
using av::Sample;
using av::Shape;
using av::Transition;

namespace
{
constexpr double DT = 0.1;

// A 0.5 m box dropped with its near face 1.5 m ahead of a robot at (1, 0)
// driving along +x, which is what the trial node does by default.
const Shape BOX = Shape::box("dropped", 2.75, 0.0, 0.5, 0.5, 0.0);
const Drop DROP{0.0, 1.0, 0.0, 0.0, BOX};

using Points = std::vector<std::pair<double, double>>;

// (x, y) points DT apart as samples, speed from the displacement.
std::vector<Sample> samples_of(const Points & points)
{
  std::vector<Sample> samples;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double speed = i == 0 ? 0.2 : std::hypot(
      points[i].first - points[i - 1].first, points[i].second - points[i - 1].second) / DT;
    samples.push_back({static_cast<double>(i) * DT, points[i].first, points[i].second, 0.0, speed});
  }
  return samples;
}

Points along(
  double x_from, double x_to,
  const std::function<double(double)> & sideways = [] (double) {return 0.0;},
  double step = 0.02)
{
  const int count = static_cast<int>(std::round((x_to - x_from) / step));
  Points points;
  for (int i = 0; i <= count; ++i) {
    const double x = x_from + i * step;
    points.emplace_back(x, sideways(x));
  }
  return points;
}

// Swing 1 m to the right around the box, starting well before it.
double swerve(double x)
{
  return -1.0 * std::exp(-std::pow((x - BOX.x) / 0.8, 2));
}

bool has(const std::vector<std::string> & reasons, const std::string & prefix)
{
  for (const std::string & reason : reasons) {
    if (reason.rfind(prefix, 0) == 0) {
      return true;
    }
  }
  return false;
}
}  // namespace

TEST(DropPoint, the_obstacle_is_dropped_square_ahead_of_the_robot)
{
  const auto [x, y] = av::drop_point(1.0, 0.0, 0.0, 1.5, 0.0, 0.5);
  EXPECT_NEAR(x, 2.75, 1e-9);
  EXPECT_NEAR(y, 0.0, 1e-9);
  EXPECT_NEAR(av::clearance(Shape::box("b", x, y, 0.5, 0.5, 0.0), 1.0, 0.0), 1.5, 1e-9);
}

TEST(DropPoint, a_positive_offset_moves_the_obstacle_to_the_robots_left)
{
  // Driving north, left is west.
  const auto [x, y] = av::drop_point(0.0, 0.0, M_PI / 2, 1.0, 0.2, 0.4);
  EXPECT_NEAR(x, -0.2, 1e-9);
  EXPECT_NEAR(y, 1.2, 1e-9);
}

TEST(TravelHeading, follows_the_motion_not_the_body)
{
  std::vector<Sample> samples;
  for (int i = 0; i < 20; ++i) {
    samples.push_back({i * DT, 0.0, 0.02 * i, 0.5, 0.2});
  }
  ASSERT_TRUE(av::travel_heading(samples).has_value());
  EXPECT_NEAR(*av::travel_heading(samples), M_PI / 2, 1e-9);
}

TEST(TravelHeading, a_robot_standing_still_has_no_heading)
{
  std::vector<Sample> samples;
  for (int i = 0; i < 20; ++i) {
    samples.push_back({i * DT, 1.0, 1.0, 0.0, 0.0});
  }
  EXPECT_FALSE(av::travel_heading(samples).has_value());
  EXPECT_FALSE(av::travel_heading({}).has_value());
}

TEST(Wrap, folds_angles_into_one_turn)
{
  EXPECT_NEAR(av::wrap(3 * M_PI / 2), -M_PI / 2, 1e-9);
  EXPECT_NEAR(av::wrap(-0.1), -0.1, 1e-9);
  EXPECT_NEAR(av::wrap(-3 * M_PI / 2), M_PI / 2, 1e-9);
}

TEST(Clearance, to_a_box_off_a_face_off_a_corner_and_inside)
{
  const Shape box = Shape::box("b", 0.0, 0.0, 1.0, 1.0, 0.0);
  EXPECT_NEAR(av::clearance(box, 3.0, 0.0), 2.5, 1e-9);
  EXPECT_NEAR(av::clearance(box, 1.5, 1.5), std::sqrt(2.0), 1e-9);
  EXPECT_NEAR(av::clearance(box, 0.0, 0.0), -0.5, 1e-9);
}

TEST(Clearance, to_a_yawed_box_measures_in_its_own_frame)
{
  const Shape box = Shape::box("b", 0.0, 0.0, 1.0, 1.0, M_PI / 4);
  // Straight out along a diagonal of the box, to its corner.
  EXPECT_NEAR(av::clearance(box, 2.0, 0.0), 2.0 - std::sqrt(2.0) / 2, 1e-9);
}

TEST(Clearance, to_a_cylinder)
{
  const Shape cylinder = Shape::cylinder("c", 1.0, 1.0, 0.25);
  EXPECT_NEAR(av::clearance(cylinder, 1.0, 2.0), 0.75, 1e-9);
  EXPECT_NEAR(av::extent(cylinder), 0.5, 1e-9);
}

TEST(Shape, hits_within_its_pad_and_no_further)
{
  const Shape wall = Shape::box("wall", 0.0, 0.0, 0.3, 4.0, 0.0);
  EXPECT_TRUE(wall.hits(0.4, 0.0, 0.3));
  EXPECT_FALSE(wall.hits(0.5, 0.0, 0.3));
  EXPECT_TRUE(Shape::cylinder("c", 0.0, 0.0, 0.4).hits(0.0, 0.6, 0.25));
}

TEST(LongestHalt, measures_the_longest_still_stretch_in_the_window)
{
  // Drive 1 s, stand 3 s, drive 1 s, stand 1 s, drive 1 s.
  std::vector<double> xs;
  for (int i = 0; i < 10; ++i) {
    xs.push_back(0.02 * i);
  }
  auto stand = [&](int count) {xs.insert(xs.end(), count, xs.back());};
  auto drive = [&](int count) {
      const double from = xs.back();
      for (int i = 1; i <= count; ++i) {
        xs.push_back(from + 0.02 * i);
      }
    };
  stand(30);
  drive(10);
  stand(10);
  drive(10);
  Points points;
  for (double x : xs) {
    points.emplace_back(x, 0.0);
  }
  const auto samples = samples_of(points);
  // Speed is averaged over half a second, so a stop is measured to within
  // that much at either end.
  EXPECT_NEAR(av::longest_halt(samples, 0.0, 7.0), 3.0, 0.5);
  // A stop before the window opens does not count.
  EXPECT_NEAR(av::longest_halt(samples, 4.5, 7.0), 1.0, 0.5);
}

TEST(LongestHalt, a_trot_that_stalls_within_each_stride_is_not_a_halt)
{
  // Surge and stall every 0.2 s: the instantaneous speed is zero half the
  // time, but the robot covers 0.1 m/s.
  Points points;
  double x = 0.0;
  for (int i = 0; i < 60; ++i) {
    x += i % 2 ? 0.02 : 0.0;
    points.emplace_back(x, 0.0);
  }
  const auto samples = samples_of(points);
  double slowest = samples.front().speed;
  for (const Sample & s : samples) {
    slowest = std::min(slowest, s.speed);
  }
  EXPECT_EQ(slowest, 0.0);
  EXPECT_EQ(av::longest_halt(samples, 0.0, 6.0), 0.0);
}

TEST(TimeIn, sums_an_action_between_transitions)
{
  const std::vector<Transition> transitions{
    {0.0, av::DO_NOTHING}, {2.0, av::APPROACH}, {3.0, av::DO_NOTHING}};
  EXPECT_NEAR(av::time_in(transitions, av::APPROACH, 0.0, 10.0), 1.0, 1e-9);
  EXPECT_EQ(av::time_in(transitions, av::STOP, 0.0, 10.0), 0.0);
}

TEST(TimeIn, an_action_entered_before_the_window_counts_from_its_start)
{
  EXPECT_NEAR(av::time_in({{-5.0, av::APPROACH}}, av::APPROACH, 0.0, 2.0), 2.0, 1e-9);
}

TEST(TimeIn, an_action_entered_after_the_window_does_not_count)
{
  EXPECT_EQ(av::time_in({{0.0, av::DO_NOTHING}, {5.0, av::STOP}}, av::STOP, 0.0, 4.0), 0.0);
}

TEST(Score, a_wide_early_swerve_passes)
{
  const auto samples = samples_of(along(1.0, 4.5, swerve));
  const auto metrics = av::score(
    samples, {{0.0, av::DO_NOTHING}}, DROP, samples.back().t, "reached", 0);
  EXPECT_TRUE(metrics.got_past);
  ASSERT_TRUE(metrics.onset_clearance.has_value());
  EXPECT_GT(*metrics.onset_clearance, av::MIN_ONSET_CLEARANCE);
  ASSERT_TRUE(metrics.min_clearance.has_value());
  EXPECT_GT(*metrics.min_clearance, av::MIN_CLEARANCE);
  EXPECT_TRUE(av::failures(metrics).empty());
}

TEST(Score, driving_straight_through_fails_on_clearance_and_dodging)
{
  const auto samples = samples_of(along(1.0, 4.5));
  const auto metrics = av::score(samples, {}, DROP, samples.back().t, "reached", 0);
  const auto reasons = av::failures(metrics);
  ASSERT_TRUE(metrics.min_clearance.has_value());
  EXPECT_LT(*metrics.min_clearance, 0.0);
  EXPECT_FALSE(metrics.onset_clearance.has_value());
  EXPECT_TRUE(has(reasons, "never dodged"));
  EXPECT_TRUE(has(reasons, "came within"));
}

TEST(Score, stopping_in_front_then_turning_fails_on_the_halt)
{
  Points points = along(1.0, 1.9);
  points.insert(points.end(), 30, points.back());   // three seconds standing still
  const Points around = along(1.9, 4.5, [](double x) {return x > 1.9 ? swerve(x) : 0.0;});
  points.insert(points.end(), around.begin(), around.end());
  const auto samples = samples_of(points);
  const std::vector<Transition> transitions{
    {0.0, av::DO_NOTHING}, {4.5, av::APPROACH}, {7.5, av::DO_NOTHING}};
  const auto metrics = av::score(samples, transitions, DROP, samples.back().t, "reached", 0);
  EXPECT_GT(metrics.longest_halt, av::MAX_HALT);
  EXPECT_NEAR(metrics.approach_time, 3.0, 1e-9);
  EXPECT_TRUE(has(av::failures(metrics), "stood still"));
}

TEST(Score, recoveries_a_monitor_stop_and_a_failed_goal_all_fail)
{
  const auto samples = samples_of(along(1.0, 4.5, swerve));
  const std::vector<Transition> transitions{
    {0.0, av::DO_NOTHING}, {1.0, av::STOP}, {1.5, av::DO_NOTHING}};
  const auto metrics = av::score(samples, transitions, DROP, samples.back().t, "failed (104)", 2);
  const auto reasons = av::failures(metrics);
  EXPECT_TRUE(has(reasons, "failed (104)"));
  EXPECT_TRUE(has(reasons, "2 recoveries"));
  EXPECT_TRUE(has(reasons, "collision monitor stopped it"));
}

TEST(ObstacleSdf, a_box_is_a_static_model_of_the_right_size)
{
  const std::string sdf = av::obstacle_sdf(BOX, 1.0);
  EXPECT_NE(sdf.find("<model name=\"dropped\">"), std::string::npos);
  EXPECT_NE(sdf.find("<static>true</static>"), std::string::npos);
  // Once for the collision, once for the visual the gpu_lidar ranges against.
  const std::string size = "<size>0.5 0.5 1</size>";
  const auto first = sdf.find(size);
  ASSERT_NE(first, std::string::npos);
  EXPECT_NE(sdf.find(size, first + 1), std::string::npos);
}

TEST(ObstacleSdf, a_cylinder_keeps_its_radius_and_height)
{
  const std::string sdf = av::obstacle_sdf(Shape::cylinder("pole", 0.0, 0.0, 0.25), 0.4);
  EXPECT_NE(sdf.find("<radius>0.25</radius><length>0.4</length>"), std::string::npos);
}

TEST(ObstacleSdf, is_orange_unless_given_a_color)
{
  EXPECT_NE(av::obstacle_sdf(BOX, 1.0).find("<diffuse>0.9 0.4 0.1 1</diffuse>"), std::string::npos);
  EXPECT_NE(
    av::obstacle_sdf(BOX, 1.0, {0.0, 0.5, 1.0}).find("<diffuse>0 0.5 1 1</diffuse>"),
    std::string::npos);
}

TEST(ParseColor, names_in_any_case_hex_and_empty_for_the_default)
{
  EXPECT_DOUBLE_EQ(av::parse_color("")->r, av::DEFAULT_COLOR.r);
  EXPECT_DOUBLE_EQ(av::parse_color("Blue")->b, 0.9);
  EXPECT_DOUBLE_EQ(av::parse_color("grey")->g, av::parse_color("gray")->g);
  const auto hex = av::parse_color("#FF8000");
  ASSERT_TRUE(hex);
  EXPECT_DOUBLE_EQ(hex->r, 1.0);
  EXPECT_NEAR(hex->g, 128.0 / 255.0, 1e-12);
  EXPECT_DOUBLE_EQ(hex->b, 0.0);
  EXPECT_FALSE(av::parse_color("mauve"));
  EXPECT_FALSE(av::parse_color("#12345"));
  EXPECT_FALSE(av::parse_color("#12345g"));
}

namespace
{
// A 10 x 8 m room with one pillar, for placing drops in.
go2_sim_tools::World room()
{
  go2_sim_tools::World world;
  world.name = "room";
  world.shapes = {
    Shape::box("wall_north", 0.0, 4.15, 10.6, 0.3, 0.0),
    Shape::box("wall_south", 0.0, -4.15, 10.6, 0.3, 0.0),
    Shape::box("wall_east", 5.15, 0.0, 0.3, 8.0, 0.0),
    Shape::box("wall_west", -5.15, 0.0, 0.3, 8.0, 0.0),
    Shape::cylinder("pillar", 2.0, 2.0, 0.4)};
  world.half_x = 5.3;
  world.half_y = 4.3;
  return world;
}
}  // namespace

Shape drop(double x, double y)
{
  return Shape::box("drop", x, y, 0.5, 0.5, 0.0);
}

TEST(DropBlocker, open_floor_away_from_everyone_is_fine)
{
  EXPECT_EQ(av::drop_blocker(drop(0.0, 0.0), room(), {{-3.0, 0.0}}, {}, av::KEEP_AWAY), "");
}

TEST(DropBlocker, says_why_a_spot_is_refused)
{
  const auto world = room();
  const double keep = av::KEEP_AWAY;
  EXPECT_EQ(av::drop_blocker(drop(9.0, 0.0), world, {}, {}, keep), "hors des murs du monde");
  EXPECT_EQ(av::drop_blocker(drop(4.9, 0.0), world, {}, {}, keep), "contre wall_east");
  EXPECT_EQ(av::drop_blocker(drop(0.0, 0.0), world, {{0.5, 0.5}}, {}, keep),
    "trop près d'un robot");
  const std::vector<Shape> earlier{Shape::box("first_drop", 0.8, 0.0, 0.5, 0.5, 0.0)};
  EXPECT_EQ(
    av::drop_blocker(drop(0.0, 0.0), world, {}, earlier, keep), "à moins de 1.2 m de first_drop");
}

// The generator lets a crate sit against a wall, but keeps a corridor between
// free-standing obstacles; drops follow the same two rules.
TEST(DropBlocker, a_wall_may_be_touched_but_an_obstacle_keeps_a_corridor)
{
  const auto world = room();
  const double keep = av::KEEP_AWAY;
  EXPECT_EQ(av::drop_blocker(drop(4.74, 0.0), world, {{-3.0, 0.0}}, {}, keep), "");
  // The pillar's rim is at y = 1.6: 0.65 m from this box, then 1.15 m, then 1.35 m.
  EXPECT_EQ(av::drop_blocker(drop(2.0, 0.7), world, {}, {}, keep), "à moins de 1.2 m de pillar");
  EXPECT_EQ(av::drop_blocker(drop(2.0, 0.2), world, {}, {}, keep), "à moins de 1.2 m de pillar");
  EXPECT_EQ(av::drop_blocker(drop(2.0, 0.0), world, {{-3.0, 0.0}}, {}, keep), "");
}

namespace
{
// room() split in two by a wall down x = 0, with a 1.2 m gap at its north end.
go2_sim_tools::World split_room()
{
  go2_sim_tools::World world = room();
  world.shapes.pop_back();
  world.shapes.push_back(Shape::box("wall_inner", 0.0, -0.6, 0.3, 6.8, 0.0));
  return world;
}
}  // namespace

TEST(SealsPassage, a_box_in_the_only_gap_seals_it)
{
  EXPECT_TRUE(av::seals_passage(split_room(), {}, drop(0.0, 3.4), {-3.0, 0.0}));
  EXPECT_EQ(
    av::drop_blocker(drop(0.0, 3.4), split_room(), {{-3.0, 0.0}}, {}, av::KEEP_AWAY),
    "bloquerait un passage");
}

TEST(SealsPassage, a_box_on_open_floor_does_not)
{
  EXPECT_FALSE(av::seals_passage(split_room(), {}, drop(-2.5, -1.0), {-3.0, 2.0}));
  EXPECT_FALSE(av::seals_passage(room(), {}, drop(0.0, 0.0), {-3.0, 0.0}));
}

TEST(SealsPassage, every_robot_counts_not_only_the_one_it_is_dropped_for)
{
  // Harmless for the robot west of the gap, which still has its half; the one
  // east of it would lose the way back.
  const auto world = split_room();
  EXPECT_EQ(
    av::drop_blocker(drop(0.0, 3.4), world, {{-3.0, 0.0}, {3.0, 0.0}}, {}, av::KEEP_AWAY),
    "bloquerait un passage");
}

namespace
{
// A world from the random generator, as randomize:=true makes it.
go2_sim_tools::World generated(int seed)
{
  const auto path = std::filesystem::temp_directory_path() /
    ("go2_sim_tools_test_avoidance_" + std::to_string(::getpid()) + "_" + std::to_string(seed) +
    ".sdf");
  const std::string command = std::string("python3 ") + GENERATE_WORLD + " --seed " +
    std::to_string(seed) + " --output " + path.string() + " > /dev/null";
  EXPECT_EQ(std::system(command.c_str()), 0) << command;
  go2_sim_tools::World world = go2_sim_tools::read_world(path.string());
  std::filesystem::remove(path);
  return world;
}
}  // namespace

class GeneratedObstacles : public ::testing::TestWithParam<int> {};

// The rules drop_blocker applies are meant to be the generator's: every crate
// and pillar it placed, checked against what it had placed before, as _draw
// checked it, has to pass them too. Robots stand on its spawn point.
TEST_P(GeneratedObstacles, every_obstacle_the_generator_placed_passes_the_drop_rules)
{
  const go2_sim_tools::World full = generated(GetParam());
  go2_sim_tools::World placed = full;
  placed.shapes.clear();
  int checked = 0;
  for (const Shape & shape : full.shapes) {
    if (!go2_sim_tools::is_wall(shape)) {
      EXPECT_EQ(av::drop_blocker(shape, placed, {{0.0, 0.0}}, {}, av::KEEP_AWAY), "") <<
        shape.name << " at " << shape.x << ", " << shape.y;
      ++checked;
    }
    placed.shapes.push_back(shape);
  }
  EXPECT_GE(checked, 2);
}

INSTANTIATE_TEST_SUITE_P(Seeds, GeneratedObstacles, ::testing::Values(3, 42, 1234, 592031716));

TEST(DrawBetween, one_value_is_that_value_and_a_range_stays_inside_it)
{
  std::mt19937 generator(7);
  EXPECT_DOUBLE_EQ(av::draw_between({1.5}, generator), 1.5);
  double lo = 10.0;
  double hi = -10.0;
  for (int i = 0; i < 200; ++i) {
    const double value = av::draw_between({2.0, 1.0, 1.5}, generator);
    lo = std::min(lo, value);
    hi = std::max(hi, value);
  }
  EXPECT_GE(lo, 1.0);
  EXPECT_LE(hi, 2.0);
  EXPECT_LT(lo, 1.2);
  EXPECT_GT(hi, 1.8);
}

TEST(DrawBetween, the_same_seed_draws_the_same_numbers)
{
  std::mt19937 first(42);
  std::mt19937 second(42);
  for (int i = 0; i < 5; ++i) {
    EXPECT_DOUBLE_EQ(
      av::draw_between({-0.3, 0.3}, first), av::draw_between({-0.3, 0.3}, second));
  }
}

// An L: east along y = 0 to (2, 0), then north to (2, 2).
const std::vector<go2_sim_tools::Point> ELL{{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {2.0, 1.0},
  {2.0, 2.0}};

TEST(AheadOnPath, follows_the_path_round_its_bend)
{
  const auto straight = av::ahead_on_path(ELL, 0.1, 0.05, 1.5);
  ASSERT_TRUE(straight);
  EXPECT_NEAR(straight->first, 1.5, 1e-9);
  EXPECT_NEAR(straight->second, 0.0, 1e-9);
  const auto round = av::ahead_on_path(ELL, 1.0, 0.0, 1.5);
  ASSERT_TRUE(round);
  EXPECT_NEAR(round->first, 2.0, 1e-9);
  EXPECT_NEAR(round->second, 0.5, 1e-9);
}

TEST(AheadOnPath, past_the_end_is_the_end_and_no_path_is_nothing)
{
  const auto end = av::ahead_on_path(ELL, 2.0, 1.0, 5.0);
  ASSERT_TRUE(end);
  EXPECT_EQ(*end, (go2_sim_tools::Point{2.0, 2.0}));
  EXPECT_FALSE(av::ahead_on_path({}, 0.0, 0.0, 1.0));
}
