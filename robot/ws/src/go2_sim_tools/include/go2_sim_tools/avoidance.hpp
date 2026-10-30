// Copyright 2026 INF3995-102
//
// Place an obstacle in the robot's path, and score how the robot got past it.
//
// The pure half of the obstacle_trial node, kept free of ROS and Gazebo so it
// can be unit tested. A box is dropped yawed to the robot's direction of
// travel, so its near face is square to the robot.
//
// Distances are in metres, times in seconds and angles in radians, all in the
// Gazebo world frame. For a robot spawned at the origin that is also the map
// frame its goals are given in.
#pragma once

#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "go2_sim_tools/world_geometry.hpp"

namespace go2_sim_tools
{
namespace avoidance
{
constexpr double HALT_SPEED = 0.05;
constexpr double HALT_WINDOW = 0.5;
constexpr double MAX_HALT = 1.0;
constexpr double MIN_CLEARANCE = 0.45;
constexpr double ONSET_OFFSET = 0.10;
constexpr double MIN_ONSET_CLEARANCE = 0.6;

constexpr int DO_NOTHING = 0;
constexpr int STOP = 1;
constexpr int APPROACH = 3;

using Shape = go2_sim_tools::Shape;

struct Sample
{
  double t;
  double x;
  double y;
  double yaw;
  double speed;
};

struct Transition
{
  double t;
  int action;
};

struct Drop
{
  double t;
  double x;
  double y;
  double heading;
  Shape shape;
};

struct Metrics
{
  std::string outcome;
  int recoveries{0};
  bool got_past{false};
  double longest_halt{0.0};
  double stop_time{0.0};
  double approach_time{0.0};
  std::optional<double> min_clearance;
  std::optional<double> onset_clearance;
};

double wrap(double angle);

double extent(const Shape & shape);

std::pair<double, double> drop_point(
  double x, double y, double heading, double lead, double offset, double depth);

std::optional<Point> ahead_on_path(
  const std::vector<Point> & path, double x, double y, double distance);

std::optional<double> travel_heading(
  const std::vector<Sample> & samples, double window = 1.0, double min_distance = 0.05);

double clearance(const Shape & shape, double x, double y);

std::pair<double, double> along_across(
  double origin_x, double origin_y, double heading, double x, double y);

std::optional<double> passed_at(const std::vector<Sample> & samples, const Drop & drop);

double longest_halt(
  const std::vector<Sample> & samples, double start, double end,
  double threshold = HALT_SPEED, double window = HALT_WINDOW);

std::optional<double> onset_clearance(
  const std::vector<Sample> & samples, const Drop & drop, double offset = ONSET_OFFSET);

double time_in(
  const std::vector<Transition> & transitions, int action, double start, double end);

Metrics score(
  const std::vector<Sample> & samples, const std::vector<Transition> & transitions,
  const Drop & drop, double end, const std::string & outcome, int recoveries);

std::vector<std::string> failures(const Metrics & metrics);

double draw_between(const std::vector<double> & values, std::mt19937 & generator);

constexpr double KEEP_AWAY = 0.9;

std::string drop_blocker(
  const Shape & candidate, const World & world, const std::vector<Point> & robots,
  const std::vector<Shape> & dropped, double keep_away);

bool seals_passage(
  const World & world, const std::vector<Shape> & dropped, const Shape & candidate, Point robot);


// An obstacle's colour, each part from 0 to 1.
struct Color
{
  double r;
  double g;
  double b;
};

constexpr Color DEFAULT_COLOR{0.9, 0.4, 0.1};   // orange

// A colour by name (red, green, blue, yellow, orange, purple, white, black,
// grey), in any case, or as #rrggbb. Empty means the default; anything else,
// nothing.
std::optional<Color> parse_color(const std::string & text);

std::string obstacle_sdf(const Shape & shape, double height, Color color = DEFAULT_COLOR);

}  // namespace avoidance
}  // namespace go2_sim_tools
