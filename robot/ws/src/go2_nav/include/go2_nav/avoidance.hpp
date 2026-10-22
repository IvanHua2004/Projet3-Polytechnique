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
#include <string>
#include <utility>
#include <vector>

#include "go2_nav/world_geometry.hpp"

namespace go2_nav
{
namespace avoidance
{
// Pass thresholds. Fixed before any tuning, so a result is never judged by a
// bar that was moved to meet it.
constexpr double HALT_SPEED = 0.05;           // below this the robot counts as stopped
constexpr double HALT_WINDOW = 0.5;           // seconds that speed is averaged over
constexpr double MAX_HALT = 1.0;              // longest stop allowed before getting past
constexpr double MIN_CLEARANCE = 0.45;        // centre to surface: 0.35 radius + 0.10
constexpr double ONSET_OFFSET = 0.10;         // sideways drift that counts as dodging
constexpr double MIN_ONSET_CLEARANCE = 0.6;   // how far out the dodge has to start

// nav2_msgs/msg/CollisionMonitorState action types.
constexpr int DO_NOTHING = 0;
constexpr int STOP = 1;
constexpr int APPROACH = 3;

// Obstacles are the same shapes the world files are made of.
using Shape = go2_nav::Shape;

// One ground-truth reading: time, position, body yaw and planar speed.
struct Sample
{
  double t;
  double x;
  double y;
  double yaw;
  double speed;
};

// The collision monitor entered action at time t.
struct Transition
{
  double t;
  int action;
};

// Where the robot was, and which way it was going, when the obstacle appeared.
struct Drop
{
  double t;
  double x;
  double y;
  double heading;
  Shape shape;
};

// How one leg with an obstacle went.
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

// angle folded into [-pi, pi).
double wrap(double angle);

// The obstacle's depth along the direction it was dropped in.
double extent(const Shape & shape);

// The centre of an obstacle whose near face is lead ahead of (x, y). offset
// moves it sideways, positive to the left of heading; depth is its extent
// along heading.
std::pair<double, double> drop_point(
  double x, double y, double heading, double lead, double offset, double depth);

// The direction the robot moved in over the last window seconds. Empty when it
// moved less than min_distance, since a standing robot's drift has no
// meaningful direction. Body yaw is not used: a trotting Go2 swings it by
// several degrees every stride.
std::optional<double> travel_heading(
  const std::vector<Sample> & samples, double window = 1.0, double min_distance = 0.05);

// The distance from (x, y) to the shape's surface, negative inside.
double clearance(const Shape & shape, double x, double y);

// (x, y) as distance along, and to the left of, a directed line.
std::pair<double, double> along_across(
  double origin_x, double origin_y, double heading, double x, double y);

// When the robot centre drew level with the obstacle's far side, if it did.
std::optional<double> passed_at(const std::vector<Sample> & samples, const Drop & drop);

// The longest time the robot stood still between start and end. Speed is the
// displacement over the last window seconds, not the instantaneous twist: a
// trot surges and stalls within every stride, so the twist of a walking Go2
// regularly dips below the threshold.
double longest_halt(
  const std::vector<Sample> & samples, double start, double end,
  double threshold = HALT_SPEED, double window = HALT_WINDOW);

// How far from the obstacle the robot was when it began to dodge: at the first
// sample after the drop more than offset to either side of the line it was
// driving along. Empty if it never left that line.
std::optional<double> onset_clearance(
  const std::vector<Sample> & samples, const Drop & drop, double offset = ONSET_OFFSET);

// The seconds spent in action between start and end. Transitions are in time
// order, each holding until the next; before the first one the collision
// monitor is doing nothing.
double time_in(
  const std::vector<Transition> & transitions, int action, double start, double end);

// The metrics of one leg that had an obstacle dropped into it. Stopping and the
// collision monitor are judged from the drop until the robot got past the
// obstacle, or until end if it never did. Clearance is judged over everything
// after the drop.
Metrics score(
  const std::vector<Sample> & samples, const std::vector<Transition> & transitions,
  const Drop & drop, double end, const std::string & outcome, int recoveries);

// Why a scored leg falls short of the bar; empty when it passes.
std::vector<std::string> failures(const Metrics & metrics);

// Why an obstacle size across cannot be dropped at (x, y), or empty when it
// can: outside the world's walls, against one of its shapes, within keep_away
// of a robot's centre, or within keep_away of an obstacle already dropped.
std::string drop_blocker(
  double x, double y, double size, const World & world,
  const std::vector<Point> & robots, const std::vector<Shape> & dropped, double keep_away);

// The SDF of a static obstacle with shape's footprint, height tall. The model's
// origin is its centre, so spawn it at z = height / 2. It carries a visual as
// well as a collision because the Velodyne is a gpu_lidar, which ranges against
// the rendered scene rather than the physics one.
std::string obstacle_sdf(const Shape & shape, double height);

}  // namespace avoidance
}  // namespace go2_nav
