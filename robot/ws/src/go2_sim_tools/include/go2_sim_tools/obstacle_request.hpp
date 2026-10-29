// Copyright 2026 INF3995-102
//
// What /spawn_obstacle and /remove_obstacle decide, free of ROS and Gazebo:
// where an obstacle goes, whether it may go there, and what it is called.
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "go2_sim_tools/avoidance.hpp"
#include "go2_sim_tools/world_geometry.hpp"

namespace go2_sim_tools
{
namespace bridge
{
constexpr double DEFAULT_SIZE = 0.5;
constexpr double DEFAULT_HEIGHT = 1.0;
constexpr double DEFAULT_LEAD = 1.5;
// A robot that covered less than this in the last second is standing still,
// and the obstacle goes along its body's heading instead.
constexpr double MIN_TRAVEL = 0.1;

// A SpawnObstacle request, as it arrives: zero or empty means the default.
struct Request
{
  std::string robot_id;
  bool at_position{false};
  double x{0.0};
  double y{0.0};
  std::string shape;
  double size{0.0};
  double height{0.0};
  double lead{0.0};
  double offset{0.0};
  bool force{false};
};

// The obstacle to spawn, or why not.
struct Placement
{
  std::optional<Shape> shape;
  double height{0.0};
  std::string reason;
};

// Where request puts an obstacle called name: in front of the robot whose
// recent samples are given, or at its x, y. Unless force, it must follow the
// random generator's placement rules against world, the robots and dropped.
Placement place(
  const Request & request, const std::vector<avoidance::Sample> & robot, const World & world,
  const std::vector<Point> & robots, const std::vector<Shape> & dropped,
  const std::string & name);

// The robot robot_id means among known: itself, or the only one known when
// it is empty. The second member says why there is none.
std::pair<std::optional<std::string>, std::string> choose_robot(
  const std::string & robot_id, const std::vector<std::string> & known);

// What the bridge has spawned.
class Registry
{
public:
  // The next obstacle_N that neither the registry nor taken holds.
  std::string next_name(const std::function<bool(const std::string &)> & taken);

  void add(const Shape & shape);
  void forget(const std::string & name);

  // The names to remove: name alone, or every one for an empty name. The
  // second member says why there is none, for a name it never spawned.
  std::pair<std::vector<std::string>, std::string> to_remove(const std::string & name) const;

  bool holds(const std::string & name) const;
  const std::vector<Shape> & shapes() const {return shapes_;}

private:
  std::vector<Shape> shapes_;
  int counter_{0};
};
}  // namespace bridge
}  // namespace go2_sim_tools
