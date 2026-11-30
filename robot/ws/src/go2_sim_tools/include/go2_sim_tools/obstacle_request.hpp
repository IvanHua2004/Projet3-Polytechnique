// Copyright 2026 INF3995-102
//
// What /spawn_obstacle and /remove_obstacle decide, free of ROS and Gazebo:
// where an obstacle goes, whether it may go there, and what it is called.
#pragma once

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

constexpr double MIN_TRAVEL = 0.1;

constexpr double ON_A_ROBOT = 0.4;

constexpr char PANEL_BOX[] = "obstacle_box";
constexpr char PANEL_CYLINDER[] = "obstacle_cylinder";

std::optional<Shape> panel_obstacle(const std::string & name, double x, double y, double yaw);

struct Request
{
  std::string robot_id;
  bool at_position{false};
  double x{0.0};
  double y{0.0};
  std::string shape;
  std::string color;
  double size{0.0};
  double height{0.0};
  double lead{0.0};
  double offset{0.0};
  bool force{false};
  // A model to place instead of a shape, and how far it reaches from its
  // origin (model_reach), which the caller looks up.
  std::string model;
  double model_reach{0.0};
};

struct Placement
{
  std::optional<Shape> shape;
  double height{0.0};
  avoidance::Color color{avoidance::DEFAULT_COLOR};
  // Empty for a box or a cylinder.
  std::string model;
  std::string reason;
};

Placement place(
  const Request & request, const std::vector<avoidance::Sample> & robot, const World & world,
  const std::vector<Point> & robots, const std::vector<Shape> & dropped,
  const std::string & name);

std::pair<std::optional<std::string>, std::string> choose_robot(
  const std::string & robot_id, const std::vector<std::string> & known);

class Registry
{
public:
  std::string candidate(int skip = 0) const;

  void add(const Shape & shape);
  void forget(const std::string & name);

  std::pair<std::vector<std::string>, std::string> to_remove(
    const std::string & name, const std::vector<Shape> & panel = {}) const;

  bool holds(const std::string & name) const;
  const std::vector<Shape> & shapes() const {return shapes_;}

private:
  std::vector<Shape> shapes_;
  int counter_{0};
};
}  // namespace bridge
}  // namespace go2_sim_tools
