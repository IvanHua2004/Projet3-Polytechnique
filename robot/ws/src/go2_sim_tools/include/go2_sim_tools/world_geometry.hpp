// Copyright 2026 INF3995-102
//
// A Gazebo world file, read and rasterised the way Nav2's global costmap sees
// it, for choosing and checking goals before they are sent.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace go2_sim_tools
{
constexpr double GRID_RESOLUTION = 0.05;
constexpr double ROBOT_RADIUS = 0.35;
constexpr double WAYPOINT_CLEARANCE = 0.9;
constexpr double MIN_WAYPOINT_SPACING = 2.5;

constexpr double MIN_CORRIDOR = 1.2;

using Point = std::pair<double, double>;

struct Shape
{
  enum class Kind { BOX, CYLINDER };

  std::string name;
  Kind kind{Kind::BOX};
  double x{0.0};
  double y{0.0};
  double size_x{0.0};   // box only
  double size_y{0.0};   // box only
  double yaw{0.0};      // box only
  double radius{0.0};   // cylinder only

  static Shape box(
    std::string name, double x, double y, double size_x, double size_y, double yaw);
  static Shape cylinder(std::string name, double x, double y, double radius);

  bool hits(double px, double py, double pad = 0.0) const;
};


bool overlaps(const Shape & shape, const Shape & other, double pad = 0.0);

bool is_wall(const Shape & shape);


// The obstacles on the floor and the box that bounds them, centred on
// (center_x, center_y) and reaching half_x and half_y either side.
struct World
{
  std::string name;
  std::vector<Shape> shapes;
  double half_x{0.0};
  double half_y{0.0};
  double center_x{0.0};
  double center_y{0.0};
};

// Collisions whose top is no higher than this are floor, walked on.
constexpr double FLOOR_TOP = 0.05;
// Collisions whose underside is higher than this are a roof, walked under: a
// standing Go2 is about 0.4 m tall to the top of its lidar.
constexpr double OVERHEAD = 0.6;


// Boxes and cylinders that stand on the floor and reach the robot's height, one for each
// collision, named after its model, or after the collision when the model has several.
World read_world(const std::string & path);

// How far a model on GZ_SIM_RESOURCE_PATH reaches from its origin on the
// floor, by its box and cylinder collisions; nothing for an unknown model, or
// one with no such collision.
std::optional<double> model_reach(const std::string & model);


class Floor
{
public:
  using Grid = std::vector<std::vector<bool>>;

  explicit Floor(const std::string & path, double pad = ROBOT_RADIUS);
  explicit Floor(World world, double pad = ROBOT_RADIUS);

  const std::vector<Shape> & shapes() const {return world_.shapes;}
  double half_x() const {return world_.half_x;}
  double half_y() const {return world_.half_y;}
  int nx() const {return nx_;}
  int ny() const {return ny_;}

  bool occupied(int ix, int iy) const {return grid_[ix][iy];}

  Point to_world(int ix, int iy) const;

  std::pair<int, int> to_grid(double x, double y) const;

  bool inside(double x, double y) const;

  const Shape * obstructed(double x, double y, double pad = 0.0) const;

  const Grid & reachable_from(Point start);

  std::size_t floods() const {return reachable_.size();}

  std::pair<bool, std::string> status(double x, double y, Point start = {0.0, 0.0});

  std::vector<Point> waypoints(
    Point start = {0.0, 0.0}, double clearance = WAYPOINT_CLEARANCE,
    double spacing = MIN_WAYPOINT_SPACING);

private:
  Grid flood(Point start) const;

  std::optional<std::pair<int, int>> free_cell_near(Point start, double search = 0.6) const;

  World world_;
  double pad_;
  int nx_;
  int ny_;
  Grid grid_;
  std::map<std::pair<int, int>, Grid> reachable_;
};

std::string fixed(double value, int digits);
}  // namespace go2_sim_tools
