// Copyright 2026 INF3995-102
//
// A Gazebo world file, read and rasterised the way Nav2's global costmap sees
// it, for choosing and checking goals before they are sent.
//
// Handles arena.sdf and anything generate_world.py emits; both use only boxes
// and cylinders. None of this can run on the physical robot, which has no world
// file to read: it sets up and inspects tests in simulation.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace go2_nav
{
constexpr double GRID_RESOLUTION = 0.05;
constexpr double ROBOT_RADIUS = 0.35;
constexpr double WAYPOINT_CLEARANCE = 0.9;
constexpr double MIN_WAYPOINT_SPACING = 2.5;
// The narrowest gap the random generator leaves between free-standing
// obstacles, MIN_CORRIDOR in go2_sim_world/scripts/generate_world.py: two
// padded footprints plus 0.5 m of floor. Keep the two in step.
constexpr double MIN_CORRIDOR = 1.2;

using Point = std::pair<double, double>;

// A yawed box or a vertical cylinder, as the world file declares it.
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

  // Whether (px, py) lies within pad metres of the shape.
  bool hits(double px, double py, double pad = 0.0) const;
};

// Whether two shapes come within pad of each other, by sampling shape: its
// centre and eight edge points for a box, its centre and sixteen rim points for
// a cylinder. A port of _overlaps in generate_world.py, so a dropped obstacle
// is judged exactly as the generator judges the ones it places.
bool overlaps(const Shape & shape, const Shape & other, double pad = 0.0);

// Whether a world model is a wall: the generator and arena.sdf both name them
// wall_*, and free-standing obstacles pillar_* or crate_*.
bool is_wall(const Shape & shape);

// Every model in a world file, and the half extents of the area its walls
// enclose.
struct World
{
  std::string name;
  std::vector<Shape> shapes;
  double half_x{0.0};
  double half_y{0.0};
};

// Read a world file. ground_plane is skipped by name: it is the floor, and the
// one model with no pose of its own. The half extents come from the boxes,
// which are the walls. Throws std::runtime_error on a file it cannot read.
World read_world(const std::string & path);

// A world rasterised at GRID_RESOLUTION, every shape padded by the robot's
// footprint, so a free cell is one the planner would let the robot stand in.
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
  // Whether the padded footprint of some shape covers cell (ix, iy).
  bool occupied(int ix, int iy) const {return grid_[ix][iy];}

  // The world coordinates of a grid cell.
  Point to_world(int ix, int iy) const;
  // The grid cell holding a world coordinate.
  std::pair<int, int> to_grid(double x, double y) const;
  // Whether a world coordinate falls inside the rasterised area.
  bool inside(double x, double y) const;
  // The first shape within pad metres of (x, y), or nullptr.
  const Shape * obstructed(double x, double y, double pad = 0.0) const;
  // The cells a robot at start can drive to. Cached per start cell, since
  // waypoints() and status() both need it.
  const Grid & reachable_from(Point start);
  // How many floods are cached, so a test can tell a repeat from a new one.
  std::size_t floods() const {return reachable_.size();}

  // Whether a robot at start can reach (x, y), and why not. The reason is
  // written to be printed as is.
  std::pair<bool, std::string> status(double x, double y, Point start = {0.0, 0.0});

  // Reachable points spread over the floor, nearest neighbour first. Every
  // fourth cell is plenty at 0.05 m; spacing then thins the survivors so the
  // result covers ground instead of clustering.
  std::vector<Point> waypoints(
    Point start = {0.0, 0.0}, double clearance = WAYPOINT_CLEARANCE,
    double spacing = MIN_WAYPOINT_SPACING);

private:
  Grid flood(Point start) const;
  // The nearest free cell to start. The robot's own cell often rasterises as
  // occupied, because the grid pads every obstacle by the full footprint
  // radius, and flooding from there would report the whole world walled off.
  std::optional<std::pair<int, int>> free_cell_near(Point start, double search = 0.6) const;

  World world_;
  double pad_;
  int nx_;
  int ny_;
  Grid grid_;
  std::map<std::pair<int, int>, Grid> reachable_;
};

// value with digits decimals, as every report here prints it.
std::string fixed(double value, int digits);
}  // namespace go2_nav
