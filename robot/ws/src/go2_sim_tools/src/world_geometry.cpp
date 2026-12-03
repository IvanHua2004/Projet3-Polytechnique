// Copyright 2026 INF3995-102
#include "go2_sim_tools/world_geometry.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <iomanip>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gz/math/Pose3.hh>
#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/ParserConfig.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

namespace go2_sim_tools
{
namespace
{

std::vector<const sdf::Collision *> collisions_of(const sdf::Model & model)
{
  std::vector<const sdf::Collision *> collisions;
  for (uint64_t i = 0; i < model.LinkCount(); ++i) {
    const sdf::Link * link = model.LinkByIndex(i);
    for (uint64_t j = 0; j < link->CollisionCount(); ++j) {
      collisions.push_back(link->CollisionByIndex(j));
    }
  }
  return collisions;
}

gz::math::Pose3d resolve(
  const sdf::SemanticPose & semantic, const std::string & frame, const std::string & name)
{
  gz::math::Pose3d pose;
  const sdf::Errors errors = semantic.Resolve(pose, frame);
  if (!errors.empty()) {
    throw std::runtime_error("cannot place model " + name + ": " + errors.front().Message());
  }
  return pose;
}

std::string at(double x, double y)
{
  return "(" + fixed(x, 2) + ", " + fixed(y, 2) + ")";
}

// How far a shape, grown by pad as Shape::hits grows it, reaches from its
// centre along x and along y.
std::pair<double, double> reach(const Shape & shape, double pad = 0.0)
{
  if (shape.kind == Shape::Kind::CYLINDER) {
    return {shape.radius + pad, shape.radius + pad};
  }
  const double c = std::abs(std::cos(shape.yaw));
  const double s = std::abs(std::sin(shape.yaw));
  const double along = shape.size_x / 2 + pad;
  const double across = shape.size_y / 2 + pad;
  return {c * along + s * across, s * along + c * across};
}
}  // namespace

Shape Shape::box(
  std::string name, double x, double y, double size_x, double size_y, double yaw)
{
  Shape shape;
  shape.name = std::move(name);
  shape.kind = Kind::BOX;
  shape.x = x;
  shape.y = y;
  shape.size_x = size_x;
  shape.size_y = size_y;
  shape.yaw = yaw;
  return shape;
}

Shape Shape::cylinder(std::string name, double x, double y, double radius)
{
  Shape shape;
  shape.name = std::move(name);
  shape.kind = Kind::CYLINDER;
  shape.x = x;
  shape.y = y;
  shape.radius = radius;
  return shape;
}

bool Shape::hits(double px, double py, double pad) const
{
  if (kind == Kind::CYLINDER) {
    return std::hypot(px - x, py - y) <= radius + pad;
  }
  const double dx = px - x;
  const double dy = py - y;
  const double along = dx * std::cos(yaw) + dy * std::sin(yaw);
  const double across = -dx * std::sin(yaw) + dy * std::cos(yaw);
  return std::abs(along) <= size_x / 2 + pad && std::abs(across) <= size_y / 2 + pad;
}

bool overlaps(const Shape & shape, const Shape & other, double pad)
{
  std::vector<Point> points{{shape.x, shape.y}};
  if (shape.kind == Shape::Kind::CYLINDER) {
    for (int i = 0; i < 16; ++i) {
      const double angle = i * M_PI / 8;
      points.emplace_back(
        shape.x + shape.radius * std::cos(angle), shape.y + shape.radius * std::sin(angle));
    }
  } else {
    for (double sx : {-0.5, 0.0, 0.5}) {
      for (double sy : {-0.5, 0.0, 0.5}) {
        const double lx = sx * shape.size_x;
        const double ly = sy * shape.size_y;
        points.emplace_back(
          shape.x + lx * std::cos(shape.yaw) - ly * std::sin(shape.yaw),
          shape.y + lx * std::sin(shape.yaw) + ly * std::cos(shape.yaw));
      }
    }
  }
  return std::any_of(
    points.begin(), points.end(),
    [&](const Point & p) {return other.hits(p.first, p.second, pad);});
}

namespace
{

std::string find_model_file(const std::string & uri)
{
  const std::string prefix = "model://";
  const char * paths = std::getenv("GZ_SIM_RESOURCE_PATH");
  if (paths == nullptr || uri.rfind(prefix, 0) != 0) {
    return "";
  }
  const std::string relative = uri.substr(prefix.size());
  std::stringstream directories(paths);
  std::string directory;
  while (std::getline(directories, directory, ':')) {
    if (directory.empty()) {
      continue;
    }
    const std::filesystem::path candidate = std::filesystem::path(directory) / relative;
    if (std::filesystem::exists(candidate)) {
      return candidate.string();
    }
  }
  return "";
}

// The boxes and cylinders a model stands on the floor with, one per collision.
void add_shapes(const sdf::Model & model, std::vector<Shape> & shapes)
{
  const std::string & name = model.Name();
  if (name == "ground_plane") {
    return;
  }
  // None at all: paint on the floor, or anything else only seen.
  const std::vector<const sdf::Collision *> collisions = collisions_of(model);
  if (collisions.empty()) {
    return;
  }
  const gz::math::Pose3d placed = resolve(model.SemanticPose(), "world", name);
  for (const sdf::Collision * collision : collisions) {
    // A model built of several parts, as tunnels.sdf's walls are, names each
    // after its collision.
    const std::string & part = collisions.size() > 1 ? collision->Name() : name;
    const sdf::Geometry & geometry = *collision->Geom();
    // The ground, and terrain the robot walks over, like tunnels.sdf's hills.
    if (geometry.MeshShape() || geometry.PlaneShape() || geometry.HeightmapShape()) {
      continue;
    }
    const gz::math::Pose3d pose = placed *
      resolve(collision->SemanticPose(), "__model__", part);
    Shape shape;
    double height = 0.0;
    if (const sdf::Box * box = geometry.BoxShape()) {
      shape = Shape::box(
        part, pose.Pos().X(), pose.Pos().Y(), box->Size().X(), box->Size().Y(),
        pose.Rot().Yaw());
      height = box->Size().Z();
    } else if (const sdf::Cylinder * cylinder = geometry.CylinderShape()) {
      shape = Shape::cylinder(part, pose.Pos().X(), pose.Pos().Y(), cylinder->Radius());
      height = cylinder->Length();
    } else {
      throw std::runtime_error("model " + part + " is neither a box nor a cylinder");
    }
    if (pose.Pos().Z() + height / 2 <= FLOOR_TOP || pose.Pos().Z() - height / 2 > OVERHEAD) {
      continue;
    }
    shapes.push_back(shape);
  }
}

}  // namespace

bool is_wall(const Shape & shape)
{
  return shape.name.rfind("wall", 0) == 0;
}

// Read by libsdformat, as Gazebo reads it, so the link's and the collision's
// own poses count as well as the model's.
World read_world(const std::string & path)
{
  // libsdformat would look a missing file up as a model URI and log about it.
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("no world file at " + path);
  }
  sdf::ParserConfig config;
  config.SetFindCallback(find_model_file);
  sdf::Root root;
  const sdf::Errors errors = root.Load(path, config);
  if (!errors.empty()) {
    throw std::runtime_error(path + ": " + errors.front().Message());
  }
  const sdf::World * world = root.WorldCount() > 0 ? root.WorldByIndex(0) : nullptr;
  if (world == nullptr) {
    throw std::runtime_error("no <world> element");
  }

  World result;
  result.name = world->Name();
  for (uint64_t i = 0; i < world->ModelCount(); ++i) {
    add_shapes(*world->ModelByIndex(i), result.shapes);
  }

  // Bounded by the boxes, its walls: cylinders stand inside them.
  bool any_box = false;
  double min_x = 0.0;
  double max_x = 0.0;
  double min_y = 0.0;
  double max_y = 0.0;
  for (const Shape & shape : result.shapes) {
    if (shape.kind != Shape::Kind::BOX) {
      continue;
    }
    const auto [reach_x, reach_y] = reach(shape);
    min_x = any_box ? std::min(min_x, shape.x - reach_x) : shape.x - reach_x;
    max_x = any_box ? std::max(max_x, shape.x + reach_x) : shape.x + reach_x;
    min_y = any_box ? std::min(min_y, shape.y - reach_y) : shape.y - reach_y;
    max_y = any_box ? std::max(max_y, shape.y + reach_y) : shape.y + reach_y;
    any_box = true;
  }
  if (!any_box) {
    throw std::runtime_error("no walls: a world needs at least one box to bound it");
  }
  result.center_x = (min_x + max_x) / 2;
  result.center_y = (min_y + max_y) / 2;
  result.half_x = (max_x - min_x) / 2;
  result.half_y = (max_y - min_y) / 2;
  return result;
}

std::optional<double> model_reach(const std::string & model)
{
  // A name, not a path: nothing outside the resource path's model folders.
  if (model.empty() ||
    !std::all_of(
      model.begin(), model.end(),
      [](unsigned char c) {return std::islower(c) || std::isdigit(c) || c == '_';}) ||
    find_model_file("model://" + model).empty())
  {
    return std::nullopt;
  }
  // Included as a generated world includes it, so its poses resolve the same way.
  sdf::ParserConfig config;
  config.SetFindCallback(find_model_file);
  sdf::Root root;
  const sdf::Errors errors = root.LoadSdfString(
    "<sdf version='1.9'><world name='reach'><include><uri>model://" + model +
    "</uri></include></world></sdf>", config);
  const sdf::World * world = root.WorldCount() > 0 ? root.WorldByIndex(0) : nullptr;
  if (!errors.empty() || world == nullptr || world->ModelCount() == 0) {
    return std::nullopt;
  }
  std::vector<Shape> shapes;
  try {
    add_shapes(*world->ModelByIndex(0), shapes);
  } catch (const std::runtime_error &) {
    // A sphere or a capsule: nothing the placement rules can keep clear.
    return std::nullopt;
  }
  if (shapes.empty()) {
    return std::nullopt;
  }
  double furthest = 0.0;
  for (const Shape & shape : shapes) {
    if (shape.kind == Shape::Kind::CYLINDER) {
      furthest = std::max(furthest, std::hypot(shape.x, shape.y) + shape.radius);
      continue;
    }
    const auto [reach_x, reach_y] = reach(shape);
    furthest = std::max(
      furthest, std::hypot(std::abs(shape.x) + reach_x, std::abs(shape.y) + reach_y));
  }
  return furthest;
}

Floor::Floor(const std::string & path, double pad)
: Floor(read_world(path), pad)
{
}

Floor::Floor(World world, double pad)
: world_(std::move(world)), pad_(pad),
  nx_(static_cast<int>(2 * world_.half_x / GRID_RESOLUTION)),
  ny_(static_cast<int>(2 * world_.half_y / GRID_RESOLUTION)),
  grid_(nx_, std::vector<bool>(ny_, false))
{
  // Each shape marks only the cells around it, the same cells obstructed()
  // would find. Testing every shape at every cell is slow on a world the size
  // of tunnels.sdf, and placing one obstacle builds a floor twice per robot.
  const double low_x = world_.center_x - world_.half_x;
  const double low_y = world_.center_y - world_.half_y;
  for (const Shape & shape : world_.shapes) {
    const auto [reach_x, reach_y] = reach(shape, pad_);
    const int from_x = std::max(
      0, static_cast<int>(std::floor((shape.x - reach_x - low_x) / GRID_RESOLUTION)) - 1);
    const int to_x = std::min(
      nx_ - 1, static_cast<int>(std::ceil((shape.x + reach_x - low_x) / GRID_RESOLUTION)) + 1);
    const int from_y = std::max(
      0, static_cast<int>(std::floor((shape.y - reach_y - low_y) / GRID_RESOLUTION)) - 1);
    const int to_y = std::min(
      ny_ - 1, static_cast<int>(std::ceil((shape.y + reach_y - low_y) / GRID_RESOLUTION)) + 1);
    for (int ix = from_x; ix <= to_x; ++ix) {
      for (int iy = from_y; iy <= to_y; ++iy) {
        if (!grid_[ix][iy]) {
          const auto [x, y] = to_world(ix, iy);
          grid_[ix][iy] = shape.hits(x, y, pad_);
        }
      }
    }
  }
}

Point Floor::to_world(int ix, int iy) const
{
  return {
    world_.center_x - world_.half_x + ix * GRID_RESOLUTION,
    world_.center_y - world_.half_y + iy * GRID_RESOLUTION};
}

std::pair<int, int> Floor::to_grid(double x, double y) const
{
  // Truncation toward zero, like Python's int(): a point just outside the low
  // edge still lands in cell 0.
  return {
    static_cast<int>((x - world_.center_x + world_.half_x) / GRID_RESOLUTION),
    static_cast<int>((y - world_.center_y + world_.half_y) / GRID_RESOLUTION)};
}

bool Floor::inside(double x, double y) const
{
  const auto [ix, iy] = to_grid(x, y);
  return 0 <= ix && ix < nx_ && 0 <= iy && iy < ny_;
}

const Shape * Floor::obstructed(double x, double y, double pad) const
{
  for (const Shape & shape : world_.shapes) {
    if (shape.hits(x, y, pad)) {
      return &shape;
    }
  }
  return nullptr;
}

const Floor::Grid & Floor::reachable_from(Point start)
{
  const auto key = to_grid(start.first, start.second);
  auto found = reachable_.find(key);
  if (found == reachable_.end()) {
    found = reachable_.emplace(key, flood(start)).first;
  }
  return found->second;
}

Floor::Grid Floor::flood(Point start) const
{
  Grid seen(nx_, std::vector<bool>(ny_, false));
  const auto origin = free_cell_near(start);
  if (!origin) {
    return seen;
  }
  seen[origin->first][origin->second] = true;
  std::deque<std::pair<int, int>> queue{*origin};
  const int steps[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
  while (!queue.empty()) {
    const auto [ix, iy] = queue.front();
    queue.pop_front();
    for (const auto & step : steps) {
      const int ax = ix + step[0];
      const int ay = iy + step[1];
      if (0 <= ax && ax < nx_ && 0 <= ay && ay < ny_ && !seen[ax][ay] && !grid_[ax][ay]) {
        seen[ax][ay] = true;
        queue.emplace_back(ax, ay);
      }
    }
  }
  return seen;
}

std::optional<std::pair<int, int>> Floor::free_cell_near(Point start, double search) const
{
  const auto [six, siy] = to_grid(start.first, start.second);
  const int span = static_cast<int>(search / GRID_RESOLUTION);
  std::optional<std::pair<int, std::pair<int, int>>> best;
  for (int dx = -span; dx <= span; ++dx) {
    for (int dy = -span; dy <= span; ++dy) {
      const int ix = six + dx;
      const int iy = siy + dy;
      if (ix < 0 || ix >= nx_ || iy < 0 || iy >= ny_ || grid_[ix][iy]) {
        continue;
      }
      const int distance = dx * dx + dy * dy;
      if (!best || distance < best->first) {
        best = std::make_pair(distance, std::make_pair(ix, iy));
      }
    }
  }
  if (!best) {
    return std::nullopt;
  }
  return best->second;
}

std::pair<bool, std::string> Floor::status(double x, double y, Point start)
{
  if (!inside(x, y)) {
    return {false, at(x, y) + " is outside the world, which spans x " +
      fixed(world_.center_x - world_.half_x, 2) + " to " +
      fixed(world_.center_x + world_.half_x, 2) + " m and y " +
      fixed(world_.center_y - world_.half_y, 2) + " to " +
      fixed(world_.center_y + world_.half_y, 2) + " m"};
  }
  if (const Shape * shape = obstructed(x, y, pad_)) {
    return {false, at(x, y) + " is inside " + shape->name + ", or within the " +
      fixed(pad_, 2) + " m footprint the planner keeps around it"};
  }
  const auto [ix, iy] = to_grid(x, y);
  if (!reachable_from(start)[ix][iy]) {
    return {false, at(x, y) + " is clear floor but walled off from " +
      at(start.first, start.second)};
  }
  return {true, at(x, y) + " is reachable"};
}

std::vector<Point> Floor::waypoints(Point start, double clearance, double spacing)
{
  const Grid & seen = reachable_from(start);
  std::vector<Point> chosen;
  for (int ix = 0; ix < nx_; ix += 4) {
    for (int iy = 0; iy < ny_; iy += 4) {
      if (!seen[ix][iy]) {
        continue;
      }
      const auto [x, y] = to_world(ix, iy);
      if (obstructed(x, y, clearance) != nullptr) {
        continue;
      }
      const bool crowded = std::any_of(
        chosen.begin(), chosen.end(),
        [&, x = x, y = y](const Point & p) {
          return std::hypot(x - p.first, y - p.second) < spacing;
          });
      if (!crowded) {
        chosen.emplace_back(x, y);
      }
    }
  }

  std::vector<Point> ordered;
  Point here = start;
  while (!chosen.empty()) {
    auto next = chosen.begin();
    for (auto it = chosen.begin(); it != chosen.end(); ++it) {
      if (std::hypot(it->first - here.first, it->second - here.second) <
        std::hypot(next->first - here.first, next->second - here.second))
      {
        next = it;
      }
    }
    here = *next;
    ordered.push_back(here);
    chosen.erase(next);
  }
  return ordered;
}

std::string fixed(double value, int digits)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(digits) << value;
  return out.str();
}
}  // namespace go2_sim_tools
