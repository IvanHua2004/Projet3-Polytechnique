// Copyright 2026 INF3995-102
#include "go2_nav/world_geometry.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace go2_nav
{
namespace
{
// The first element called name below parent, depth first, as ElementTree's
// ".//name" finds it.
const tinyxml2::XMLElement * find_descendant(
  const tinyxml2::XMLElement * parent, const char * name)
{
  for (auto * child = parent->FirstChildElement(); child; child = child->NextSiblingElement()) {
    if (std::strcmp(child->Name(), name) == 0) {
      return child;
    }
    if (const auto * found = find_descendant(child, name)) {
      return found;
    }
  }
  return nullptr;
}

std::vector<double> numbers(const tinyxml2::XMLElement * element, const std::string & what)
{
  if (element == nullptr || element->GetText() == nullptr) {
    throw std::runtime_error("missing " + what);
  }
  std::istringstream text(element->GetText());
  std::vector<double> values;
  for (double value; text >> value; ) {
    values.push_back(value);
  }
  return values;
}

std::string at(double x, double y)
{
  return "(" + fixed(x, 2) + ", " + fixed(y, 2) + ")";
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

bool is_wall(const Shape & shape)
{
  return shape.name.rfind("wall", 0) == 0;
}

World read_world(const std::string & path)
{
  tinyxml2::XMLDocument document;
  if (document.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error(document.ErrorStr());
  }
  const auto * sdf = document.FirstChildElement("sdf");
  const auto * world = sdf ? sdf->FirstChildElement("world") : nullptr;
  if (world == nullptr) {
    throw std::runtime_error("no <world> element");
  }

  World result;
  result.name = world->Attribute("name") ? world->Attribute("name") : "";
  for (auto * model = world->FirstChildElement("model"); model;
    model = model->NextSiblingElement("model"))
  {
    const std::string name = model->Attribute("name") ? model->Attribute("name") : "";
    if (name == "ground_plane") {
      continue;
    }
    const auto pose = numbers(model->FirstChildElement("pose"), "pose of " + name);
    const auto * collision = find_descendant(model, "collision");
    const auto * geometry = collision ? collision->FirstChildElement("geometry") : nullptr;
    if (pose.size() != 6 || geometry == nullptr) {
      throw std::runtime_error("model " + name + " has no pose or no collision geometry");
    }
    if (const auto * box = geometry->FirstChildElement("box")) {
      const auto size = numbers(box->FirstChildElement("size"), "box size of " + name);
      if (size.size() < 2) {
        throw std::runtime_error("model " + name + " has a malformed box size");
      }
      result.shapes.push_back(Shape::box(name, pose[0], pose[1], size[0], size[1], pose[5]));
    } else {
      const auto * cylinder = geometry->FirstChildElement("cylinder");
      const auto radius = numbers(
        cylinder ? cylinder->FirstChildElement("radius") : nullptr, "radius of " + name);
      if (radius.empty()) {
        throw std::runtime_error("model " + name + " has a malformed radius");
      }
      result.shapes.push_back(Shape::cylinder(name, pose[0], pose[1], radius[0]));
    }
  }

  bool any_box = false;
  for (const Shape & shape : result.shapes) {
    if (shape.kind == Shape::Kind::BOX) {
      result.half_x = std::max(result.half_x, std::abs(shape.x) + shape.size_x / 2);
      result.half_y = std::max(result.half_y, std::abs(shape.y) + shape.size_y / 2);
      any_box = true;
    }
  }
  if (!any_box) {
    throw std::runtime_error("no walls: a world needs at least one box to bound it");
  }
  return result;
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
  for (int ix = 0; ix < nx_; ++ix) {
    for (int iy = 0; iy < ny_; ++iy) {
      const auto [x, y] = to_world(ix, iy);
      grid_[ix][iy] = obstructed(x, y, pad_) != nullptr;
    }
  }
}

Point Floor::to_world(int ix, int iy) const
{
  return {-world_.half_x + ix * GRID_RESOLUTION, -world_.half_y + iy * GRID_RESOLUTION};
}

std::pair<int, int> Floor::to_grid(double x, double y) const
{
  // Truncation toward zero, like Python's int(): a point just outside the low
  // edge still lands in cell 0.
  return {
    static_cast<int>((x + world_.half_x) / GRID_RESOLUTION),
    static_cast<int>((y + world_.half_y) / GRID_RESOLUTION)};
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
    return {false, at(x, y) + " is outside the world, which spans x +/-" +
      fixed(world_.half_x, 2) + " m and y +/-" + fixed(world_.half_y, 2) + " m"};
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
}  // namespace go2_nav
