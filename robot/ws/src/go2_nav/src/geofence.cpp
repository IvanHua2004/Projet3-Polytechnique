// Copyright 2026 INF3995-102
#include "go2_nav/geofence.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace go2_nav
{
namespace
{
constexpr double SAME_VERTEX = 1e-9;
constexpr double NO_AREA = 1e-9;
constexpr double TOLERANCE = 1e-9;
constexpr double FULL_TURN = 2.0 * M_PI;
constexpr double TURN_TOLERANCE = 1e-6;
// Spacing of the points tried for a free entry point (m).
constexpr double SAMPLE_STEP = 0.1;
// A sine: float32 messages bend a straight vertex by about 1e-6.
constexpr double STRAIGHT_SINE = 1e-5;

double cross(const ZonePoint & o, const ZonePoint & a, const ZonePoint & b)
{
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

double signed_area(const std::vector<ZonePoint> & points)
{
  double twice = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const ZonePoint & a = points[i];
    const ZonePoint & b = points[(i + 1) % points.size()];
    twice += a.x * b.y - b.x * a.y;
  }
  return twice / 2.0;
}

ZonePoint nearest_on_segment(const ZonePoint & a, const ZonePoint & b, const ZonePoint & point)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double t = std::clamp(
    ((point.x - a.x) * dx + (point.y - a.y) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
  return {a.x + t * dx, a.y + t * dy};
}

std::vector<ZonePoint> without_repeats(const std::vector<ZonePoint> & vertices)
{
  const auto same = [](const ZonePoint & a, const ZonePoint & b) {
      return std::hypot(a.x - b.x, a.y - b.y) <= SAME_VERTEX;
    };
  std::vector<ZonePoint> points;
  points.reserve(vertices.size());
  for (const ZonePoint & vertex : vertices) {
    if (points.empty() || !same(vertex, points.back())) {
      points.push_back(vertex);
    }
  }
  while (points.size() > 1 && same(points.front(), points.back())) {
    points.pop_back();
  }
  return points;
}

// Every turn goes left (or straight on) and they add up to one full turn: a star turns left
// twice around, and a spike turns straight back.
bool convex(const std::vector<ZonePoint> & points)
{
  double turning = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const ZonePoint & previous = points[(i + points.size() - 1) % points.size()];
    const ZonePoint & current = points[i];
    const ZonePoint & next = points[(i + 1) % points.size()];
    const double turn = cross(previous, current, next);
    const double along = (current.x - previous.x) * (next.x - current.x) +
      (current.y - previous.y) * (next.y - current.y);
    const double slack = TOLERANCE + STRAIGHT_SINE *
      std::hypot(current.x - previous.x, current.y - previous.y) *
      std::hypot(next.x - current.x, next.y - current.y);
    if (turn < -slack || (along < 0.0 && std::abs(turn) <= slack)) {
      return false;
    }
    turning += std::atan2(std::max(turn, 0.0), along);
  }
  return std::abs(turning - FULL_TURN) <= TURN_TOLERANCE;
}

std::optional<Geofence> refuse(std::string * why, const char * reason)
{
  if (why != nullptr) {
    *why = reason;
  }
  return std::nullopt;
}
}  // namespace

Geofence::Geofence(std::vector<ZonePoint> vertices)
: vertices_(std::move(vertices))
{
  edges_.reserve(vertices_.size());
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    const ZonePoint & a = vertices_[i];
    const ZonePoint & b = vertices_[(i + 1) % vertices_.size()];
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    const double nx = -(b.y - a.y) / length;
    const double ny = (b.x - a.x) / length;
    edges_.push_back({nx, ny, -(nx * a.x + ny * a.y)});
  }
}

std::optional<Geofence> Geofence::from(
  const std::vector<ZonePoint> & vertices, std::string * why)
{
  if (vertices.size() < 3) {
    return refuse(why, "La zone doit avoir au moins 3 sommets");
  }
  for (const ZonePoint & vertex : vertices) {
    if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y)) {
      return refuse(why, "Les sommets de la zone doivent avoir des coordonnées finies");
    }
  }
  std::vector<ZonePoint> points = without_repeats(vertices);
  const double area = points.size() < 3 ? 0.0 : signed_area(points);
  if (std::abs(area) < NO_AREA) {
    return refuse(why, "La zone n'a pas de surface");
  }
  if (area < 0.0) {
    std::reverse(points.begin(), points.end());
  }
  if (!convex(points)) {
    return refuse(why, "La zone doit être convexe");
  }
  return Geofence(std::move(points));
}

double Geofence::area() const
{
  return signed_area(vertices_);
}

double Geofence::depth(const ZonePoint & point) const
{
  double nearest = std::numeric_limits<double>::infinity();
  for (const Edge & edge : edges_) {
    nearest = std::min(nearest, edge.distance(point));
  }
  return nearest;
}

bool Geofence::contains(const ZonePoint & point, double margin) const
{
  const double least = margin - TOLERANCE;
  return std::all_of(
    edges_.begin(), edges_.end(), [&](const Edge & edge) {return edge.distance(point) >= least;});
}

std::optional<Geofence> Geofence::shrunk(double margin) const
{
  if (margin <= 0.0) {
    return *this;
  }
  // Clipped by each edge's half-plane moved inwards (Sutherland-Hodgman).
  std::vector<ZonePoint> polygon = vertices_;
  for (std::size_t e = 0; e < edges_.size() && !polygon.empty(); ++e) {
    const auto inside_by = [&](const ZonePoint & point) {
        return edges_[e].distance(point) - margin;
      };
    std::vector<ZonePoint> clipped;
    clipped.reserve(polygon.size() + 1);
    for (std::size_t j = 0; j < polygon.size(); ++j) {
      const ZonePoint & previous = polygon[(j + polygon.size() - 1) % polygon.size()];
      const ZonePoint & current = polygon[j];
      const double previous_by = inside_by(previous);
      const double current_by = inside_by(current);
      if ((previous_by >= 0.0) != (current_by >= 0.0)) {
        const double t = previous_by / (previous_by - current_by);
        clipped.push_back(
          {previous.x + t * (current.x - previous.x), previous.y + t * (current.y - previous.y)});
      }
      if (current_by >= 0.0) {
        clipped.push_back(current);
      }
    }
    polygon = std::move(clipped);
  }
  return from(polygon);
}

bool Geofence::fits(double margin) const
{
  return shrunk(margin).has_value();
}

ZonePoint Geofence::nearest_point(const ZonePoint & point) const
{
  if (contains(point)) {
    return point;
  }
  ZonePoint best = vertices_.front();
  double best_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    const ZonePoint candidate =
      nearest_on_segment(vertices_[i], vertices_[(i + 1) % vertices_.size()], point);
    const double distance = std::hypot(candidate.x - point.x, candidate.y - point.y);
    if (distance < best_distance) {
      best_distance = distance;
      best = candidate;
    }
  }
  return best;
}

std::optional<ZonePoint> Geofence::entry_point(const ZonePoint & point, double margin) const
{
  const std::optional<Geofence> target = shrunk(margin);
  if (!target) {
    return std::nullopt;
  }
  return target->nearest_point(point);
}

std::optional<ZonePoint> Geofence::entry_point(
  const ZonePoint & point, double margin, const std::vector<ZonePoint> & taken,
  double clearance) const
{
  const std::optional<Geofence> target = shrunk(margin);
  if (!target) {
    return std::nullopt;
  }
  const ZonePoint nearest = target->nearest_point(point);
  const auto free = [&](const ZonePoint & candidate) {
      return std::all_of(
        taken.begin(), taken.end(), [&](const ZonePoint & other) {
          return std::hypot(candidate.x - other.x, candidate.y - other.y) >= clearance;
        });
    };
  if (free(nearest)) {
    return nearest;
  }
  // Candidates every SAMPLE_STEP along the shrunk zone's edges, then on a grid inside it; the
  // distance is checked first, as it rules out most of them.
  std::optional<ZonePoint> best;
  double best_distance = std::numeric_limits<double>::infinity();
  const auto consider = [&](const ZonePoint & candidate, bool inside) {
      const double distance = std::hypot(candidate.x - point.x, candidate.y - point.y);
      if (distance < best_distance && (inside || target->contains(candidate)) && free(candidate)) {
        best_distance = distance;
        best = candidate;
      }
    };
  const std::vector<ZonePoint> & corners = target->vertices_;
  for (std::size_t i = 0; i < corners.size(); ++i) {
    const ZonePoint & a = corners[i];
    const ZonePoint & b = corners[(i + 1) % corners.size()];
    const int steps = std::max(1, static_cast<int>(std::hypot(b.x - a.x, b.y - a.y) / SAMPLE_STEP));
    for (int k = 0; k < steps; ++k) {
      const double t = static_cast<double>(k) / steps;
      consider({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)}, true);
    }
  }
  double low_x = corners.front().x;
  double high_x = low_x;
  double low_y = corners.front().y;
  double high_y = low_y;
  for (const ZonePoint & corner : corners) {
    low_x = std::min(low_x, corner.x);
    high_x = std::max(high_x, corner.x);
    low_y = std::min(low_y, corner.y);
    high_y = std::max(high_y, corner.y);
  }
  for (double x = low_x; x <= high_x; x += SAMPLE_STEP) {
    for (double y = low_y; y <= high_y; y += SAMPLE_STEP) {
      consider({x, y}, false);
    }
  }
  return best ? best : nearest;
}

bool Geofence::within(const Geofence & other) const
{
  return std::all_of(
    vertices_.begin(), vertices_.end(),
    [&other](const ZonePoint & vertex) {return other.contains(vertex);});
}

std::optional<std::pair<double, double>> Geofence::row_span(double y) const
{
  double low = std::numeric_limits<double>::infinity();
  double high = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    const ZonePoint & a = vertices_[i];
    const ZonePoint & b = vertices_[(i + 1) % vertices_.size()];
    if (y < std::min(a.y, b.y) || y > std::max(a.y, b.y)) {
      continue;
    }
    if (a.y == b.y) {
      low = std::min({low, a.x, b.x});
      high = std::max({high, a.x, b.x});
      continue;
    }
    const double x = a.x + (y - a.y) / (b.y - a.y) * (b.x - a.x);
    low = std::min(low, x);
    high = std::max(high, x);
  }
  if (low > high) {
    return std::nullopt;
  }
  return std::make_pair(low, high);
}

std::optional<ZonePoint> shared_entry_point(
  const Geofence & zone, std::vector<NamedPoint> robots, const std::string & me,
  double body_margin, double depth, double clearance)
{
  std::sort(
    robots.begin(), robots.end(),
    [](const NamedPoint & a, const NamedPoint & b) {return a.name < b.name;});
  std::vector<ZonePoint> taken;
  for (const NamedPoint & robot : robots) {
    if (robot.name != me && zone.contains(robot.point, body_margin)) {
      taken.push_back(robot.point);
    }
  }
  for (const NamedPoint & robot : robots) {
    if (robot.name != me && zone.contains(robot.point, body_margin)) {
      continue;
    }
    const auto entry = zone.entry_point(robot.point, depth, taken, clearance);
    if (!entry || robot.name == me) {
      return entry;
    }
    taken.push_back(*entry);
  }
  return std::nullopt;
}

std::optional<ZonePoint> shared_entry_point(
  const Geofence & zone, std::vector<NamedPoint> robots, const std::string & me,
  double robot_radius)
{
  return shared_entry_point(
    zone, std::move(robots), me, robot_radius, entry_depth(robot_radius),
    2.0 * robot_radius + ENTRY_CLEARANCE_MARGIN);
}
}  // namespace go2_nav
