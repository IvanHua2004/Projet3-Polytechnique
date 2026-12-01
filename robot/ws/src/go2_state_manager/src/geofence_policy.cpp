// Copyright 2026 INF3995-102
#include "go2_state_manager/geofence_policy.hpp"

#include <algorithm>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "go2_state_manager/pose_math.hpp"

namespace go2_state_manager
{

namespace
{

bool same_zone(
  const std::optional<go2_nav::Geofence> & a, const std::optional<go2_nav::Geofence> & b)
{
  if (!a || !b) {
    return !a && !b;
  }
  const auto & u = a->vertices();
  const auto & v = b->vertices();
  return std::equal(
    u.begin(), u.end(), v.begin(), v.end(),
    [](const go2_nav::ZonePoint & p, const go2_nav::ZonePoint & q) {
      return p.x == q.x && p.y == q.y;
    });
}

}  // namespace

void GeofencePolicy::configure(
  double robot_radius, const std::vector<double> & operating_area_bounds)
{
  robot_radius_ = robot_radius;
  operating_area_.reset();
  if (!operating_area_bounds.empty()) {
    std::string why;
    operating_area_ = operating_area_bounds.size() == OPERATING_AREA_SIZE ?
      go2_nav::Geofence::from(
      {{operating_area_bounds[0], operating_area_bounds[1]},
        {operating_area_bounds[2], operating_area_bounds[1]},
        {operating_area_bounds[2], operating_area_bounds[3]},
        {operating_area_bounds[0], operating_area_bounds[3]}}, &why) :
      std::nullopt;
    if (!operating_area_) {
      throw std::invalid_argument(
              "operating_area must be [min_x, min_y, max_x, max_y], as floats" +
              (why.empty() ? std::string() : ": " + why));
    }
  }
}

std::string GeofencePolicy::refusal(
  const std::vector<geometry_msgs::msg::Point> & vertices,
  std::optional<go2_nav::Geofence> & parsed) const
{
  parsed.reset();
  if (vertices.empty()) {
    return "";
  }
  std::vector<go2_nav::ZonePoint> points;
  points.reserve(vertices.size());
  for (const auto & vertex : vertices) {
    points.push_back({vertex.x, vertex.y});
  }
  std::string why;
  std::optional<go2_nav::Geofence> candidate = go2_nav::Geofence::from(points, &why);
  if (!candidate) {
    return why;
  }
  if (candidate->area() < MIN_GEOFENCE_AREA - GEOFENCE_AREA_TOLERANCE) {
    return "La zone doit couvrir au moins " + french_decimal(MIN_GEOFENCE_AREA) + " m², et non " +
           french_decimal(candidate->area()) + " m²";
  }
  const double depth = go2_nav::entry_depth(robot_radius_);
  if (!candidate->fits(depth)) {
    return "La zone est trop étroite pour le robot : il faut plus de " +
           french_decimal(2.0 * depth) + " m entre deux côtés opposés";
  }
  if (operating_area_ && !candidate->within(*operating_area_)) {
    return "La zone doit tenir dans l'aire d'opération";
  }
  parsed = std::move(candidate);
  return "";
}

bool GeofencePolicy::same_as_current(const std::optional<go2_nav::Geofence> & candidate) const
{
  return same_zone(candidate, zone_);
}

void GeofencePolicy::set_zone(go2_nav::Geofence zone)
{
  zone_ = std::move(zone);
  reentry_pending_ = true;
}

bool GeofencePolicy::clear()
{
  reentry_pending_ = false;
  if (!zone_) {
    return false;
  }
  zone_.reset();
  return true;
}

std::optional<std::size_t> GeofencePolicy::first_waypoint_outside(
  const std::vector<geometry_msgs::msg::Point> & waypoints, std::size_t from) const
{
  if (!zone_) {
    return std::nullopt;
  }
  for (std::size_t i = from; i < waypoints.size(); ++i) {
    if (!zone_->contains({waypoints[i].x, waypoints[i].y}, robot_radius_)) {
      return i;
    }
  }
  return std::nullopt;
}

bool GeofencePolicy::can_reenter(
  bool idle_without_pending_mission, bool battery_unavailable, bool nav_ready) const
{
  if (!reentry_pending_ || !zone_) {
    return false;
  }
  if (!idle_without_pending_mission || battery_unavailable) {
    return false;
  }
  return nav_ready;
}

bool GeofencePolicy::contains_robot(const go2_nav::ZonePoint & position) const
{
  return zone_.has_value() && zone_->contains(position, robot_radius_);
}

std::optional<go2_nav::Geofence> GeofencePolicy::shrunk_if_inside(
  const std::optional<go2_nav::ZonePoint> & position) const
{
  if (zone_ && position && zone_->contains(*position, robot_radius_)) {
    return zone_->shrunk(robot_radius_);
  }
  return std::nullopt;
}

double GeofencePolicy::robot_radius() const
{
  return robot_radius_;
}

const std::optional<go2_nav::Geofence> & GeofencePolicy::zone() const
{
  return zone_;
}

void GeofencePolicy::set_operating_area(std::optional<go2_nav::Geofence> area)
{
  operating_area_ = std::move(area);
}

bool GeofencePolicy::reentry_pending() const
{
  return reentry_pending_;
}

void GeofencePolicy::set_reentry_pending(bool pending)
{
  reentry_pending_ = pending;
}

bool GeofencePolicy::entering() const
{
  return entering_;
}

void GeofencePolicy::set_entering(bool entering)
{
  entering_ = entering;
}

}  // namespace go2_state_manager
