// Copyright 2026 INF3995-102
#include "go2_state_manager/geofence_guard.hpp"

#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "go2_nav/map_reach.hpp"
#include "go2_nav/robot_frames.hpp"

namespace go2_state_manager
{
namespace
{
std::string format_number(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.2f", value);
  return text;
}

std::string format_point(const go2_nav::ZonePoint & point)
{
  return "(" + format_number(point.x) + ", " + format_number(point.y) + ")";
}
}  // namespace

GeofenceGuard::GeofenceGuard(rclcpp::Node & node, RobotBase & base, GeofencePolicy & policy)
: node_(node),
  base_(base),
  policy_(policy),
  publisher_(
    node.create_publisher<geometry_msgs::msg::PolygonStamped>(
      topics::GEOFENCE, rclcpp::QoS(1).reliable().transient_local())),
  own_map_subscription_(
    node.create_subscription<nav_msgs::msg::OccupancyGrid>(
      topics::OWN_MAP, rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {own_map_ = map;}))
{
  // None yet: a restarted state manager also clears what its subscribers kept.
  publish();
}

bool GeofenceGuard::apply(std::optional<go2_nav::Geofence> zone)
{
  // The backend sends the zone again to a robot back online: not a new zone.
  if (policy_.same_as_current(zone)) {
    return false;
  }
  if (zone) {
    policy_.set_zone(std::move(*zone));
    publish();
    const auto & active_zone = *policy_.zone();
    RCLCPP_INFO(
      node_.get_logger(), "Safety zone set: %zu vertices, %.2f m²",
      active_zone.vertices().size(), active_zone.area());
  } else {
    clear();
  }
  return true;
}

void GeofenceGuard::clear()
{
  if (!policy_.clear()) {
    return;
  }
  publish();
  RCLCPP_INFO(node_.get_logger(), "Zone de sécurité retirée");
}

void GeofenceGuard::publish()
{
  geometry_msgs::msg::PolygonStamped message;
  message.header.stamp = node_.get_clock()->now();
  message.header.frame_id = MAP_FRAME;
  if (const auto & active_zone = policy_.zone()) {
    for (const go2_nav::ZonePoint & vertex : active_zone->vertices()) {
      geometry_msgs::msg::Point32 point;
      point.x = static_cast<float>(vertex.x);
      point.y = static_cast<float>(vertex.y);
      message.polygon.points.push_back(point);
    }
  }
  publisher_->publish(message);
}

std::optional<GeofenceGuard::Entry> GeofenceGuard::entry_if_outside()
{
  const std::optional<go2_nav::ZonePoint> position = base_.position_in_map();
  if (!position) {
    return std::nullopt;  // tried again at the next tick
  }
  policy_.set_reentry_pending(false);
  if (policy_.contains_robot(*position)) {
    return std::nullopt;
  }
  const std::optional<go2_nav::ZonePoint> point = shared_entry_point(*position);
  if (!point) {
    RCLCPP_WARN(
      node_.get_logger(), "Outside the safety zone, but nowhere in it is deep enough");
    return std::nullopt;
  }
  Entry entry;
  entry.target.x = point->x;
  entry.target.y = point->y;
  entry.reason = "Outside the safety zone at " + format_point(*position) + ": entering it at " +
    format_point(*point);
  return entry;
}

std::optional<geometry_msgs::msg::Point> GeofenceGuard::moved_entry(
  const geometry_msgs::msg::Point & aimed) const
{
  // Each robot works out where the others walk in from where they stand now, but one that set off
  // earlier aimed from where it stood then: the two may aim at one point. Aimed again as they walk,
  // they agree.
  const std::optional<go2_nav::ZonePoint> position = base_.position_in_map();
  if (!position) {
    return std::nullopt;
  }
  const std::optional<go2_nav::ZonePoint> entry = shared_entry_point(*position);
  if (!entry || std::hypot(entry->x - aimed.x, entry->y - aimed.y) <= ENTRY_REAIM_DISTANCE) {
    return std::nullopt;
  }
  RCLCPP_INFO(
    node_.get_logger(), "The way into the safety zone moved: entering it at %s instead of %s",
    format_point(*entry).c_str(), format_point({aimed.x, aimed.y}).c_str());
  geometry_msgs::msg::Point moved = aimed;
  moved.x = entry->x;
  moved.y = entry->y;
  return moved;
}

std::optional<go2_nav::ZonePoint> GeofenceGuard::shared_entry_point(
  const go2_nav::ZonePoint & position) const
{
  const std::string name = go2_nav::robot_name(base_.frame());
  std::vector<go2_nav::NamedPoint> robots =
    go2_nav::other_robots(base_.tf_buffer(), MAP_FRAME, name, "base_footprint", node_.now());
  robots.push_back({name, position});
  return go2_nav::shared_entry_point(
    *policy_.zone(), robots, name, policy_.robot_radius());
}

go2_nav::ZonePoint GeofenceGuard::nav_step(const go2_nav::ZonePoint & goal) const
{
  // Inside the zone, the outside is lethal to the planner.
  const std::optional<go2_nav::Geofence> allowed =
    policy_.shrunk_if_inside(base_.position_in_map());
  return go2_nav::step_on_own_map(
    base_.tf_buffer(), MAP_FRAME, own_map_.get(), goal,
    policy_.robot_radius() + go2_nav::STEP_CLEARANCE_MARGIN,
    allowed ? &*allowed : nullptr);
}

}  // namespace go2_state_manager
