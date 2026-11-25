// Copyright 2026 INF3995-102
// The operator's safety zone (R.F.19), published latched for the costmaps and the explorer.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "go2_state_manager/state_manager.hpp"
#include "tf2/exceptions.h"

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

std::string StateManager::geofence_refusal(
  const std::vector<geometry_msgs::msg::Point> & vertices,
  std::optional<go2_nav::Geofence> & zone) const
{
  zone.reset();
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
    return "The zone must cover at least " + format_number(MIN_GEOFENCE_AREA) + " m², not " +
           format_number(candidate->area()) + " m²";
  }
  if (!candidate->fits(go2_nav::GEOFENCE_ENTRY_DEPTH)) {
    return "The zone is too narrow for the robot: it needs more than " +
           format_number(2.0 * go2_nav::GEOFENCE_ENTRY_DEPTH) + " m between opposite sides";
  }
  if (operating_area_ && !candidate->within(*operating_area_)) {
    return "The zone must lie inside the operating area";
  }
  const std::optional<go2_nav::ZonePoint> base = base_in_map();
  if (!base) {
    return "This robot's base is not known yet";
  }
  if (!candidate->contains(*base, robot_radius_)) {
    return "The zone must contain this robot's base, at " + format_point(*base);
  }
  zone = std::move(candidate);
  return "";
}

void StateManager::apply_geofence(std::optional<go2_nav::Geofence> zone)
{
  // The backend sends the zone again to a robot back online: not a new zone.
  if (same_zone(zone, geofence_)) {
    return;
  }
  geofence_ = std::move(zone);
  publish_geofence();
  if (geofence_) {
    RCLCPP_INFO(
      get_logger(), "Safety zone set: %zu vertices, %.2f m²", geofence_->vertices().size(),
      geofence_->area());
  } else {
    RCLCPP_INFO(get_logger(), "Safety zone removed");
  }

  if (state_ == RobotState::NAVIGATING) {
    if (entering_geofence_) {
      // Sent again towards the new zone at the next tick.
      end_trajectory(
        TrajectoryStatus::CANCELED,
        geofence_ ? "The safety zone changed" : "The safety zone was removed");
    } else if (const auto outside = first_waypoint_outside(trajectory_, trajectory_index_)) {
      end_trajectory(
        TrajectoryStatus::BLOCKED,
        "Waypoint " + std::to_string(*outside + 1) + " is outside the new safety zone");
    }
  }
  reentry_pending_ = geofence_.has_value();
}

void StateManager::publish_geofence()
{
  geometry_msgs::msg::PolygonStamped message;
  message.header.stamp = get_clock()->now();
  message.header.frame_id = MAP_FRAME;
  if (geofence_) {
    for (const go2_nav::ZonePoint & vertex : geofence_->vertices()) {
      geometry_msgs::msg::Point32 point;
      point.x = static_cast<float>(vertex.x);
      point.y = static_cast<float>(vertex.y);
      message.polygon.points.push_back(point);
    }
  }
  geofence_publisher_->publish(message);
}

std::optional<std::size_t> StateManager::first_waypoint_outside(
  const std::vector<geometry_msgs::msg::Point> & waypoints, std::size_t from) const
{
  if (!geofence_) {
    return std::nullopt;
  }
  for (std::size_t i = from; i < waypoints.size(); ++i) {
    if (!geofence_->contains({waypoints[i].x, waypoints[i].y}, robot_radius_)) {
      return i;
    }
  }
  return std::nullopt;
}

void StateManager::enter_geofence_if_outside()
{
  if (!reentry_pending_ || !geofence_ || state_ != RobotState::IDLE ||
    mission_start_pending_ || mission_stop_pending_ || battery_depleted_ || !ready() ||
    !nav_client_ || !nav_client_->action_server_is_ready())
  {
    return;
  }
  const std::optional<go2_nav::ZonePoint> position = robot_position_in_map();
  if (!position) {
    return;  // tried again at the next tick
  }
  reentry_pending_ = false;
  if (geofence_->contains(*position, robot_radius_)) {
    return;
  }
  const std::optional<go2_nav::ZonePoint> entry =
    geofence_->entry_point(*position, go2_nav::GEOFENCE_ENTRY_DEPTH);
  if (!entry) {
    RCLCPP_WARN(get_logger(), "Outside the safety zone, but nowhere in it is deep enough");
    return;
  }
  geometry_msgs::msg::Point target;
  target.x = entry->x;
  target.y = entry->y;
  start_trajectory(
    {target}, "Outside the safety zone at " + format_point(*position) + ": entering it at " +
    format_point(*entry), true);
}

std::optional<go2_nav::ZonePoint> StateManager::robot_position_in_map() const
{
  try {
    const auto transform =
      tf_buffer_->lookupTransform(MAP_FRAME, robot_frame_, tf2::TimePointZero).transform;
    return go2_nav::ZonePoint{transform.translation.x, transform.translation.y};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

std::optional<go2_nav::ZonePoint> StateManager::base_in_map() const
{
  if (!has_initial_pose_) {
    return std::nullopt;
  }
  const go2_nav::ZonePoint base{home_pose_.position.x, home_pose_.position.y};
  if (home_frame_id_.empty() || home_frame_id_ == MAP_FRAME) {
    return base;
  }
  try {
    const auto t = tf_buffer_->lookupTransform(
      MAP_FRAME, home_frame_id_, tf2::TimePointZero).transform;
    const double yaw = std::atan2(
      2.0 * (t.rotation.w * t.rotation.z + t.rotation.x * t.rotation.y),
      1.0 - 2.0 * (t.rotation.y * t.rotation.y + t.rotation.z * t.rotation.z));
    return go2_nav::ZonePoint{
      t.translation.x + std::cos(yaw) * base.x - std::sin(yaw) * base.y,
      t.translation.y + std::sin(yaw) * base.x + std::cos(yaw) * base.y};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

void StateManager::set_geofence_callback(
  const std::shared_ptr<go2_msgs::srv::SetGeofence::Request> request,
  std::shared_ptr<go2_msgs::srv::SetGeofence::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  std::optional<go2_nav::Geofence> zone;
  response->message = geofence_refusal(request->vertices, zone);
  response->success = response->message.empty();
  if (!response->success) {
    return;
  }
  if (request->validate_only) {
    response->message = zone ? "This robot can take the zone" : "This robot can do without a zone";
    return;
  }
  const bool removed = !zone;
  apply_geofence(std::move(zone));
  response->message = removed ? "Safety zone removed" : "Safety zone set";
}

}  // namespace go2_state_manager
