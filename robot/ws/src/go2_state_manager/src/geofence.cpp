// Copyright 2026 INF3995-102
// The operator's safety zone (R.F.19), published latched for the costmaps and the explorer.
#include <algorithm>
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
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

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
    return "La zone doit couvrir au moins " + french_decimal(MIN_GEOFENCE_AREA) + " m², et non " +
           french_decimal(candidate->area()) + " m²";
  }
  if (!candidate->fits(go2_nav::GEOFENCE_ENTRY_DEPTH)) {
    return "La zone est trop étroite pour le robot : il faut plus de " +
           french_decimal(2.0 * go2_nav::GEOFENCE_ENTRY_DEPTH) + " m entre deux côtés opposés";
  }
  if (operating_area_ && !candidate->within(*operating_area_)) {
    return "La zone doit tenir dans l'aire d'opération";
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
    RCLCPP_INFO(get_logger(), "Zone de sécurité retirée");
  }

  if (state_ == RobotState::NAVIGATING) {
    if (entering_geofence_) {
      // Sent again towards the new zone at the next tick.
      end_trajectory(
        TrajectoryStatus::CANCELED,
        geofence_ ? "La zone de sécurité a changé" : "La zone de sécurité a été retirée");
    } else if (const auto outside = first_waypoint_outside(trajectory_, trajectory_index_)) {
      end_trajectory(
        TrajectoryStatus::BLOCKED,
        "Le point " + std::to_string(*outside + 1) + " est hors de la nouvelle zone de sécurité");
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
  const std::optional<go2_nav::ZonePoint> entry = shared_entry_point(*position);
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

std::string StateManager::robot_name() const
{
  const auto slash = robot_frame_.rfind('/');
  return slash == std::string::npos ? std::string() : robot_frame_.substr(0, slash);
}

std::vector<go2_nav::NamedPoint> StateManager::other_robot_frames(
  const std::string & name, bool recent) const
{
  const std::string suffix = "/" + name;
  const std::string own = robot_name() + suffix;
  std::vector<go2_nav::NamedPoint> robots;
  for (const std::string & frame : tf_buffer_->getAllFrameNames()) {
    if (frame == own || frame.size() <= suffix.size() ||
      frame.compare(frame.size() - suffix.size(), suffix.size(), suffix) != 0)
    {
      continue;
    }
    try {
      const auto t = tf_buffer_->lookupTransform(MAP_FRAME, frame, tf2::TimePointZero);
      // A robot that stopped publishing (shut down, never restarted) is not standing there.
      if (recent && now() - rclcpp::Time(t.header.stamp, now().get_clock_type()) >
        rclcpp::Duration::from_seconds(OTHER_ROBOT_MAX_AGE_SEC))
      {
        continue;
      }
      robots.push_back(
        {frame.substr(0, frame.size() - suffix.size()),
          {t.transform.translation.x, t.transform.translation.y}});
    } catch (const tf2::TransformException &) {
      continue;  // a robot not placed yet
    }
  }
  return robots;
}

std::optional<go2_nav::ZonePoint> StateManager::shared_entry_point(
  const go2_nav::ZonePoint & position) const
{
  std::vector<go2_nav::NamedPoint> robots = other_robot_frames("base_footprint", true);
  robots.push_back({robot_name(), position});
  return go2_nav::shared_entry_point(
    *geofence_, robots, robot_name(), robot_radius_, go2_nav::GEOFENCE_ENTRY_DEPTH,
    2.0 * robot_radius_ + ENTRY_CLEARANCE_MARGIN);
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

go2_nav::ZonePoint StateManager::nav_step(const go2_nav::ZonePoint & goal) const
{
  if (!own_map_) {
    return goal;
  }
  go2_nav::OwnMap map;
  try {
    const auto t = tf_buffer_->lookupTransform(
      MAP_FRAME, own_map_->header.frame_id, tf2::TimePointZero).transform;
    map.frame_x = t.translation.x;
    map.frame_y = t.translation.y;
    map.frame_yaw = yaw_of(t.rotation);
  } catch (const tf2::TransformException &) {
    return goal;
  }
  map.cells = own_map_->data.data();
  map.size = own_map_->data.size();
  map.width = static_cast<int>(own_map_->info.width);
  map.height = static_cast<int>(own_map_->info.height);
  map.resolution = own_map_->info.resolution;
  map.origin_x = own_map_->info.origin.position.x;
  map.origin_y = own_map_->info.origin.position.y;
  // Inside the zone, the outside is lethal to the planner.
  std::optional<go2_nav::Geofence> allowed;
  const std::optional<go2_nav::ZonePoint> position = robot_position_in_map();
  if (geofence_ && position && geofence_->contains(*position, robot_radius_)) {
    allowed = geofence_->shrunk(robot_radius_);
  }
  return go2_nav::step_toward(map, goal, allowed ? &*allowed : nullptr).value_or(goal);
}

bool StateManager::closer_to(const go2_nav::ZonePoint & goal, double & best) const
{
  const std::optional<go2_nav::ZonePoint> position = robot_position_in_map();
  if (!position) {
    return false;
  }
  const double distance = std::hypot(position->x - goal.x, position->y - goal.y);
  if (distance >= best - RTH_PROGRESS_RESET_DISTANCE) {
    return false;
  }
  best = distance;
  return true;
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
  if (state_ == RobotState::RETURNING && !request->vertices.empty()) {
    response->success = false;
    response->message = "La zone de sécurité est indisponible pendant le retour à la base";
    return;
  }
  std::optional<go2_nav::Geofence> zone;
  response->message = geofence_refusal(request->vertices, zone);
  response->success = response->message.empty();
  if (!response->success) {
    return;
  }
  if (request->validate_only) {
    response->message =
      zone ? "Ce robot accepte la zone" : "Ce robot accepte de ne pas avoir de zone";
    return;
  }
  const bool removed = !zone;
  apply_geofence(std::move(zone));
  response->message = removed ? "Zone de sécurité retirée" : "Zone de sécurité appliquée";
}

}  // namespace go2_state_manager
