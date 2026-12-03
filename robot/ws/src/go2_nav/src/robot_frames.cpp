// Copyright 2026 INF3995-102
#include "go2_nav/robot_frames.hpp"

#include <string>
#include <vector>

#include "go2_nav/map_reach.hpp"
#include "rclcpp/duration.hpp"
#include "tf2/exceptions.hpp"
#include "tf2/time.hpp"
#include "tf2/utils.hpp"

namespace go2_nav
{
double yaw_of(const geometry_msgs::msg::Quaternion & rotation)
{
  return tf2::getYaw(tf2::Quaternion(rotation.x, rotation.y, rotation.z, rotation.w));
}

std::string robot_name(const std::string & frame)
{
  const auto slash = frame.rfind('/');
  return slash == std::string::npos ? std::string() : frame.substr(0, slash);
}

std::vector<NamedPoint> other_robots(
  const tf2_ros::Buffer & buffer, const std::string & map_frame, const std::string & own_name,
  const std::string & frame, const std::optional<rclcpp::Time> & now)
{
  const std::string suffix = "/" + frame;
  std::vector<NamedPoint> robots;
  for (const std::string & name : buffer.getAllFrameNames()) {
    if (name.size() <= suffix.size() ||
      name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0)
    {
      continue;
    }
    const std::string robot = name.substr(0, name.size() - suffix.size());
    if (robot == own_name) {
      continue;
    }
    try {
      const auto t = buffer.lookupTransform(map_frame, name, tf2::TimePointZero);
      // A robot that stopped publishing (shut down, never restarted) is not standing there.
      if (now && *now - rclcpp::Time(t.header.stamp, now->get_clock_type()) >
        rclcpp::Duration::from_seconds(OTHER_ROBOT_MAX_AGE_SEC))
      {
        continue;
      }
      robots.push_back({robot, {t.transform.translation.x, t.transform.translation.y}});
    } catch (const tf2::TransformException &) {
      continue;  // a robot not placed yet
    }
  }
  return robots;
}

ZonePoint step_on_own_map(
  const tf2_ros::Buffer & buffer, const std::string & map_frame,
  const nav_msgs::msg::OccupancyGrid * own_map, const ZonePoint & goal, double clearance,
  const Geofence * allowed)
{
  if (own_map == nullptr) {
    return goal;
  }
  OwnMap map;
  try {
    const auto t =
      buffer.lookupTransform(map_frame, own_map->header.frame_id, tf2::TimePointZero).transform;
    map.frame_x = t.translation.x;
    map.frame_y = t.translation.y;
    map.frame_yaw = yaw_of(t.rotation);
  } catch (const tf2::TransformException &) {
    return goal;
  }
  map.cells = own_map->data.data();
  map.size = own_map->data.size();
  map.width = static_cast<int>(own_map->info.width);
  map.height = static_cast<int>(own_map->info.height);
  map.resolution = own_map->info.resolution;
  map.origin_x = own_map->info.origin.position.x;
  map.origin_y = own_map->info.origin.position.y;
  return step_toward(map, goal, clearance, allowed).value_or(goal);
}
}  // namespace go2_nav
