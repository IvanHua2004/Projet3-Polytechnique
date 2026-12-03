// Copyright 2026 INF3995-102
#include "go2_state_manager/home_pose_tracker.hpp"

#include <optional>
#include <string>
#include <utility>

#include "go2_state_manager/pose_math.hpp"

namespace go2_state_manager
{

void HomePoseTracker::configure(
  double tolerance, std::string frame_id, bool configured,
  double configured_x, double configured_y)
{
  tolerance_ = tolerance;
  frame_id_ = std::move(frame_id);
  configured_ = configured;
  configured_x_ = configured_x;
  configured_y_ = configured_y;
}

void HomePoseTracker::set_configured_home(bool configured, double x, double y)
{
  configured_ = configured;
  configured_x_ = x;
  configured_y_ = y;
}

void HomePoseTracker::set_frame_id(std::string frame_id)
{
  frame_id_ = std::move(frame_id);
}

void HomePoseTracker::set_tolerance(double tolerance)
{
  tolerance_ = tolerance;
}

void HomePoseTracker::set_home_position(double x, double y)
{
  home_pose_.position.x = x;
  home_pose_.position.y = y;
}

void HomePoseTracker::set_has_home_pose(bool value)
{
  has_home_pose_ = value;
}

bool HomePoseTracker::has_home_pose() const
{
  return has_home_pose_;
}

const geometry_msgs::msg::Pose & HomePoseTracker::home_pose() const
{
  return home_pose_;
}

double HomePoseTracker::tolerance() const
{
  return tolerance_;
}

const std::string & HomePoseTracker::frame_id() const
{
  return frame_id_;
}

std::string HomePoseTracker::effective_frame_id() const
{
  return frame_id_.empty() ? MAP_FRAME : frame_id_;
}

void HomePoseTracker::record_initial_odom(
  const geometry_msgs::msg::Pose & odom_pose, const std::string & odom_frame_id)
{
  initial_odom_pose_ = odom_pose;
  if (configured_) {
    home_pose_.position.x = configured_x_;
    home_pose_.position.y = configured_y_;
    home_pose_.position.z = odom_pose.position.z;
    home_pose_.orientation = odom_pose.orientation;
  } else {
    home_pose_ = odom_pose;
  }
  // Do not overwrite frame_id_ with local odom frame; keep the global map frame.
  if (frame_id_.empty() ||
    (!odom_frame_id.empty() && odom_frame_id.find("odom") == std::string::npos))
  {
    frame_id_ = odom_frame_id;
  }
  has_home_pose_ = true;
}

void HomePoseTracker::record_home(const geometry_msgs::msg::Pose & current_pose)
{
  home_pose_ = current_pose;
  has_home_pose_ = true;
}

geometry_msgs::msg::Pose HomePoseTracker::odom_pose_in_home_frame(
  const geometry_msgs::msg::Pose & odom_pose) const
{
  geometry_msgs::msg::Pose pose = odom_pose;
  if (configured_) {
    // Configured home defines only a planar (home_x, home_y) offset; when TF is unavailable,
    // this fallback assumes aligned initial yaw between odom and home_frame_id (matching robot
    // spawn and SLAM startup) and leaves orientation in the odom frame.
    pose.position.x = configured_x_ + odom_pose.position.x - initial_odom_pose_.position.x;
    pose.position.y = configured_y_ + odom_pose.position.y - initial_odom_pose_.position.y;
  }
  return pose;
}

double HomePoseTracker::distance_to_home(const geometry_msgs::msg::Pose & current_pose) const
{
  return planar_distance(
    current_pose.position.x, current_pose.position.y,
    home_pose_.position.x, home_pose_.position.y);
}

std::optional<double> HomePoseTracker::distance_to_home(
  const std::optional<geometry_msgs::msg::Pose> & current_pose) const
{
  if (!current_pose) {
    return std::nullopt;
  }
  return distance_to_home(*current_pose);
}

bool HomePoseTracker::is_within_tolerance(const std::optional<double> & distance) const
{
  return distance.has_value() && *distance <= tolerance_;
}

bool HomePoseTracker::is_away(const std::optional<double> & distance) const
{
  return distance.has_value() && *distance > tolerance_;
}

}  // namespace go2_state_manager
