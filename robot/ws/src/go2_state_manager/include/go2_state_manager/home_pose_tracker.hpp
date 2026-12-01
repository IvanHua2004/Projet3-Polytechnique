// Copyright 2026 INF3995-102
#pragma once

#include <optional>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

class HomePoseTracker
{
public:
  void configure(
    double tolerance, std::string frame_id, bool configured,
    double configured_x, double configured_y);

  void set_configured_home(bool configured, double x, double y);
  void set_frame_id(std::string frame_id);
  void set_tolerance(double tolerance);
  void set_home_position(double x, double y);
  void set_has_home_pose(bool value);

  bool has_home_pose() const;
  const geometry_msgs::msg::Pose & home_pose() const;
  double tolerance() const;
  const std::string & frame_id() const;
  std::string effective_frame_id() const;

  void record_initial_odom(
    const geometry_msgs::msg::Pose & odom_pose, const std::string & odom_frame_id);
  void record_home(const geometry_msgs::msg::Pose & current_pose);

  geometry_msgs::msg::Pose odom_pose_in_home_frame(
    const geometry_msgs::msg::Pose & odom_pose) const;

  double distance_to_home(const geometry_msgs::msg::Pose & current_pose) const;
  std::optional<double> distance_to_home(
    const std::optional<geometry_msgs::msg::Pose> & current_pose) const;

  bool is_within_tolerance(const std::optional<double> & distance) const;
  bool is_away(const std::optional<double> & distance) const;

private:
  geometry_msgs::msg::Pose home_pose_{};
  geometry_msgs::msg::Pose initial_odom_pose_{};
  double tolerance_{defaults::HOME_TOLERANCE};
  std::string frame_id_{defaults::HOME_FRAME_ID};
  bool configured_{defaults::HOME_POSE_CONFIGURED};
  double configured_x_{defaults::HOME_X};
  double configured_y_{defaults::HOME_Y};
  bool has_home_pose_{false};
};

}  // namespace go2_state_manager
