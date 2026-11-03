// Copyright 2026 INF3995-102
//
// Which ways the escape recovery may drive a robot whose centre has ended up
// too close to an obstacle, read from the costmaps.
//
// Metres, radians and seconds.
#pragma once

#include <memory>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/footprint_collision_checker.hpp>

namespace go2_nav
{

// geometry_msgs/Pose2D is deprecated, so a plain pose in a costmap's frame.
struct Pose2D
{
  double x;
  double y;
  double yaw;
};

struct MotionLimits
{
  double distance;
  double speed;          // forward or backward
  double lateral_speed;  // to either side; 0 leaves the steps out
  double turn_rate;
};

// A costmap, read in place, and the robot's pose in its frame. Whoever builds
// the views holds each costmap's mutex while these functions read it.
struct View
{
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap;
  Pose2D pose;
};

// Whether the robot's cell is inscribed in any view: the planner then refuses
// to start there, and the controller counts the pose as a collision.
bool inscribed(const std::vector<View> & views);

// The distance from (x, y) to the centre of the nearest lethal cell, or reach
// when none is that close.
double clearance(const nav2_costmap_2d::Costmap2D & costmap, double x, double y, double reach);

double clearance(const std::vector<View> & views, double reach);

// No lethal or unknown cell on the outline of the body padded by floor, checked
// with Nav2's FootprintCollisionChecker in every view. A body already that near
// an obstacle keeps its bare outline clear instead; one already touching an
// obstacle is not checked.
class BodyCheck
{
public:
  BodyCheck(
    const std::vector<View> & views, const nav2_costmap_2d::Footprint & body, double floor);

  bool clear(const std::vector<View> & views) const;
  bool clear(const std::vector<View> & views, const std::vector<Pose2D> & poses) const;

private:
  std::optional<nav2_costmap_2d::Footprint> outline_;
};

// Commands held for limits.distance, in the robot's frame, best first.
std::vector<geometry_msgs::msg::Twist> escape_motions(
  const std::vector<View> & views, const BodyCheck & body, const MotionLimits & limits,
  double reach);
}  // namespace go2_nav
