// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "go2_msgs/msg/safety_alert.hpp"
#include "go2_nav/geofence.hpp"
#include "go2_state_manager/constants.hpp"
#include "go2_state_manager/geofence_policy.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/progress.hpp"
#include "go2_state_manager/robot_base.hpp"
#include "go2_state_manager/ros_types.hpp"
#include "go2_state_manager/state_machine.hpp"
#include "go2_state_manager/walk_observer.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go2_state_manager
{

// A manual trajectory, a patrol and the walk back into the safety zone are the
// same walk from waypoint to waypoint: a patrol pauses at each one and starts
// over after the last.
class TrajectoryFollower
{
public:
  struct Config
  {
    std::string robot_id;
    int abort_limit{defaults::TRAJECTORY_ABORT_LIMIT};
    int step_limit{defaults::NAV_ABORT_LIMIT};
  };
  // Toward the goal, as far as this robot's Nav2 can go.
  using StepPlanner = std::function<go2_nav::ZonePoint(const go2_nav::ZonePoint & goal)>;

  TrajectoryFollower(
    rclcpp::Node & node, StateMachine & state_machine, RobotBase & base,
    GeofencePolicy & geofence_policy, NavClient nav_client, StepPlanner step_planner,
    const Config & config);

  void start(
    const std::vector<geometry_msgs::msg::Point> & waypoints, const std::string & reason,
    bool entering_geofence = false, WalkObserver * observer = nullptr);
  void go_to(std::size_t index);
  void pause();
  // A new point for a walk of one: neither the aborts nor the edges reached on the way to the old
  // one count.
  void retarget(const geometry_msgs::msg::Point & point);
  void abandon(uint8_t status, const std::string & message);
  void end(uint8_t status, const std::string & message);
  void clear();
  void publish_status();

  const std::vector<geometry_msgs::msg::Point> & waypoints() const;
  std::size_t index() const;
  uint8_t status() const;
  bool running() const;
  const WalkObserver * observer() const;

STATE_MANAGER_INTERNALS:
  void send_goal();
  void result(rclcpp_action::ResultCode code);
  void step();
  void resend_goal_after(std::chrono::milliseconds delay);
  void waypoint_reached();
  void waypoint_unreachable(const std::string & message);
  std::string label() const;
  std::string unreachable_message() const;
  void cliff_stop_callback(const go2_msgs::msg::SafetyAlert & stop);

  rclcpp::Node & node_;
  StateMachine & state_machine_;
  RobotBase & base_;
  GeofencePolicy & geofence_policy_;
  NavClient nav_client_;
  StepPlanner step_planner_;
  Config config_;
  WalkObserver * observer_{nullptr};
  std::vector<geometry_msgs::msg::Point> waypoints_;
  std::size_t index_{0};
  uint8_t status_{TrajectoryStatus::IDLE};
  std::string message_;
  int abort_count_{0};
  uint64_t goal_sequence_{0};
  std::optional<rclcpp::Time> goal_sent_at_;
  GoalHandleNavigateToPose::SharedPtr goal_handle_;
  // The goal sent stops short of the waypoint, off this robot's map: reaching it, aim again.
  bool is_step_{false};
  // Edges reached, up to nav_abort_limit in a row without getting closer.
  Progress step_progress_;
  // Goals of the walk into the zone Nav2 refused in a row, before it was active.
  int rejections_{0};
  rclcpp::TimerBase::SharedPtr step_timer_;
  rclcpp::Publisher<TrajectoryStatus>::SharedPtr status_publisher_;
  rclcpp::Subscription<go2_msgs::msg::SafetyAlert>::SharedPtr cliff_stop_subscription_;
};

}  // namespace go2_state_manager
