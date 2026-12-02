// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "go2_state_manager/constants.hpp"
#include "go2_state_manager/home_pose_tracker.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/progress.hpp"
#include "go2_state_manager/robot_base.hpp"
#include "go2_state_manager/ros_types.hpp"
#include "go2_state_manager/state_machine.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go2_state_manager
{

class ReturnHome
{
public:
  struct Config
  {
    int max_retries{defaults::MAX_RTH_RETRIES};
    int abort_limit{defaults::NAV_ABORT_LIMIT};
  };
  // False when there was nothing to stop: the callback is then never called.
  using StopBehavior = std::function<bool (std::function<void()> on_stopped)>;

  ReturnHome(
    rclcpp::Node & node, StateMachine & state_machine, RobotBase & base,
    HomePoseTracker & home_tracker, NavClient nav_client, const Config & config);

  void start(const StopBehavior & stop_behavior, const std::string & reason);
  void complete();
  void cancel();
  void reset();
  bool owns_goal(const std::string & goal_id) const;
  void check_arrival();

  void record_initial_pose(const nav_msgs::msg::Odometry & message);
  void record_current_pose(const std::string & context);
  std::optional<geometry_msgs::msg::Pose> current_pose() const;
  std::optional<double> distance() const;
  bool away() const;

STATE_MANAGER_INTERNALS:
  void cancel_retry();
  void cancel_goal();
  void abort(const std::string & reason);
  bool arrived() const;
  void send_goal();
  void send_goal_after(std::chrono::milliseconds delay);
  void goal_response_callback(GoalHandleNavigateToPose::SharedPtr goal_handle);
  void result_callback(const GoalHandleNavigateToPose::WrappedResult & result);

  rclcpp::Node & node_;
  StateMachine & state_machine_;
  RobotBase & base_;
  HomePoseTracker & home_tracker_;
  NavClient nav_client_;
  Config config_;
  std::string goal_id_;
  GoalHandleNavigateToPose::SharedPtr goal_handle_;
  int retry_count_{0};
  // Aborts and map edges reached, up to nav_abort_limit in a row without getting closer.
  Progress progress_;
  // Only the latest return-home goal's answers count.
  uint64_t send_sequence_{0};
  rclcpp::TimerBase::SharedPtr retry_timer_;
};

}  // namespace go2_state_manager
