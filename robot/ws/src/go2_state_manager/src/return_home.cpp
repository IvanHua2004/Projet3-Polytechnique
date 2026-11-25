// Copyright 2026 INF3995-102
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include "go2_state_manager/pose_math.hpp"
#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::cancel_rth_retry()
{
  if (rth_retry_timer_) {
    rth_retry_timer_->cancel();
    rth_retry_timer_.reset();
  }
}

void StateManager::cancel_rth_goal()
{
  if (rth_goal_handle_ && nav_client_) {
    nav_client_->async_cancel_goal(rth_goal_handle_);
    rth_goal_handle_.reset();
  }
}

void StateManager::reset_return_home()
{
  cancel_rth_retry();
  rth_retry_count_ = 0;
  cancel_rth_goal();
  rth_goal_id_.clear();
}

void StateManager::complete_return_home()
{
  if (state_ != RobotState::RETURNING) {
    return;
  }
  reset_return_home();
  navigation_active_ = false;
  stop_robot();
  transition_to(
    RobotState::IDLE,
    "Returned to starting point (within 1m) and immobilized in stable posture");
}

void StateManager::abort_return_home(const std::string & reason)
{
  if (state_ != RobotState::RETURNING) {
    return;
  }
  reset_return_home();
  navigation_active_ = false;
  stop_robot();
  transition_to(RobotState::ERROR, reason);
}

double StateManager::current_home_frame_x() const
{
  return configured_home_ ?
         configured_home_x_ + pose_.position.x - initial_odom_pose_.position.x :
         pose_.position.x;
}

double StateManager::current_home_frame_y() const
{
  return configured_home_ ?
         configured_home_y_ + pose_.position.y - initial_odom_pose_.position.y :
         pose_.position.y;
}

double StateManager::distance_to_home() const
{
  return planar_distance(
    current_home_frame_x(), current_home_frame_y(), home_pose_.position.x, home_pose_.position.y);
}

bool StateManager::return_home()
{
  if (state_ == RobotState::ERROR || state_ == RobotState::RETURNING || !has_initial_pose_ ||
    !ready())
  {
    return false;
  }

  if (state_ != RobotState::IDLE && state_ != RobotState::EXPLORING &&
    state_ != RobotState::NAVIGATING)
  {
    return false;
  }

  reset_return_home();
  rth_abort_count_ = 0;
  rth_abort_distance_ = std::numeric_limits<double>::infinity();

  transition_to(RobotState::RETURNING, "RTH command received, navigating to starting point");

  // Await response of StopExploration before dispatching return home goal
  // to avoid Nav2 race conditions
  const bool waiting_for_stop = stop_active_behavior(
    [this](rclcpp::Client<go2_msgs::srv::StopExploration>::SharedFuture) {
      if (state_ != RobotState::RETURNING) {
        return;
      }
      // Give Nav2 and controller_server time to cleanly halt the previous goal
      rth_retry_timer_ = create_wall_timer(
        timing::RTH_AFTER_STOP_DELAY,
        [this]() {
          cancel_rth_retry();
          if (state_ == RobotState::RETURNING) {
            send_return_home_goal();
            navigation_active_ = true;
          }
        });
    });
  if (waiting_for_stop) {
    return true;
  }

  send_return_home_goal();
  navigation_active_ = true;
  return true;
}

void StateManager::send_return_home_goal()
{
  if (!nav_client_) {
    return;
  }

  NavigateToPose::Goal goal;
  goal.pose.header.stamp = rclcpp::Time(0);
  goal.pose.header.frame_id = home_frame_id_.empty() ? MAP_FRAME : home_frame_id_;
  goal.pose.pose = home_pose_;
  if (is_unset(goal.pose.pose.orientation)) {
    goal.pose.pose.orientation.w = 1.0;
  }

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback =
    std::bind(&StateManager::rth_goal_response_callback, this, std::placeholders::_1);
  options.result_callback =
    std::bind(&StateManager::rth_result_callback, this, std::placeholders::_1);

  nav_client_->async_send_goal(goal, options);
}

void StateManager::rth_goal_response_callback(GoalHandleNavigateToPose::SharedPtr goal_handle)
{
  if (!goal_handle) {
    RCLCPP_WARN(get_logger(), "Nav2 rejected the return-home goal.");
    if (state_ != RobotState::RETURNING) {
      return;
    }
    if (rth_retry_count_ < max_rth_retries_) {
      ++rth_retry_count_;
      RCLCPP_INFO(
        get_logger(), "Retrying return-home goal (%d/%d)...", rth_retry_count_, max_rth_retries_);
      rth_retry_timer_ = create_wall_timer(
        timing::RTH_RETRY_DELAY,
        [this]() {
          cancel_rth_retry();
          if (state_ == RobotState::RETURNING) {
            send_return_home_goal();
          }
        });
    } else {
      RCLCPP_ERROR(
        get_logger(),
        "Nav2 rejected return-home goal after %d retries. Transitioning to ERROR.",
        max_rth_retries_);
      abort_return_home("Nav2 rejected return-home goal");
    }
    return;
  }
  RCLCPP_INFO(get_logger(), "Nav2 accepted the return-home goal.");
  rth_retry_count_ = 0;
  rth_goal_handle_ = goal_handle;
  rth_goal_id_ = goal_key(goal_handle->get_goal_id());
}

void StateManager::rth_result_callback(const GoalHandleNavigateToPose::WrappedResult & result)
{
  rth_goal_handle_.reset();
  if (state_ != RobotState::RETURNING) {
    return;
  }

  const double dist = distance_to_home();
  const bool retry =
    result.code == rclcpp_action::ResultCode::ABORTED && rth_abort_count_ < abort_limit_;
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED || dist <= home_tolerance_) {
    RCLCPP_INFO(
      get_logger(), "Return-to-home navigation succeeded (dist=%.2f <= %.2f).",
      dist, home_tolerance_);
    complete_return_home();
  } else if (retry) {
    // Nav2 also aborts on a passing hiccup, such as a late transform under load.
    if (dist < rth_abort_distance_ - RTH_PROGRESS_RESET_DISTANCE) {
      rth_abort_count_ = 0;
    }
    rth_abort_distance_ = dist;
    ++rth_abort_count_;
    RCLCPP_WARN(
      get_logger(),
      "Return-home navigation aborted (dist=%.2f), sending it again in %d s (%d/%d).",
      dist, static_cast<int>(timing::RTH_ABORT_RETRY_DELAY.count()),
      rth_abort_count_, abort_limit_);
    rth_retry_timer_ = create_wall_timer(
      timing::RTH_ABORT_RETRY_DELAY,
      [this]() {
        cancel_rth_retry();
        if (state_ == RobotState::RETURNING) {
          send_return_home_goal();
        }
      });
  } else {
    RCLCPP_WARN(
      get_logger(),
      "Return-home navigation ended with code %d (dist=%.2f > %.2f). Transitioning to ERROR.",
      static_cast<int>(result.code), dist, home_tolerance_);
    abort_return_home(
      "Return-to-home navigation failed before reaching starting point (dist=" +
      std::to_string(dist) + "m > tolerance " + std::to_string(home_tolerance_) + "m)");
  }
}

void StateManager::return_home_callback(
  const std::shared_ptr<go2_msgs::srv::ReturnHome::Request> request,
  std::shared_ptr<go2_msgs::srv::ReturnHome::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  if (!has_initial_pose_) {
    response->success = false;
    response->message = "No initial pose recorded from /odom yet";
    return;
  }
  response->success = return_home();
  response->message = response->success ? "Return-home started" : "Return-home rejected";
}

}  // namespace go2_state_manager
