// Copyright 2026 INF3995-102
#include "go2_state_manager/return_home.hpp"

#include <chrono>
#include <optional>
#include <string>
#include <utility>

#include "go2_state_manager/pose_math.hpp"
#include "tf2/exceptions.h"

namespace go2_state_manager
{

ReturnHome::ReturnHome(
  rclcpp::Node & node, StateMachine & state_machine, RobotBase & base,
  HomePoseTracker & home_tracker, NavClient nav_client, const Config & config)
: node_(node),
  state_machine_(state_machine),
  base_(base),
  home_tracker_(home_tracker),
  nav_client_(std::move(nav_client)),
  config_(config)
{
}

void ReturnHome::cancel_retry()
{
  if (retry_timer_) {
    retry_timer_->cancel();
    retry_timer_.reset();
  }
}

void ReturnHome::cancel_goal()
{
  if (goal_handle_ && nav_client_) {
    nav_client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
}

void ReturnHome::cancel()
{
  cancel_retry();
  cancel_goal();
}

void ReturnHome::reset()
{
  ++send_sequence_;
  cancel_retry();
  retry_count_ = 0;
  cancel_goal();
  goal_id_.clear();
}

void ReturnHome::complete()
{
  if (!state_machine_.is(RobotState::RETURNING)) {
    return;
  }
  reset();
  base_.halt();
  state_machine_.transition_to(
    RobotState::IDLE, "Returned to starting point (within 1m) and immobilized in stable posture");
}

void ReturnHome::abort(const std::string & reason)
{
  if (!state_machine_.is(RobotState::RETURNING)) {
    return;
  }
  reset();
  base_.halt();
  state_machine_.transition_to(RobotState::ERROR, reason);
}

std::optional<geometry_msgs::msg::Pose> ReturnHome::current_pose() const
{
  const std::string target_frame = home_tracker_.effective_frame_id();
  try {
    const auto transform = base_.tf_buffer().lookupTransform(
      target_frame, base_.frame(), tf2::TimePointZero).transform;
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.translation.x;
    pose.position.y = transform.translation.y;
    pose.position.z = transform.translation.z;
    pose.orientation = transform.rotation;
    return pose;
  } catch (const tf2::TransformException & ex) {
    // Fall back to odometry below when the TF transform is not available yet.
    RCLCPP_WARN_THROTTLE(
      node_.get_logger(), *node_.get_clock(), timing::TF_FALLBACK_LOG_THROTTLE_MS,
      "TF lookup %s -> %s failed (%s); falling back to odometry",
      target_frame.c_str(), base_.frame().c_str(), ex.what());
  }
  if (!base_.has_odom()) {
    return std::nullopt;
  }
  return home_tracker_.odom_pose_in_home_frame(base_.pose());
}

std::optional<double> ReturnHome::distance() const
{
  return home_tracker_.distance_to_home(current_pose());
}

bool ReturnHome::arrived() const
{
  return home_tracker_.is_within_tolerance(distance());
}

bool ReturnHome::away() const
{
  return home_tracker_.is_away(distance());
}

void ReturnHome::check_arrival()
{
  // Check if robot has returned to starting point (within tolerance) and stopped
  if (state_machine_.is(RobotState::RETURNING) && base_.navigation_active() &&
    !base_.moving() && arrived())
  {
    complete();
  }
}

bool ReturnHome::owns_goal(const std::string & goal_id) const
{
  return !goal_id_.empty() && goal_id == goal_id_;
}

void ReturnHome::record_current_pose(const std::string & context)
{
  const auto current = current_pose();
  if (!current) {
    RCLCPP_WARN(
      node_.get_logger(),
      "Could not record home pose at %s: no TF transform or odometry available",
      context.c_str());
    return;
  }
  home_tracker_.record_home(*current);
  const auto & home = home_tracker_.home_pose();
  RCLCPP_INFO(
    node_.get_logger(),
    "Recorded home pose at %s: x=%.2f, y=%.2f, z=%.2f, frame='%s'",
    context.c_str(), home.position.x, home.position.y, home.position.z,
    home_tracker_.frame_id().c_str());
}

void ReturnHome::record_initial_pose(const nav_msgs::msg::Odometry & message)
{
  home_tracker_.record_initial_odom(message.pose.pose, message.header.frame_id);
  const auto & home = home_tracker_.home_pose();
  RCLCPP_INFO(
    node_.get_logger(), "Recorded initial pose: x=%.2f, y=%.2f, z=%.2f, frame='%s'",
    home.position.x, home.position.y, home.position.z, home_tracker_.frame_id().c_str());
}

void ReturnHome::start(const StopBehavior & stop_behavior)
{
  reset();
  progress_ = Progress{};

  if (arrived()) {
    stop_behavior(nullptr);
    base_.halt();
    state_machine_.transition_to(
      RobotState::IDLE, "Already at starting point (within 1m) and immobilized in stable posture");
    return;
  }

  state_machine_.transition_to(
    RobotState::RETURNING, "RTH command received, navigating to starting point");

  // Await response of StopExploration before dispatching return home goal
  // to avoid Nav2 race conditions
  const bool waiting_for_stop = stop_behavior(
    [this]() {
      if (!state_machine_.is(RobotState::RETURNING)) {
        return;
      }
      // Give Nav2 and controller_server time to cleanly halt the previous goal
      retry_timer_ = node_.create_wall_timer(
        timing::RTH_AFTER_STOP_DELAY,
        [this]() {
          cancel_retry();
          if (state_machine_.is(RobotState::RETURNING)) {
            send_goal();
            base_.set_navigation_active(true);
          }
        });
    });
  if (waiting_for_stop) {
    return;
  }

  send_goal();
  base_.set_navigation_active(true);
}

void ReturnHome::send_goal()
{
  if (!nav_client_) {
    return;
  }

  // Nav2 republishes a finished goal's status: until this goal is accepted, none may end the return
  // (an earlier goal's success would read as this return's end).
  goal_id_.clear();
  NavigateToPose::Goal goal;
  goal.pose.header.stamp = rclcpp::Time(0);
  goal.pose.header.frame_id = home_tracker_.effective_frame_id();
  goal.pose.pose = home_tracker_.home_pose();
  if (is_unset(goal.pose.pose.orientation)) {
    goal.pose.pose.orientation.w = 1.0;
  }

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  const uint64_t sequence = ++send_sequence_;
  options.goal_response_callback =
    [this, sequence](GoalHandleNavigateToPose::SharedPtr goal_handle) {
      if (sequence != send_sequence_) {
        if (goal_handle && nav_client_) {
          nav_client_->async_cancel_goal(goal_handle);
        }
        return;
      }
      goal_response_callback(goal_handle);
    };
  options.result_callback =
    [this, sequence](const GoalHandleNavigateToPose::WrappedResult & result) {
      if (sequence == send_sequence_) {
        result_callback(result);
      }
    };

  nav_client_->async_send_goal(goal, options);
}

void ReturnHome::send_goal_after(std::chrono::milliseconds delay)
{
  retry_timer_ = node_.create_wall_timer(
    delay,
    [this]() {
      cancel_retry();
      if (state_machine_.is(RobotState::RETURNING)) {
        send_goal();
      }
    });
}

void ReturnHome::goal_response_callback(GoalHandleNavigateToPose::SharedPtr goal_handle)
{
  if (!goal_handle) {
    RCLCPP_WARN(node_.get_logger(), "Nav2 rejected the return-home goal.");
    if (!state_machine_.is(RobotState::RETURNING)) {
      return;
    }
    if (arrived()) {
      complete();
      return;
    }
    if (retry_count_ < config_.max_retries) {
      ++retry_count_;
      RCLCPP_INFO(
        node_.get_logger(), "Retrying return-home goal (%d/%d)...", retry_count_,
        config_.max_retries);
      send_goal_after(timing::RTH_RETRY_DELAY);
    } else {
      RCLCPP_ERROR(
        node_.get_logger(),
        "Nav2 rejected return-home goal after %d retries. Transitioning to ERROR.",
        config_.max_retries);
      abort("Nav2 a refusé le retour à la base");
    }
    return;
  }
  RCLCPP_INFO(node_.get_logger(), "Nav2 accepted the return-home goal.");
  retry_count_ = 0;
  goal_handle_ = goal_handle;
  goal_id_ = goal_key(goal_handle->get_goal_id());
}

void ReturnHome::result_callback(const GoalHandleNavigateToPose::WrappedResult & result)
{
  goal_handle_.reset();
  if (!state_machine_.is(RobotState::RETURNING)) {
    return;
  }

  const std::optional<double> dist = distance();
  const bool aborted = result.code == rclcpp_action::ResultCode::ABORTED;
  // Any 1 m gained on the best so far, not on the last try, starts the count again.
  if (aborted && dist) {
    progress_.record(*dist);
  }
  const bool retry = aborted && progress_.misses < config_.abort_limit;
  const double tolerance = home_tracker_.tolerance();
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED ||
    home_tracker_.is_within_tolerance(dist))
  {
    if (dist) {
      RCLCPP_INFO(
        node_.get_logger(), "Return-to-home navigation succeeded (dist=%.2f <= %.2f).",
        *dist, tolerance);
    } else {
      RCLCPP_INFO(node_.get_logger(), "Return-to-home navigation succeeded (pose unavailable).");
    }
    complete();
  } else if (retry) {
    // Nav2 also aborts on a passing hiccup, such as a late transform under load.
    ++progress_.misses;
    if (dist) {
      RCLCPP_WARN(
        node_.get_logger(),
        "Return-home navigation aborted (dist=%.2f), sending it again in %d s (%d/%d).",
        *dist, static_cast<int>(timing::RTH_ABORT_RETRY_DELAY.count()),
        progress_.misses, config_.abort_limit);
    } else {
      RCLCPP_WARN(
        node_.get_logger(),
        "Return-home navigation aborted (pose unavailable), sending it again in %d s (%d/%d).",
        static_cast<int>(timing::RTH_ABORT_RETRY_DELAY.count()),
        progress_.misses, config_.abort_limit);
    }
    send_goal_after(timing::RTH_ABORT_RETRY_DELAY);
  } else {
    if (dist) {
      RCLCPP_WARN(
        node_.get_logger(),
        "Return-home navigation ended with code %d (dist=%.2f > %.2f). Transitioning to ERROR.",
        static_cast<int>(result.code), *dist, tolerance);
    } else {
      RCLCPP_WARN(
        node_.get_logger(),
        "Return-home navigation ended with code %d (pose unavailable). Transitioning to ERROR.",
        static_cast<int>(result.code));
    }
    abort(
      "Retour à la base échoué à " +
      (dist ? french_decimal(*dist) + " m" : std::string("une distance inconnue")) +
      " du but (tolérance " + french_decimal(tolerance) + " m)");
  }
}

}  // namespace go2_state_manager
