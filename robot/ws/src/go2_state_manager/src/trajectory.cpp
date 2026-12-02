// Copyright 2026 INF3995-102
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

std::string StateManager::trajectory_refusal(
  const std::vector<geometry_msgs::msg::Point> & waypoints) const
{
  if (waypoints.empty()) {
    return "La trajectoire n'a aucun point";
  }
  for (const auto & waypoint : waypoints) {
    if (!std::isfinite(waypoint.x) || !std::isfinite(waypoint.y)) {
      return "Les points doivent avoir des coordonnées finies";
    }
  }
  if (const auto outside = first_waypoint_outside(waypoints)) {
    return "Le point " + std::to_string(*outside + 1) + " est hors de la zone de sécurité";
  }
  if (state_ == RobotState::ERROR) {
    return "Le robot est en erreur";
  }
  if (!ready()) {
    return "Le robot n'est pas prêt : son Nav2 n'est pas encore actif";
  }
  if (state_ != RobotState::IDLE || mission_start_pending_ || mission_stop_pending_) {
    return "Le robot est occupé";
  }
  if (is_battery_low()) {
    return "Batterie trop faible pour suivre une trajectoire";
  }
  if (!nav_client_ || !nav_client_->action_server_is_ready()) {
    return "Nav2 n'est pas disponible";
  }
  return "";
}

bool StateManager::follow_trajectory(const std::vector<geometry_msgs::msg::Point> & waypoints)
{
  if (!trajectory_refusal(waypoints).empty()) {
    return false;
  }
  start_trajectory(
    waypoints, "Manual trajectory of " + std::to_string(waypoints.size()) + " waypoint(s)");
  return true;
}

void StateManager::start_trajectory(
  const std::vector<geometry_msgs::msg::Point> & waypoints, const std::string & reason,
  bool entering_geofence, bool patrol)
{
  geofence_policy_.set_entering(entering_geofence);
  trajectory_ = waypoints;
  trajectory_index_ = 0;
  trajectory_abort_count_ = 0;
  patrol_ = patrol;
  patrol_lap_ = patrol ? 1 : 0;
  patrol_skipped_ = 0;
  trajectory_step_progress_ = Progress{};
  trajectory_rejections_ = 0;
  trajectory_status_ = TrajectoryStatus::RUNNING;
  trajectory_message_ =
    geofence_policy_.entering() ?
    "Entrée dans la zone de sécurité" : "En route vers le " + checkpoint_label();
  if (fallback_service_) {
    fallback_service_->notify_mission_started();
  }
  transition_to(RobotState::NAVIGATING, reason);
  navigation_active_ = true;
  send_trajectory_goal();
  publish_trajectory_status();
}

void StateManager::send_trajectory_goal()
{
  NavigateToPose::Goal goal;
  goal.pose.header.stamp = rclcpp::Time(0);
  goal.pose.header.frame_id = MAP_FRAME;
  const geometry_msgs::msg::Point & waypoint = trajectory_.at(trajectory_index_);
  const go2_nav::ZonePoint step = nav_step({waypoint.x, waypoint.y});
  trajectory_step_ = step.x != waypoint.x || step.y != waypoint.y;
  if (trajectory_step_) {
    RCLCPP_INFO(
      get_logger(), "Waypoint %zu is off this robot's map: walking to (%.2f, %.2f) first",
      trajectory_index_ + 1, step.x, step.y);
  }
  goal.pose.pose.position.x = step.x;
  goal.pose.pose.position.y = step.y;
  goal.pose.pose.orientation.w = 1.0;

  const auto sequence = ++trajectory_goal_sequence_;
  trajectory_goal_sent_at_ = get_clock()->now();
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback =
    [this, sequence](GoalHandleNavigateToPose::SharedPtr goal_handle) {
      if (sequence != trajectory_goal_sequence_) {
        if (goal_handle) {
          nav_client_->async_cancel_goal(goal_handle);
        }
        return;
      }
      if (!goal_handle) {
        // Nav2 takes goals only once active, a few seconds after its action server is up; a
        // zone the backend sends a robot coming online is walked into then. Tried again.
        if (geofence_policy_.entering() &&
          ++trajectory_rejections_ <= timing::ENTRY_REJECTION_LIMIT)
        {
          resend_trajectory_goal_after(timing::ENTRY_REJECTION_RETRY_DELAY);
          return;
        }
        waypoint_unreachable("Nav2 a refusé le point " + std::to_string(trajectory_index_ + 1));
        return;
      }
      trajectory_rejections_ = 0;
      trajectory_goal_handle_ = goal_handle;
    };
  options.result_callback =
    [this, sequence](const GoalHandleNavigateToPose::WrappedResult & result) {
      if (sequence != trajectory_goal_sequence_) {
        return;
      }
      trajectory_result(result.code);
    };
  nav_client_->async_send_goal(goal, options);
}

void StateManager::trajectory_result(rclcpp_action::ResultCode code)
{
  trajectory_goal_handle_.reset();
  if (state_ != RobotState::NAVIGATING) {
    return;
  }
  const bool retry =
    code == rclcpp_action::ResultCode::ABORTED && trajectory_abort_count_ < trajectory_abort_limit_;
  if (code == rclcpp_action::ResultCode::SUCCEEDED && trajectory_step_) {
    step_trajectory();
  } else if (code == rclcpp_action::ResultCode::SUCCEEDED) {
    waypoint_reached();
  } else if (retry) {
    ++trajectory_abort_count_;
    RCLCPP_WARN(
      get_logger(), "Waypoint %zu aborted, sending it again (%d/%d)",
      trajectory_index_ + 1, trajectory_abort_count_, trajectory_abort_limit_);
    send_trajectory_goal();
  } else if (code == rclcpp_action::ResultCode::CANCELED) {
    end_trajectory(
      TrajectoryStatus::CANCELED,
      "Trajet vers le point " + std::to_string(trajectory_index_ + 1) + " annulé");
  } else {
    waypoint_unreachable(
      geofence_policy_.entering() ? "La zone de sécurité est inaccessible" :
      "Le point " + std::to_string(trajectory_index_ + 1) + " est inaccessible");
  }
}

void StateManager::waypoint_reached()
{
  if (patrol_) {
    arrive_at_checkpoint();
  } else {
    advance_trajectory();
  }
}

void StateManager::waypoint_unreachable(const std::string & message)
{
  // A patrol runs until the operator stops it, so one checkpoint the robot
  // cannot reach, behind an obstacle dropped since, must not end it. It ends
  // only when the robot has given up on every checkpoint in a row.
  if (patrol_ && ++patrol_skipped_ < trajectory_.size()) {
    RCLCPP_WARN(get_logger(), "%s, skipping it", message.c_str());
    next_checkpoint();
    return;
  }
  end_trajectory(
    TrajectoryStatus::BLOCKED,
    patrol_ ? "Aucun point de contrôle de la patrouille n'est accessible" : message);
}

void StateManager::step_trajectory()
{
  // At the edge of its map: aim again once SLAM has drawn what it now sees. A waypoint just past
  // that edge may never get onto the map: near enough, it is reached.
  const geometry_msgs::msg::Point & waypoint = trajectory_.at(trajectory_index_);
  const std::optional<go2_nav::ZonePoint> position = robot_position_in_map();
  const double distance = position ?
    std::hypot(position->x - waypoint.x, position->y - waypoint.y) :
    std::numeric_limits<double>::infinity();
  if (distance <= go2_nav::MAP_EDGE_MARGIN) {
    waypoint_reached();
    return;
  }
  // Steps get nav_abort_limit tries, not trajectory_abort_limit: an edge reached is no failure,
  // only one that brings it no closer, and a slowly mapped tunnel needs a few of those.
  if (!trajectory_step_progress_.record(distance) &&
    ++trajectory_step_progress_.misses > abort_limit_)
  {
    waypoint_unreachable(
      geofence_policy_.entering() ? "La zone de sécurité est inaccessible" :
      "Le point " + std::to_string(trajectory_index_ + 1) + " est inaccessible");
    return;
  }
  resend_trajectory_goal_after(timing::RTH_ABORT_RETRY_DELAY);
}

void StateManager::resend_trajectory_goal_after(std::chrono::milliseconds delay)
{
  // Only if the trajectory is still the one this goal belongs to.
  const uint64_t sequence = trajectory_goal_sequence_;
  trajectory_step_timer_ = create_wall_timer(
    delay, [this, sequence]() {
      trajectory_step_timer_->cancel();
      if (sequence == trajectory_goal_sequence_ && state_ == RobotState::NAVIGATING) {
        send_trajectory_goal();
      }
    });
}

void StateManager::advance_trajectory()
{
  ++trajectory_index_;
  trajectory_abort_count_ = 0;
  trajectory_step_progress_ = Progress{};
  if (trajectory_index_ >= trajectory_.size()) {
    trajectory_index_ = trajectory_.size() - 1;
    end_trajectory(
      TrajectoryStatus::SUCCEEDED,
      geofence_policy_.entering() ? "Dans la zone de sécurité" : "Trajectoire terminée");
    return;
  }
  trajectory_message_ = "En route vers le " + checkpoint_label();
  send_trajectory_goal();
  publish_trajectory_status();
}

void StateManager::cliff_stop_callback(const go2_msgs::msg::SafetyAlert & stop)
{
  if (stop.cause != go2_msgs::msg::SafetyAlert::CLIFF || state_ != RobotState::NAVIGATING ||
    trajectory_status_ != TrajectoryStatus::RUNNING || geofence_policy_.entering() ||
    (trajectory_goal_sent_at_ &&
    (get_clock()->now() - *trajectory_goal_sent_at_).seconds() < timing::CLIFF_GRACE_SECONDS))
  {
    return;
  }
  end_trajectory(
    TrajectoryStatus::BLOCKED,
    "Vide détecté à " + french_decimal(stop.distance) +
    " m devant le robot, en route vers le point " + std::to_string(trajectory_index_ + 1));
}

void StateManager::abandon_trajectory(uint8_t status, const std::string & message)
{
  stop_dwell();
  ++trajectory_goal_sequence_;
  if (trajectory_goal_handle_ && nav_client_) {
    nav_client_->async_cancel_goal(trajectory_goal_handle_);
  }
  trajectory_goal_handle_.reset();
  geofence_policy_.set_entering(false);
  trajectory_status_ = status;
  trajectory_message_ = message;
  if (status == TrajectoryStatus::BLOCKED) {
    RCLCPP_WARN(get_logger(), "Trajectory blocked: %s", message.c_str());
  }
  publish_trajectory_status();
}

void StateManager::end_trajectory(uint8_t status, const std::string & message)
{
  abandon_trajectory(status, message);
  navigation_active_ = false;
  stop_robot();
  transition_to(RobotState::IDLE, message);
}

void StateManager::clear_trajectory()
{
  trajectory_.clear();
  trajectory_index_ = 0;
  trajectory_abort_count_ = 0;
  patrol_ = false;
  patrol_lap_ = 0;
  trajectory_status_ = TrajectoryStatus::IDLE;
  trajectory_message_.clear();
  stop_robot();
  publish_trajectory_status();
}

void StateManager::publish_trajectory_status()
{
  TrajectoryStatus message;
  message.robot_id = robot_id_;
  message.status = trajectory_status_;
  message.current_waypoint = static_cast<uint32_t>(trajectory_index_);
  message.waypoint_count = static_cast<uint32_t>(trajectory_.size());
  message.waypoints = trajectory_;
  message.message = trajectory_message_;
  message.patrol = patrol_;
  message.lap = patrol_lap_;
  trajectory_status_publisher_->publish(message);
}

void StateManager::follow_trajectory_callback(
  const std::shared_ptr<go2_msgs::srv::FollowTrajectory::Request> request,
  std::shared_ptr<go2_msgs::srv::FollowTrajectory::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  response->message = trajectory_refusal(request->waypoints);
  response->success = response->message.empty() && follow_trajectory(request->waypoints);
  if (response->success) {
    response->message = "Suit " + std::to_string(request->waypoints.size()) + " point(s)";
  }
}

}  // namespace go2_state_manager
