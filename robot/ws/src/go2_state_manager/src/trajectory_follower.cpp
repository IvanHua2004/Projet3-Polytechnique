// Copyright 2026 INF3995-102
#include "go2_state_manager/trajectory_follower.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "go2_nav/map_reach.hpp"
#include "go2_state_manager/pose_math.hpp"

namespace go2_state_manager
{

TrajectoryFollower::TrajectoryFollower(
  rclcpp::Node & node, StateMachine & state_machine, RobotBase & base,
  GeofencePolicy & geofence_policy, NavClient nav_client, StepPlanner step_planner,
  const Config & config)
: node_(node),
  state_machine_(state_machine),
  base_(base),
  geofence_policy_(geofence_policy),
  nav_client_(std::move(nav_client)),
  step_planner_(std::move(step_planner)),
  config_(config),
  status_publisher_(
    node.create_publisher<TrajectoryStatus>(
      "/" + config.robot_id + "/" + topics::TRAJECTORY_STATUS, QUEUE_DEPTH)),
  cliff_stop_subscription_(
    node.create_subscription<go2_msgs::msg::SafetyAlert>(
      topics::CLIFF_STOP, QUEUE_DEPTH,
      [this](const go2_msgs::msg::SafetyAlert & stop) {cliff_stop_callback(stop);}))
{
}

void TrajectoryFollower::start(
  const std::vector<geometry_msgs::msg::Point> & waypoints, const std::string & reason,
  bool entering_geofence, WalkObserver * observer)
{
  geofence_policy_.set_entering(entering_geofence);
  observer_ = observer;
  waypoints_ = waypoints;
  index_ = 0;
  abort_count_ = 0;
  step_progress_ = Progress{};
  rejections_ = 0;
  status_ = TrajectoryStatus::RUNNING;
  message_ = geofence_policy_.entering() ?
    "Entrée dans la zone de sécurité" : "En route vers le " + label();
  state_machine_.transition_to(RobotState::NAVIGATING, reason);
  base_.set_navigation_active(true);
  send_goal();
  publish_status();
}

void TrajectoryFollower::go_to(std::size_t index)
{
  index_ = index;
  abort_count_ = 0;
  step_progress_ = Progress{};
  message_ = "En route vers le " + label();
  send_goal();
  publish_status();
}

void TrajectoryFollower::pause()
{
  abort_count_ = 0;
  base_.stop();
  message_ = "Pause au " + label();
  publish_status();
}

void TrajectoryFollower::retarget(const geometry_msgs::msg::Point & point)
{
  waypoints_.front() = point;
  abort_count_ = 0;
  step_progress_ = Progress{};
  send_goal();
  publish_status();
}

void TrajectoryFollower::send_goal()
{
  NavigateToPose::Goal goal;
  goal.pose.header.stamp = rclcpp::Time(0);
  goal.pose.header.frame_id = MAP_FRAME;
  const geometry_msgs::msg::Point & waypoint = waypoints_.at(index_);
  const go2_nav::ZonePoint step = step_planner_({waypoint.x, waypoint.y});
  is_step_ = step.x != waypoint.x || step.y != waypoint.y;
  if (is_step_) {
    RCLCPP_INFO(
      node_.get_logger(), "Waypoint %zu is off this robot's map: walking to (%.2f, %.2f) first",
      index_ + 1, step.x, step.y);
  }
  goal.pose.pose.position.x = step.x;
  goal.pose.pose.position.y = step.y;
  goal.pose.pose.orientation.w = 1.0;

  const auto sequence = ++goal_sequence_;
  goal_sent_at_ = node_.get_clock()->now();
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback =
    [this, sequence](GoalHandleNavigateToPose::SharedPtr goal_handle) {
      if (sequence != goal_sequence_) {
        if (goal_handle) {
          nav_client_->async_cancel_goal(goal_handle);
        }
        return;
      }
      if (!goal_handle) {
        // Nav2 takes goals only once active, a few seconds after its action server is up; a
        // zone the backend sends a robot coming online is walked into then. Tried again.
        if (geofence_policy_.entering() && ++rejections_ <= timing::ENTRY_REJECTION_LIMIT) {
          resend_goal_after(timing::ENTRY_REJECTION_RETRY_DELAY);
          return;
        }
        waypoint_unreachable("Nav2 a refusé le point " + std::to_string(index_ + 1));
        return;
      }
      rejections_ = 0;
      goal_handle_ = goal_handle;
    };
  options.result_callback =
    [this, sequence](const GoalHandleNavigateToPose::WrappedResult & wrapped) {
      if (sequence != goal_sequence_) {
        return;
      }
      result(wrapped.code);
    };
  nav_client_->async_send_goal(goal, options);
}

void TrajectoryFollower::result(rclcpp_action::ResultCode code)
{
  goal_handle_.reset();
  if (!state_machine_.is(RobotState::NAVIGATING)) {
    return;
  }
  const bool retry =
    code == rclcpp_action::ResultCode::ABORTED && abort_count_ < config_.abort_limit;
  if (code == rclcpp_action::ResultCode::SUCCEEDED && is_step_) {
    step();
  } else if (code == rclcpp_action::ResultCode::SUCCEEDED) {
    waypoint_reached();
  } else if (retry) {
    ++abort_count_;
    RCLCPP_WARN(
      node_.get_logger(), "Waypoint %zu aborted, sending it again in %d s (%d/%d)",
      index_ + 1, static_cast<int>(timing::RTH_ABORT_RETRY_DELAY.count()), abort_count_,
      config_.abort_limit);
    // Resent at once, the goal hits the same late map -> odom transform and a patrol gives up on
    // every checkpoint within a quarter second.
    resend_goal_after(timing::RTH_ABORT_RETRY_DELAY);
  } else if (code == rclcpp_action::ResultCode::CANCELED) {
    end(
      TrajectoryStatus::CANCELED,
      "Trajet vers le point " + std::to_string(index_ + 1) + " annulé");
  } else {
    waypoint_unreachable(unreachable_message());
  }
}

void TrajectoryFollower::waypoint_reached()
{
  if (observer_) {
    observer_->reached();
  } else if (index_ + 1 < waypoints_.size()) {
    go_to(index_ + 1);
  } else {
    end(
      TrajectoryStatus::SUCCEEDED,
      geofence_policy_.entering() ? "Dans la zone de sécurité" : "Trajectoire terminée");
  }
}

void TrajectoryFollower::waypoint_unreachable(const std::string & message)
{
  if (observer_ && observer_->skip_unreachable(message)) {
    return;
  }
  end(TrajectoryStatus::BLOCKED, observer_ ? observer_->gave_up_message() : message);
}

void TrajectoryFollower::step()
{
  // At the edge of its map: aim again once SLAM has drawn what it now sees. A waypoint just past
  // that edge may never get onto the map: near enough, it is reached.
  const geometry_msgs::msg::Point & waypoint = waypoints_.at(index_);
  const std::optional<go2_nav::ZonePoint> position = base_.position_in_map();
  const double distance = position ?
    std::hypot(position->x - waypoint.x, position->y - waypoint.y) :
    std::numeric_limits<double>::infinity();
  if (distance <= go2_nav::MAP_EDGE_MARGIN) {
    waypoint_reached();
    return;
  }
  // Steps get nav_abort_limit tries, not trajectory_abort_limit: an edge reached is no failure,
  // only one that brings it no closer, and a slowly mapped tunnel needs a few of those.
  if (!step_progress_.record(distance) && ++step_progress_.misses > config_.step_limit) {
    waypoint_unreachable(unreachable_message());
    return;
  }
  resend_goal_after(timing::RTH_ABORT_RETRY_DELAY);
}

void TrajectoryFollower::resend_goal_after(std::chrono::milliseconds delay)
{
  // Only if the trajectory is still the one this goal belongs to.
  const uint64_t sequence = goal_sequence_;
  step_timer_ = node_.create_wall_timer(
    delay, [this, sequence]() {
      step_timer_->cancel();
      if (sequence == goal_sequence_ && state_machine_.is(RobotState::NAVIGATING)) {
        send_goal();
      }
    });
}

std::string TrajectoryFollower::label() const
{
  return observer_ ? observer_->label(index_) : "point " + std::to_string(index_ + 1);
}

std::string TrajectoryFollower::unreachable_message() const
{
  return geofence_policy_.entering() ?
         "La zone de sécurité est inaccessible" :
         "Le point " + std::to_string(index_ + 1) + " est inaccessible";
}

void TrajectoryFollower::cliff_stop_callback(const go2_msgs::msg::SafetyAlert & stop)
{
  if (stop.cause != go2_msgs::msg::SafetyAlert::CLIFF ||
    !state_machine_.is(RobotState::NAVIGATING) ||
    !running() || geofence_policy_.entering() ||
    (goal_sent_at_ &&
    (node_.get_clock()->now() - *goal_sent_at_).seconds() < timing::CLIFF_GRACE_SECONDS))
  {
    return;
  }
  end(
    TrajectoryStatus::BLOCKED,
    "Vide détecté à " + french_decimal(stop.distance) +
    " m devant le robot, en route vers le point " + std::to_string(index_ + 1));
}

void TrajectoryFollower::abandon(uint8_t status, const std::string & message)
{
  if (observer_) {
    observer_->abandoned();
  }
  ++goal_sequence_;
  if (goal_handle_ && nav_client_) {
    nav_client_->async_cancel_goal(goal_handle_);
  }
  goal_handle_.reset();
  geofence_policy_.set_entering(false);
  status_ = status;
  message_ = message;
  if (status == TrajectoryStatus::BLOCKED) {
    RCLCPP_WARN(node_.get_logger(), "Trajectory blocked: %s", message.c_str());
  }
  publish_status();
}

void TrajectoryFollower::end(uint8_t status, const std::string & message)
{
  abandon(status, message);
  base_.halt();
  state_machine_.transition_to(RobotState::IDLE, message);
}

void TrajectoryFollower::clear()
{
  waypoints_.clear();
  index_ = 0;
  abort_count_ = 0;
  observer_ = nullptr;
  status_ = TrajectoryStatus::IDLE;
  message_.clear();
  base_.stop();
  publish_status();
}

void TrajectoryFollower::publish_status()
{
  TrajectoryStatus status;
  status.robot_id = config_.robot_id;
  status.status = status_;
  status.current_waypoint = static_cast<uint32_t>(index_);
  status.waypoint_count = static_cast<uint32_t>(waypoints_.size());
  status.waypoints = waypoints_;
  status.message = message_;
  if (observer_) {
    observer_->fill(status);
  }
  status_publisher_->publish(status);
}

const std::vector<geometry_msgs::msg::Point> & TrajectoryFollower::waypoints() const
{
  return waypoints_;
}

std::size_t TrajectoryFollower::index() const
{
  return index_;
}

uint8_t TrajectoryFollower::status() const
{
  return status_;
}

bool TrajectoryFollower::running() const
{
  return status_ == TrajectoryStatus::RUNNING;
}

const WalkObserver * TrajectoryFollower::observer() const
{
  return observer_;
}

}  // namespace go2_state_manager
