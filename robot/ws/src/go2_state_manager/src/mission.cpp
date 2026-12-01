// Copyright 2026 INF3995-102
#include <memory>
#include <string>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

bool StateManager::start_mission(const std::string & algorithm_id)
{
  if (!state_machine_.is(RobotState::IDLE) || missions_->pending()) {
    return false;
  }

  if (is_battery_low()) {
    RCLCPP_WARN(
      get_logger(),
      "Cannot start mission: battery level (%.1f%%) is at or below threshold (%.1f%%)",
      battery_monitor_.percent(), battery_monitor_.low_threshold());
    return false;
  }
  if (!readiness_->ready()) {
    RCLCPP_WARN(get_logger(), "Cannot start mission: Nav2 or the legs are not active yet");
    return false;
  }

  if (!missions_->can_start(algorithm_id)) {
    return false;
  }

  missions_->begin(algorithm_id);
  base_->reset_mission_distance();
  state_machine_.transition_to(
    RobotState::STARTING, "Mission start requested for " + algorithm_id);
  missions_->request_start(
    algorithm_id, [this](bool success, const std::string & message) {
      if (!success) {
        RCLCPP_ERROR(get_logger(), "Exploration rejected start: %s", message.c_str());
        state_machine_.transition_to(RobotState::IDLE, "Exploration rejected start: " + message);
        return;
      }
      consecutive_aborts_ = 0;
      // The explorer takes a robot outside the safety zone in first.
      geofence_policy_.set_reentry_pending(false);
      record_current_pose_as_home("mission start");
      state_machine_.transition_to(RobotState::EXPLORING, "Exploration started");
    });
  return true;
}

void StateManager::record_current_pose_as_home(const std::string & context)
{
  const auto current = current_pose_in_home_frame();
  if (!current) {
    RCLCPP_WARN(
      get_logger(),
      "Could not record home pose at %s: no TF transform or odometry available",
      context.c_str());
    return;
  }
  home_tracker_.record_home(*current);
  const auto & home = home_tracker_.home_pose();
  RCLCPP_INFO(
    get_logger(),
    "Recorded home pose at %s: x=%.2f, y=%.2f, z=%.2f, frame='%s'",
    context.c_str(), home.position.x, home.position.y, home.position.z,
    home_tracker_.frame_id().c_str());
}

bool StateManager::stop_mission()
{
  if (missions_->pending()) {
    return false;
  }

  if (state_machine_.is(RobotState::IDENTIFYING)) {
    identify_->stop();
    return true;
  }

  if (state_machine_.is(RobotState::NAVIGATING)) {
    if (!geofence_policy_.entering()) {
      record_current_pose_as_home("mission stop");
    }
    end_trajectory(
      TrajectoryStatus::CANCELED, patrol_ ? "Patrouille arrêtée" : "Trajectoire annulée");
    return true;
  }

  if (state_machine_.is(RobotState::IDLE) && trajectory_status_ == TrajectoryStatus::BLOCKED) {
    clear_trajectory();
    return true;
  }

  if (!state_machine_.is(RobotState::EXPLORING) && !state_machine_.is(RobotState::RETURNING)) {
    return false;
  }

  if (state_machine_.is(RobotState::EXPLORING)) {
    return missions_->stop(
      [this](bool success, const std::string & message) {
        base_->halt();
        record_current_pose_as_home("mission stop");
        if (success) {
          state_machine_.transition_to(RobotState::IDLE);
        } else {
          RCLCPP_ERROR(get_logger(), "Exploration rejected stop: %s", message.c_str());
          state_machine_.transition_to(RobotState::IDLE, "Exploration rejected stop: " + message);
        }
      });
  }
  reset_return_home();
  missions_->clear();
  base_->halt();
  state_machine_.transition_to(RobotState::IDLE);
  return true;
}

void StateManager::exploration_status_callback(
  const go2_msgs::msg::ExplorationStatus::SharedPtr message)
{
  if (!state_machine_.is(RobotState::EXPLORING)) {
    return;
  }
  if (message->status == go2_msgs::msg::ExplorationStatus::SUCCEEDED ||
    message->status == go2_msgs::msg::ExplorationStatus::CANCELED)
  {
    base_->set_navigation_active(false);
    missions_->clear();
    state_machine_.transition_to(RobotState::IDLE);
  } else if (message->status == go2_msgs::msg::ExplorationStatus::FAILED) {
    // Return home instead of waiting where the exploration gave up. Going
    // straight from EXPLORING to RETURNING keeps the walk back in the mission,
    // which the ground station would close on an IDLE in between. The explorer
    // has already stopped, so there is no behaviour left to wait for.
    missions_->clear();
    RCLCPP_WARN(get_logger(), "Exploration ended (status FAILED); returning home");
    if (!return_home()) {
      base_->set_navigation_active(false);
      state_machine_.transition_to(RobotState::IDLE, "Exploration ended (status FAILED)");
    }
  }
}

}  // namespace go2_state_manager
