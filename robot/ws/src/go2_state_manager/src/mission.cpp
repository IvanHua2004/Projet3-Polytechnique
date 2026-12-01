// Copyright 2026 INF3995-102
#include <cmath>
#include <functional>
#include <string>
#include <utility>
#include <vector>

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
      return_home_->record_current_pose("mission start");
      state_machine_.transition_to(RobotState::EXPLORING, "Exploration started");
    });
  return true;
}

bool StateManager::return_home()
{
  if (state_machine_.is(RobotState::ERROR) || state_machine_.is(RobotState::RETURNING) ||
    !home_tracker_.has_home_pose() || !readiness_->ready())
  {
    return false;
  }

  if (!state_machine_.is(RobotState::IDLE) && !state_machine_.is(RobotState::EXPLORING) &&
    !state_machine_.is(RobotState::NAVIGATING))
  {
    return false;
  }

  geofence_->clear();
  // Whoever started it, a return under the threshold is the one the battery calls for.
  battery_monitor_.on_return_home_started();
  return_home_->start(
    [this](std::function<void()> on_stopped) {
      return missions_->stop_active(std::move(on_stopped));
    });
  return true;
}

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
  if (const auto outside = geofence_policy_.first_waypoint_outside(waypoints)) {
    return "Le point " + std::to_string(*outside + 1) + " est hors de la zone de sécurité";
  }
  if (state_machine_.is(RobotState::ERROR)) {
    return "Le robot est en erreur";
  }
  if (!readiness_->ready()) {
    return "Le robot n'est pas prêt : son Nav2 n'est pas encore actif";
  }
  if (!state_machine_.is(RobotState::IDLE) || missions_->pending()) {
    return "Le robot est occupé";
  }
  if (is_battery_low()) {
    return "Batterie trop faible pour suivre une trajectoire";
  }
  if (!readiness_->nav2_server_ready()) {
    return "Nav2 n'est pas disponible";
  }
  return "";
}

bool StateManager::follow_trajectory(const std::vector<geometry_msgs::msg::Point> & waypoints)
{
  if (!trajectory_refusal(waypoints).empty()) {
    return false;
  }
  trajectory_->start(
    waypoints, "Manual trajectory of " + std::to_string(waypoints.size()) + " waypoint(s)");
  return true;
}

std::string StateManager::patrol_refusal(
  const std::vector<geometry_msgs::msg::Point> & checkpoints) const
{
  if (checkpoints.size() < MIN_PATROL_CHECKPOINTS) {
    return "Une patrouille demande au moins " + std::to_string(MIN_PATROL_CHECKPOINTS) +
           " points de contrôle";
  }
  return trajectory_refusal(checkpoints);
}

bool StateManager::start_patrol(const std::vector<geometry_msgs::msg::Point> & checkpoints)
{
  if (!patrol_refusal(checkpoints).empty()) {
    return false;
  }
  patrol_->start(checkpoints);
  return true;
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
      return_home_->record_current_pose("mission stop");
    }
    trajectory_->end(
      TrajectoryStatus::CANCELED, patrol_->active() ? "Patrouille arrêtée" : "Trajectoire annulée");
    return true;
  }

  if (state_machine_.is(RobotState::IDLE) && trajectory_->status() == TrajectoryStatus::BLOCKED) {
    trajectory_->clear();
    return true;
  }

  if (!state_machine_.is(RobotState::EXPLORING) && !state_machine_.is(RobotState::RETURNING)) {
    return false;
  }

  if (state_machine_.is(RobotState::EXPLORING)) {
    return missions_->stop(
      [this](bool success, const std::string & message) {
        base_->halt();
        return_home_->record_current_pose("mission stop");
        if (success) {
          state_machine_.transition_to(RobotState::IDLE);
        } else {
          RCLCPP_ERROR(get_logger(), "Exploration rejected stop: %s", message.c_str());
          state_machine_.transition_to(RobotState::IDLE, "Exploration rejected stop: " + message);
        }
      });
  }
  return_home_->reset();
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
