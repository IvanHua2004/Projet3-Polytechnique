// Copyright 2026 INF3995-102
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

namespace
{
constexpr double RAD_TO_DEG = 180.0 / M_PI;
constexpr std::size_t FALL_REASON_SIZE = 96;
}  // namespace

bool StateManager::start_mission(const std::string & algorithm_id)
{
  if (!state_machine_.is(RobotState::IDLE) || missions_->pending()) {
    return false;
  }

  if (!fallback_service_->can_start_mission()) {
    RCLCPP_WARN(
      get_logger(), "Cannot start mission: communication with robot is lost (odometry timeout)");
    return false;
  }
  if (is_battery_low()) {
    RCLCPP_WARN(
      get_logger(),
      "Cannot start mission: battery level (%.1f%%) is at or below threshold (%.1f%%)",
      battery_monitor_.percent(), battery_monitor_.low_threshold());
    return false;
  }
  if (!ready()) {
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
      // A communication loss can put the robot in ERROR while the explorer answers.
      if (!state_machine_.is(RobotState::STARTING)) {
        return;
      }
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

bool StateManager::return_home(const std::string & reason)
{
  if (state_machine_.is(RobotState::ERROR) || state_machine_.is(RobotState::RETURNING) ||
    !home_tracker_.has_home_pose() || !ready())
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
    }, reason);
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
  if (!ready()) {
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

bool StateManager::can_recover_from_error() const
{
  return state_machine_.is(RobotState::ERROR) &&
         !fall_detector_.tilted() &&
         ready() &&
         !battery_monitor_.is_depleted() &&
         battery_monitor_.percent() > MIN_BATTERY_PERCENT;
}

bool StateManager::stop_mission()
{
  fallback_service_->notify_mission_stopped();
  if (missions_->pending()) {
    return false;
  }

  if (state_machine_.is(RobotState::ERROR)) {
    if (!can_recover_from_error()) {
      return false;
    }
    return_home_->reset();
    missions_->clear();
    base_->halt();
    state_machine_.transition_to(RobotState::IDLE, "Récupération après erreur");
    return true;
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
    // The explorer cancels the goal it may still have been walking to when the map turns out
    // fully explored: stop the legs as a stop from the station does (R.F.4).
    base_->halt();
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

void StateManager::apply_geofence(std::optional<go2_nav::Geofence> zone)
{
  if (!geofence_->apply(std::move(zone))) {
    return;
  }

  if (state_machine_.is(RobotState::NAVIGATING)) {
    // A patrol walks its whole loop again, the checkpoints behind it too.
    const std::size_t from = patrol_->active() ? 0 : trajectory_->index();
    const auto outside =
      geofence_policy_.first_waypoint_outside(trajectory_->waypoints(), from);
    if (geofence_policy_.entering()) {
      // Sent again towards the new zone at the next tick.
      trajectory_->end(
        TrajectoryStatus::CANCELED,
        geofence_policy_.zone() ?
        "La zone de sécurité a changé" : "La zone de sécurité a été retirée");
    } else if (outside) {
      trajectory_->end(
        TrajectoryStatus::BLOCKED,
        "Le point " + std::to_string(*outside + 1) +
        " est hors de la nouvelle zone de sécurité");
    }
  }
  geofence_policy_.set_reentry_pending(geofence_policy_.zone().has_value());
}

bool StateManager::can_reenter_geofence() const
{
  const bool idle = state_machine_.is(RobotState::IDLE) && !missions_->pending();
  const bool battery_unavailable = battery_monitor_.is_depleted() || is_battery_low();
  const bool nav_ready = ready() && readiness_->nav2_server_ready();
  return geofence_policy_.can_reenter(idle, battery_unavailable, nav_ready);
}

void StateManager::enter_geofence_if_outside()
{
  if (!can_reenter_geofence()) {
    return;
  }
  if (const auto entry = geofence_->entry_if_outside()) {
    trajectory_->start({entry->target}, entry->reason, true);
  }
}

void StateManager::reaim_geofence_entry()
{
  if (!state_machine_.is(RobotState::NAVIGATING) || !geofence_policy_.entering() ||
    !geofence_policy_.zone() || trajectory_->waypoints().size() != 1)
  {
    return;
  }
  if (const auto moved = geofence_->moved_entry(trajectory_->waypoints().front())) {
    trajectory_->retarget(*moved);
  }
}

void StateManager::update_battery(bool from_timer)
{
  // Use elapsed time instead of subtracting a fixed amount per callback so
  // battery drain remains correct if the executor is delayed.
  const bool at_minimum = battery_monitor_.update(
    std::chrono::steady_clock::now(), base_->moving(), !(from_timer && !base_->has_odom()));

  if (at_minimum) {
    stop_for_depleted_battery();
  } else if (battery_monitor_.is_depleted()) {
    base_->stop();
  }
}

void StateManager::stop_for_depleted_battery()
{
  if (!battery_monitor_.try_mark_depleted()) {
    return;
  }
  base_->set_navigation_active(false);
  return_home_->cancel();
  missions_->stop_active();
  base_->stop();
  state_machine_.transition_to(
    RobotState::IDLE, "Battery depleted; mission stopped and robot halted");
  RCLCPP_WARN(get_logger(), "Battery depleted; cancelling navigation and holding zero velocity");
}

void StateManager::return_home_on_low_battery()
{
  const bool mission_pending = missions_->pending();
  if (!battery_monitor_.should_trigger_return_home(state_machine_.state(), mission_pending,
      return_home_->away()))
  {
    return;
  }
  RCLCPP_WARN(
    get_logger(),
    "Battery level (%.1f%%) hit threshold (%.1f%%). Triggering automatic Return-to-Home.",
    battery_monitor_.percent(), battery_monitor_.low_threshold());
  return_home();
}

bool StateManager::is_battery_low() const
{
  return battery_monitor_.is_low();
}

// Goes to ERROR and alerts the ground station once per fall.
void StateManager::report_fall(const Tilt & tilt)
{
  char reason[FALL_REASON_SIZE];
  std::snprintf(
    reason, sizeof(reason), "Le robot est tombé (roulis %.0f°, tangage %.0f°)",
    tilt.roll * RAD_TO_DEG, tilt.pitch * RAD_TO_DEG);
  // Whatever was driving the robot (exploration, return home) must stop too,
  // or it keeps sending velocity commands to a robot lying on its side.
  base_->set_navigation_active(false);
  return_home_->reset();
  missions_->stop_active();
  base_->stop();

  // The alert goes out before ERROR: the ground station ends the robot's
  // mission on ERROR and would then drop the alert from the mission log.
  go2_msgs::msg::SafetyAlert alert;
  alert.robot_id = robot_id_;
  alert.cause = go2_msgs::msg::SafetyAlert::FALLEN;
  alert.stamp = get_clock()->now();
  safety_alert_publisher_->publish(alert);

  state_machine_.transition_to(RobotState::ERROR, reason);
}

}  // namespace go2_state_manager
