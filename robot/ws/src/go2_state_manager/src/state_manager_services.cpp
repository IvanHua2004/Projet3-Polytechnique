// Copyright 2026 INF3995-102
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

bool StateManager::valid_robot(const std::string & requested_robot_id) const
{
  return requested_robot_id.empty() || requested_robot_id == robot_id_;
}

std::string StateManager::wrong_robot_message(const std::string & requested_robot_id) const
{
  return "Ce robot est " + robot_id_ + ", pas " + requested_robot_id;
}

void StateManager::start_mission_callback(
  const std::shared_ptr<go2_msgs::srv::StartMission::Request> request,
  std::shared_ptr<go2_msgs::srv::StartMission::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  if (!fallback_service_->can_start_mission()) {
    response->success = false;
    response->message =
      "Cannot start mission: communication with robot is lost (odometry timeout)";
    return;
  }
  if (is_battery_low()) {
    response->success = false;
    response->message = "Batterie trop faible pour lancer une mission";
    return;
  }
  if (!ready()) {
    response->success = false;
    response->message = "Le robot n'est pas prêt : son Nav2 n'est pas encore actif";
    return;
  }
  const std::string algorithm_id =
    request->algorithm_id.empty() ? DEFAULT_BEHAVIOR : request->algorithm_id;
  response->success = start_mission(algorithm_id);
  response->message = response->success ? "Mission lancée" : "Mission refusée";
}

void StateManager::stop_mission_callback(
  const std::shared_ptr<go2_msgs::srv::StopMission::Request> request,
  std::shared_ptr<go2_msgs::srv::StopMission::Response> response)
{
  const bool mine = valid_robot(request->robot_id);
  if (mine) {
    // Stopped by the operator, a robot outside the safety zone stays put.
    geofence_policy_.set_reentry_pending(false);
  }
  const bool was_error = mine && state_machine_.is(RobotState::ERROR);
  response->success = mine && stop_mission();
  if (response->success) {
    response->message = was_error ? "Robot réinitialisé" : "Mission arrêtée";
  } else if (was_error) {
    response->message = fall_detector_.tilted() ?
      "Récupération refusée : le robot est tombé" :
      "Récupération refusée : le robot ne peut pas marcher";
  } else {
    response->message = "Arrêt refusé";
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
  if (!home_tracker_.has_home_pose()) {
    response->success = false;
    response->message = "Aucune position de départ enregistrée : pas encore d'odométrie";
    return;
  }
  response->success = return_home();
  response->message = response->success ? "Retour à la base lancé" : "Retour à la base refusé";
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

void StateManager::start_patrol_callback(
  const std::shared_ptr<go2_msgs::srv::StartPatrol::Request> request,
  std::shared_ptr<go2_msgs::srv::StartPatrol::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  response->message = patrol_refusal(request->checkpoints);
  response->success = response->message.empty() && start_patrol(request->checkpoints);
  if (response->success) {
    response->message =
      "Patrouille de " + std::to_string(request->checkpoints.size()) + " point(s) de contrôle";
  }
}

void StateManager::set_geofence_callback(
  const std::shared_ptr<go2_msgs::srv::SetGeofence::Request> request,
  std::shared_ptr<go2_msgs::srv::SetGeofence::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  if (state_machine_.is(RobotState::RETURNING) && !request->vertices.empty()) {
    response->success = false;
    response->message = "La zone de sécurité est indisponible pendant le retour à la base";
    return;
  }
  std::optional<go2_nav::Geofence> zone;
  response->message = geofence_policy_.refusal(request->vertices, zone);
  response->success = response->message.empty();
  if (!response->success) {
    return;
  }
  if (request->validate_only) {
    response->message =
      zone ? "Ce robot accepte la zone" : "Ce robot accepte de ne pas avoir de zone";
    return;
  }
  const bool removed = !zone;
  apply_geofence(std::move(zone));
  response->message = removed ? "Zone de sécurité retirée" : "Zone de sécurité appliquée";
}

void StateManager::set_battery_threshold_callback(
  const std::shared_ptr<go2_msgs::srv::SetBatteryThreshold::Request> request,
  std::shared_ptr<go2_msgs::srv::SetBatteryThreshold::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  if (!battery_monitor_.set_low_threshold(static_cast<double>(request->threshold))) {
    response->success = false;
    response->message = "Threshold must be between 0 and 100";
    return;
  }
  RCLCPP_INFO(
    get_logger(), "Low battery threshold updated to %.1f%%", battery_monitor_.low_threshold());
  response->success = true;
  response->message = "Battery threshold updated";
}

void StateManager::self_identify_callback(
  const std::shared_ptr<go2_msgs::srv::SelfIdentify::Request> request,
  std::shared_ptr<go2_msgs::srv::SelfIdentify::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  if (state_machine_.is(RobotState::IDENTIFYING)) {
    response->success = false;
    response->message = "Identification déjà en cours";
    return;
  }
  if (state_machine_.is(RobotState::ERROR)) {
    response->success = false;
    response->message = "Le robot est en erreur";
    return;
  }
  if (!state_machine_.is(RobotState::IDLE)) {
    response->success = false;
    response->message = "Une mission est en cours";
    return;
  }
  response->success = identify_->start();
  response->message = response->success ? "Identification en cours" : "Identification refusée";
}

}  // namespace go2_state_manager
