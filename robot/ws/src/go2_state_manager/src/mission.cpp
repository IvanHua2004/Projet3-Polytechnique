// Copyright 2026 INF3995-102
#include <memory>
#include <string>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

bool StateManager::start_mission(const std::string & algorithm_id)
{
  if (state_ != RobotState::IDLE || mission_start_pending_ || mission_stop_pending_) {
    return false;
  }

  if (fallback_service_ && !fallback_service_->can_start_mission()) {
    RCLCPP_WARN(
      get_logger(),
      "Cannot start mission: communication with robot is lost (odometry timeout)");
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

  const auto behavior = behavior_clients_.find(algorithm_id);
  if (behavior == behavior_clients_.end()) {
    return false;
  }
  if (!behavior->second.start->service_is_ready() &&
    !behavior->second.start->wait_for_service(timing::BEHAVIOR_SERVICE_WAIT))
  {
    return false;
  }

  auto request = std::make_shared<go2_msgs::srv::StartExploration::Request>();
  request->robot_id = robot_id_;
  active_algorithm_ = algorithm_id;
  mission_distance_ = 0.0;
  mission_start_pending_ = true;
  if (fallback_service_) {
    fallback_service_->notify_mission_started();
  }
  transition_to(RobotState::STARTING, "Mission start requested for " + algorithm_id);
  behavior->second.start->async_send_request(
    request,
    [this](rclcpp::Client<go2_msgs::srv::StartExploration>::SharedFuture future) {
      mission_start_pending_ = false;
      const auto response = future.get();
      if (state_ != RobotState::STARTING) {
        return;
      }
      if (!response->success) {
        RCLCPP_ERROR(get_logger(), "Exploration rejected start: %s", response->message.c_str());
        active_algorithm_.clear();
        transition_to(RobotState::IDLE, "Exploration rejected start: " + response->message);
        return;
      }
      consecutive_aborts_ = 0;
      // The explorer takes a robot outside the safety zone in first.
      geofence_policy_.set_reentry_pending(false);
      record_current_pose_as_home("mission start");
      transition_to(RobotState::EXPLORING, "Exploration started");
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

bool StateManager::can_recover_from_error() const
{
  return state_ == RobotState::ERROR &&
         !fall_reported_ &&
         !tilted_since_.has_value() &&
         ready() &&
         !battery_monitor_.is_depleted() &&
         battery_monitor_.percent() > MIN_BATTERY_PERCENT;
}

bool StateManager::stop_mission()
{
  if (fallback_service_) {
    fallback_service_->notify_mission_stopped();
  }
  if (mission_start_pending_ || mission_stop_pending_) {
    return false;
  }

  if (state_ == RobotState::ERROR) {
    if (!can_recover_from_error()) {
      return false;
    }
    reset_return_home();
    navigation_active_ = false;
    active_algorithm_.clear();
    stop_robot();
    transition_to(RobotState::IDLE, "Récupération après erreur");
    return true;
  }

  if (state_ == RobotState::IDENTIFYING) {
    stop_identify(RobotState::IDLE);
    return true;
  }

  if (state_ == RobotState::NAVIGATING) {
    if (!geofence_policy_.entering()) {
      record_current_pose_as_home("mission stop");
    }
    end_trajectory(
      TrajectoryStatus::CANCELED, patrol_ ? "Patrouille arrêtée" : "Trajectoire annulée");
    return true;
  }

  if (state_ == RobotState::IDLE && trajectory_status_ == TrajectoryStatus::BLOCKED) {
    clear_trajectory();
    return true;
  }

  if (state_ != RobotState::EXPLORING && state_ != RobotState::RETURNING) {
    return false;
  }

  if (state_ == RobotState::EXPLORING) {
    const auto behavior = behavior_clients_.find(active_algorithm_);
    if (behavior == behavior_clients_.end()) {
      return false;
    }
    if (!behavior->second.stop->service_is_ready() &&
      !behavior->second.stop->wait_for_service(timing::BEHAVIOR_SERVICE_WAIT))
    {
      return false;
    }
    auto request = std::make_shared<go2_msgs::srv::StopExploration::Request>();
    request->robot_id = robot_id_;
    mission_stop_pending_ = true;
    behavior->second.stop->async_send_request(
      request,
      [this](rclcpp::Client<go2_msgs::srv::StopExploration>::SharedFuture future) {
        mission_stop_pending_ = false;
        const auto response = future.get();
        navigation_active_ = false;
        active_algorithm_.clear();
        stop_robot();
        record_current_pose_as_home("mission stop");
        if (response->success) {
          transition_to(RobotState::IDLE);
        } else {
          RCLCPP_ERROR(get_logger(), "Exploration rejected stop: %s", response->message.c_str());
          transition_to(RobotState::IDLE, "Exploration rejected stop: " + response->message);
        }
      });
    return true;
  }
  reset_return_home();
  navigation_active_ = false;
  active_algorithm_.clear();
  stop_robot();
  transition_to(RobotState::IDLE);
  return true;
}

bool StateManager::stop_active_behavior(
  rclcpp::Client<go2_msgs::srv::StopExploration>::CallbackType on_stopped)
{
  if (active_algorithm_.empty()) {
    return false;
  }
  const auto behavior = behavior_clients_.find(active_algorithm_);
  active_algorithm_.clear();
  if (behavior == behavior_clients_.end() || !behavior->second.stop->service_is_ready()) {
    return false;
  }
  auto request = std::make_shared<go2_msgs::srv::StopExploration::Request>();
  request->robot_id = robot_id_;
  if (on_stopped) {
    behavior->second.stop->async_send_request(request, on_stopped);
  } else {
    behavior->second.stop->async_send_request(request);
  }
  return true;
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
  if (fallback_service_ && !fallback_service_->can_start_mission()) {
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
  const bool was_error = mine && state_ == RobotState::ERROR;
  response->success = mine && stop_mission();
  if (response->success) {
    response->message = was_error ? "Robot réinitialisé" : "Mission arrêtée";
  } else if (was_error) {
    response->message = fall_reported_ || tilted_since_.has_value() ?
      "Récupération refusée : le robot est tombé" :
      "Récupération refusée : le robot ne peut pas marcher";
  } else {
    response->message = "Arrêt refusé";
  }
}

void StateManager::exploration_status_callback(
  const go2_msgs::msg::ExplorationStatus::SharedPtr message)
{
  if (state_ != RobotState::EXPLORING) {
    return;
  }
  if (message->status == go2_msgs::msg::ExplorationStatus::SUCCEEDED ||
    message->status == go2_msgs::msg::ExplorationStatus::CANCELED)
  {
    navigation_active_ = false;
    active_algorithm_.clear();
    transition_to(RobotState::IDLE);
  } else if (message->status == go2_msgs::msg::ExplorationStatus::FAILED) {
    // Return home instead of waiting where the exploration gave up. Going
    // straight from EXPLORING to RETURNING keeps the walk back in the mission,
    // which the ground station would close on an IDLE in between. The explorer
    // has already stopped, so there is no behaviour left to wait for.
    active_algorithm_.clear();
    RCLCPP_WARN(get_logger(), "Exploration ended (status FAILED); returning home");
    if (!return_home()) {
      navigation_active_ = false;
      transition_to(RobotState::IDLE, "Exploration ended (status FAILED)");
    }
  }
}

}  // namespace go2_state_manager
