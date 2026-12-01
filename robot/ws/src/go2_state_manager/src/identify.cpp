// Copyright 2026 INF3995-102
#include <chrono>
#include <memory>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

bool StateManager::self_identify()
{
  if (state_machine_.is(RobotState::ERROR) || state_machine_.is(RobotState::IDENTIFYING)) {
    return false;
  }

  previous_state_ = state_machine_.state();
  state_machine_.transition_to(RobotState::IDENTIFYING, "Self-identify gesture requested");
  identify_started_ = std::chrono::steady_clock::now();
  identify_timer_ = create_wall_timer(timing::IDENTIFY_FRAME_PERIOD, [this]() {play_identify();});
  return true;
}

void StateManager::play_identify()
{
  if (!state_machine_.is(RobotState::IDENTIFYING)) {
    return;
  }
  const auto now_steady = std::chrono::steady_clock::now();
  const double elapsed = std::chrono::duration<double>(now_steady - identify_started_).count();
  if (elapsed >= identify_gesture_.duration) {
    stop_identify(previous_state_);
    return;
  }
  base_->publish_body_pose(identify_pose(identify_gesture_, elapsed));
}

void StateManager::stop_identify(uint8_t next_state)
{
  if (identify_timer_) {
    identify_timer_->cancel();
    identify_timer_.reset();
  }
  geometry_msgs::msg::Pose neutral;
  neutral.orientation.w = 1.0;
  base_->publish_body_pose(neutral);
  state_machine_.transition_to(next_state, "Self-identify gesture finished");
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
  response->success = self_identify();
  response->message = response->success ? "Identification en cours" : "Identification refusée";
}

}  // namespace go2_state_manager
