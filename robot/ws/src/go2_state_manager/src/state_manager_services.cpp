// Copyright 2026 INF3995-102
#include <memory>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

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
