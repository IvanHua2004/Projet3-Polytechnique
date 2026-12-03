// Copyright 2026 INF3995-102
#include "go2_state_manager/identify_gesture_player.hpp"

#include <chrono>

namespace go2_state_manager
{

IdentifyGesturePlayer::IdentifyGesturePlayer(
  rclcpp::Node & node, StateMachine & state_machine, RobotBase & base,
  const IdentifyGesture & gesture)
: node_(node), state_machine_(state_machine), base_(base), gesture_(gesture)
{
}

bool IdentifyGesturePlayer::start()
{
  if (state_machine_.is(RobotState::ERROR) || state_machine_.is(RobotState::IDENTIFYING)) {
    return false;
  }

  previous_state_ = state_machine_.state();
  state_machine_.transition_to(RobotState::IDENTIFYING, "Self-identify gesture requested");
  started_ = std::chrono::steady_clock::now();
  timer_ = node_.create_wall_timer(timing::IDENTIFY_FRAME_PERIOD, [this]() {play();});
  return true;
}

void IdentifyGesturePlayer::play()
{
  if (!state_machine_.is(RobotState::IDENTIFYING)) {
    return;
  }
  const auto now_steady = std::chrono::steady_clock::now();
  const double elapsed = std::chrono::duration<double>(now_steady - started_).count();
  if (elapsed >= gesture_.duration) {
    stop(previous_state_);
    return;
  }
  base_.publish_body_pose(identify_pose(gesture_, elapsed));
}

void IdentifyGesturePlayer::stop(uint8_t next_state)
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  geometry_msgs::msg::Pose neutral;
  neutral.orientation.w = 1.0;
  base_.publish_body_pose(neutral);
  state_machine_.transition_to(next_state, "Self-identify gesture finished");
}

}  // namespace go2_state_manager
