// Copyright 2026 INF3995-102
#pragma once

#include "go2_msgs/msg/patrol_snapshot.hpp"
#include "go2_msgs/msg/robot_state.hpp"
#include "go2_msgs/msg/trajectory_status.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace go2_state_manager
{

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using NavClient = rclcpp_action::Client<NavigateToPose>::SharedPtr;
using RobotState = go2_msgs::msg::RobotState;
using TrajectoryStatus = go2_msgs::msg::TrajectoryStatus;
using PatrolSnapshot = go2_msgs::msg::PatrolSnapshot;

}  // namespace go2_state_manager
