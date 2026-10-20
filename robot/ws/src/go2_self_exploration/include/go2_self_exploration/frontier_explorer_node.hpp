// Copyright 2026 INF3995-102
#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "go2_self_exploration/frontier_explorer.hpp"
#include "go2_msgs/msg/exploration_goal.hpp"
#include "go2_msgs/msg/robot_state.hpp"

namespace go2_self_exploration
{
class FrontierExplorerNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using ExplorationGoal = go2_msgs::msg::ExplorationGoal;

  FrontierExplorerNode();
  bool explorationFinished() const;

private:
  struct BannedGoal
  {
    robot_utils::Point2D position;
    rclcpp::Time expires_at;
  };

  struct AnnouncedGoal
  {
    robot_utils::Point2D position;
    rclcpp::Time received_at;
  };

  static constexpr int EMPTY_GOALS_BEFORE_DONE = 5;
  static constexpr std::chrono::seconds BAN_DURATION{30};
  static constexpr std::size_t TOPIC_QUEUE_DEPTH = 10;
  static constexpr std::chrono::seconds STATE_PUBLISH_PERIOD{1};
  static constexpr std::chrono::seconds EXPLORATION_PERIOD{1};
  static constexpr std::chrono::milliseconds ACTION_SERVER_WAIT{100};
  static constexpr std::chrono::milliseconds WARNING_THROTTLE_PERIOD{5000};
  static constexpr std::chrono::seconds ANNOUNCEMENT_TIMEOUT{5};

  FrontierExplorer explorer_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr exploration_timer_;
  rclcpp::Publisher<go2_msgs::msg::RobotState>::SharedPtr state_publisher_;
  rclcpp::TimerBase::SharedPtr state_publish_timer_;
  rclcpp::Publisher<ExplorationGoal>::SharedPtr goal_announcer_;
  rclcpp::Subscription<ExplorationGoal>::SharedPtr goal_announcements_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::string robot_id_;
  std::string robot_frame_;
  std::string map_frame_;
  uint8_t current_state_{go2_msgs::msg::RobotState::IDLE};
  bool exploration_finished_{false};
  int consecutive_empty_goals_{0};
  bool goal_active_{false};
  bool giving_way_{false};
  robot_utils::Point2D last_goal_position_{0.0, 0.0};
  std::vector<BannedGoal> banned_goals_;
  std::map<std::string, AnnouncedGoal> other_robot_goals_;

  void publishCurrentState();
  void setState(uint8_t state);
  void finishExploration();
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void explorationLoop();
  void purgeExpiredBans();
  void announceGoal();
  void onGoalAnnounced(const ExplorationGoal & announcement);
  bool isRecent(const AnnouncedGoal & goal);
  std::vector<robot_utils::Point2D> otherRobotGoals();
  void giveWayIfGoalTaken();
  bool getRobotPose(geometry_msgs::msg::Pose & robot_pose);
  bool getRobotPosition(robot_utils::Point2D & robot_position);
  void sendGoal(const geometry_msgs::msg::PoseStamped & pose);
  void goalResponseCallback(GoalHandleNavigateToPose::SharedPtr goal_handle);
  void resultCallback(const GoalHandleNavigateToPose::WrappedResult & result);
};

}  // namespace go2_self_exploration
