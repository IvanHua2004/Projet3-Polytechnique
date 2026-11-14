// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <go2_msgs/srv/start_exploration.hpp>
#include <go2_msgs/srv/stop_exploration.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "go2_msgs/msg/exploration_status.hpp"
#include "go2_self_exploration/frontier_explorer.hpp"
#include "go2_msgs/msg/exploration_goal.hpp"
#include "go2_msgs/msg/safety_alert.hpp"

class FrontierExplorerNodeTest;

namespace go2_self_exploration
{
class FrontierExplorerNode : public rclcpp::Node
{
public:
  friend class ::FrontierExplorerNodeTest;

  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using ExplorationGoal = go2_msgs::msg::ExplorationGoal;

  explicit FrontierExplorerNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  bool explorationFinished() const;
  bool is_exploration_finished() const;
  uint8_t get_current_status() const;
  bool is_exploration_active() const;

  void startExploration(
    const std::shared_ptr<go2_msgs::srv::StartExploration::Request> request,
    std::shared_ptr<go2_msgs::srv::StartExploration::Response> response);
  void stopExploration(
    const std::shared_ptr<go2_msgs::srv::StopExploration::Request> request,
    std::shared_ptr<go2_msgs::srv::StopExploration::Response> response);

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

  static constexpr int EMPTY_GOALS_BEFORE_DONE = 10;
  // Two stops this close are at the same drop, in meters.
  static constexpr double SAME_DROP_RADIUS = 1.0;
  static constexpr int MAX_CONSECUTIVE_GOAL_FAILURES = 10;
  static constexpr std::chrono::seconds BAN_DURATION{30};
  static constexpr std::size_t TOPIC_QUEUE_DEPTH = 10;
  static constexpr std::chrono::seconds STATE_PUBLISH_PERIOD{1};
  static constexpr std::chrono::seconds EXPLORATION_PERIOD{1};
  static constexpr std::chrono::milliseconds ACTION_SERVER_WAIT{100};
  static constexpr std::chrono::milliseconds WARNING_THROTTLE_PERIOD{5000};
  static constexpr std::chrono::seconds ANNOUNCEMENT_TIMEOUT{5};
  // A goal this young is still being turned towards: a drop reported now was
  // on the way to the goal before it.
  static constexpr std::chrono::seconds CLIFF_GRACE{2};

  FrontierExplorer explorer_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr exploration_timer_;
  rclcpp::Publisher<go2_msgs::msg::ExplorationStatus>::SharedPtr status_publisher_;
  rclcpp::TimerBase::SharedPtr state_publish_timer_;
  rclcpp::Publisher<ExplorationGoal>::SharedPtr goal_announcer_;
  rclcpp::Subscription<ExplorationGoal>::SharedPtr goal_announcements_;
  rclcpp::Subscription<go2_msgs::msg::SafetyAlert>::SharedPtr cliff_stops_;
  // Drops are told to every robot: the floor below a ledge is on the shared
  // map for all of them. Position is the edge, orientation points over it.
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr drop_announcer_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr drop_announcements_;
  rclcpp::Service<go2_msgs::srv::StartExploration>::SharedPtr start_service_;
  rclcpp::Service<go2_msgs::srv::StopExploration>::SharedPtr stop_service_;
  GoalHandleNavigateToPose::SharedPtr active_goal_handle_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::string robot_id_;
  std::string robot_frame_;
  std::string map_frame_;
  uint8_t current_status_{go2_msgs::msg::ExplorationStatus::IDLE};
  bool exploration_finished_{false};
  bool exploration_active_{false};
  int consecutive_empty_goals_{0};
  int consecutive_goal_failures_{0};
  bool goal_active_{false};
  bool giving_way_{false};
  robot_utils::Point2D last_goal_position_{0.0, 0.0};
  rclcpp::Time last_goal_sent_at_{0, 0, RCL_ROS_TIME};
  std::vector<BannedGoal> banned_goals_;
  // Goals reached in this exploration.
  std::vector<robot_utils::Point2D> visited_goals_;
  // Drops the robot was stopped at this mission: what lies past them is never a goal.
  std::vector<FrontierExplorer::Drop> drops_;
  // Drops set aside for a second look: a false one would hide the frontiers
  // behind it for the whole mission. Stopped there again, the drop is
  // confirmed and stays; walked through, it is never heard of again.
  std::vector<FrontierExplorer::Drop> doubted_drops_;
  std::map<std::string, AnnouncedGoal> other_robot_goals_;

  void publishCurrentState();
  void setStatus(uint8_t status);
  void finishExploration();
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void explorationLoop();
  void handleNoGoal(
    const robot_utils::Point2D & robot_position,
    const std::vector<robot_utils::Point2D> & banned_positions);
  void purgeExpiredBans();
  void announceGoal();
  void onGoalAnnounced(const ExplorationGoal & announcement);
  bool isRecent(const AnnouncedGoal & goal);
  std::vector<robot_utils::Point2D> otherRobotGoals();
  void giveWayIfGoalTaken();
  void onCliffStop(const go2_msgs::msg::SafetyAlert & stop);
  void onDropAnnounced(const geometry_msgs::msg::Pose & drop);
  // Moves the unconfirmed drops to doubted_drops_; whether there were any.
  bool doubtUnconfirmedDrops();
  bool getRobotPose(geometry_msgs::msg::Pose & robot_pose);
  bool getRobotPosition(robot_utils::Point2D & robot_position);
  void sendGoal(const geometry_msgs::msg::PoseStamped & pose);
  void goalResponseCallback(GoalHandleNavigateToPose::SharedPtr goal_handle);
  void resultCallback(const GoalHandleNavigateToPose::WrappedResult & result);
};

}  // namespace go2_self_exploration
