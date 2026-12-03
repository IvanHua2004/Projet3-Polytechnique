// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/polygon_stamped.hpp>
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
#include "go2_nav/geofence.hpp"
#include "go2_nav/map_reach.hpp"
#include "go2_nav/robot_frames.hpp"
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
  // Checks in a row, one a second, that find the map explored before the fleet stops: a map
  // merged from a robot whose SLAM just jumped can look explored for a moment.
  static constexpr int EXPLORED_CHECKS_BEFORE_DONE = 5;
  // Two drops closer than this are the same one (m).
  static constexpr double SAME_DROP_RADIUS = 1.0;
  static constexpr int MAX_CONSECUTIVE_GOAL_FAILURES = 10;
  static constexpr std::chrono::seconds BAN_DURATION{30};
  static constexpr std::size_t TOPIC_QUEUE_DEPTH = 10;
  static constexpr std::chrono::seconds STATE_PUBLISH_PERIOD{1};
  static constexpr std::chrono::seconds EXPLORATION_PERIOD{1};
  static constexpr std::chrono::milliseconds ACTION_SERVER_WAIT{100};
  static constexpr std::chrono::milliseconds WARNING_THROTTLE_PERIOD{5000};
  static constexpr std::chrono::seconds ANNOUNCEMENT_TIMEOUT{5};
  // A cliff stop this soon after a new goal belongs to the previous goal: the
  // robot is still turning.
  static constexpr std::chrono::seconds CLIFF_GRACE{2};
  // A goal whose path has not shortened by PROGRESS_DISTANCE for this long is given up: Nav2
  // retried one it could not reach for 17 minutes, the robot wriggling enough for its own check.
  static constexpr std::chrono::seconds NO_PROGRESS_TIMEOUT{90};
  static constexpr double PROGRESS_DISTANCE = 0.5;
  // A path this much longer is a new route (a corridor found blocked): its clock starts again,
  // at most MAX_ROUTE_CHANGES times per goal, or wriggling between two routes would never end.
  static constexpr double ROUTE_CHANGE_DISTANCE = 3.0;
  static constexpr int MAX_ROUTE_CHANGES = 3;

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
  // The first robot to find the merged map explored stops the others, which would otherwise
  // each decide on their own, seconds or a goal's walk apart.
  rclcpp::Publisher<go2_msgs::msg::ExplorationStatus>::SharedPtr completion_announcer_;
  rclcpp::Subscription<go2_msgs::msg::ExplorationStatus>::SharedPtr completion_announcements_;
  // Drops shared between robots: position is the edge, yaw points over it.
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr drop_announcer_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr drop_announcements_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr zone_subscription_;
  std::optional<go2_nav::Geofence> zone_;
  // This robot's own SLAM map, the only one its Nav2 plans on; latest_map_ is the merged one.
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr own_map_subscription_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr own_map_;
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
  int consecutive_explored_maps_{0};
  int consecutive_goal_failures_{0};
  bool goal_active_{false};
  bool giving_way_{false};
  // The goal under way only takes the robot into the safety zone.
  bool goal_is_entry_{false};
  // The goal under way is being cancelled for lack of progress: a failure, not giving way.
  bool abandoning_{false};
  double best_distance_remaining_{std::numeric_limits<double>::infinity()};
  rclcpp::Time last_progress_at_{0, 0, RCL_ROS_TIME};
  int route_changes_{0};
  // Only the latest goal's feedback and result count.
  uint64_t goal_sequence_{0};
  int entry_attempts_{0};
  // Nearest the robot has come to the zone's entry: getting closer resets entry_attempts_.
  double entry_distance_{std::numeric_limits<double>::infinity()};
  std::optional<go2_nav::ZonePoint> last_entry_;
  robot_utils::Point2D last_goal_position_{0.0, 0.0};
  rclcpp::Time last_goal_sent_at_{0, 0, RCL_ROS_TIME};
  std::vector<BannedGoal> banned_goals_;
  // Goals reached in this exploration.
  std::vector<robot_utils::Point2D> visited_goals_;
  // Drops known this mission: nothing past them is a goal.
  std::vector<FrontierExplorer::Drop> drops_;
  std::map<std::string, AnnouncedGoal> other_robot_goals_;

  void publishCurrentState();
  void setStatus(uint8_t status);
  void finishExploration();
  // Cancels the goal under way, whose result is then ignored.
  void dropGoal();
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void explorationLoop();
  // other_goals_skipped: whether other robots' goals were in the search that found nothing.
  void handleNoGoal(
    const robot_utils::Point2D & robot_position,
    const std::vector<robot_utils::Point2D> & banned_positions, bool other_goals_skipped = true);
  // The goals still banned, the expired ones purged.
  std::vector<robot_utils::Point2D> bannedPositions();
  // While a goal is under way, the same search as handleNoGoal's: once it finds nothing
  // EMPTY_GOALS_BEFORE_DONE times in a row, the map is fully explored and the robot stops
  // rather than walk on to a frontier another robot has already seen (R.F.4).
  void stopIfFullyExplored();
  // Whether the merged map has been found explored EXPLORED_CHECKS_BEFORE_DONE times in a row,
  // and the whole fleet told to stop.
  bool stopIfMapExplored();
  void onCompletionAnnounced(const go2_msgs::msg::ExplorationStatus & completion);
  void announceGoal();
  void onGoalAnnounced(const ExplorationGoal & announcement);
  bool isRecent(const AnnouncedGoal & goal);
  std::vector<robot_utils::Point2D> otherRobotGoals();
  void giveWayIfGoalTaken();
  void onCliffStop(const go2_msgs::msg::SafetyAlert & stop);
  void onDropAnnounced(const geometry_msgs::msg::Pose & drop);
  void onZone(const geometry_msgs::msg::PolygonStamped & zone);
  bool sendZoneEntryGoal(const robot_utils::Point2D & robot_position);
  bool getRobotPose(geometry_msgs::msg::Pose & robot_pose);
  bool getRobotPosition(robot_utils::Point2D & robot_position);
  void sendGoal(const geometry_msgs::msg::PoseStamped & pose, bool entry = false);
  // sequence: the goal's, so that one accepted after it was dropped is cancelled at once.
  void goalResponseCallback(GoalHandleNavigateToPose::SharedPtr goal_handle, uint64_t sequence);
  void feedbackCallback(
    GoalHandleNavigateToPose::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback);
  // Whether the goal under way, distance_remaining from the robot along its path, is stuck.
  bool noProgress(double distance_remaining, const rclcpp::Time & now);
  void resultCallback(const GoalHandleNavigateToPose::WrappedResult & result);
};

}  // namespace go2_self_exploration
