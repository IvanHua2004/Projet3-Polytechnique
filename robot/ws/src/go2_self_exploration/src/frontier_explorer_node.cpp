// Copyright 2026 INF3995-102
#include "go2_self_exploration/frontier_explorer_node.hpp"

#include <algorithm>
#include <chrono>

namespace go2_self_exploration
{
FrontierExplorerNode::FrontierExplorerNode()
: Node("frontier_explorer_node"),
  tf_buffer_(this->get_clock()),
  tf_listener_(tf_buffer_)
{
  robot_id_ = this->declare_parameter<std::string>("robot_id", "go2_1");
  std::string frame_prefix = get_namespace();
  frame_prefix.erase(0, frame_prefix.find_first_not_of('/'));
  if (!frame_prefix.empty()) {
    frame_prefix += "/";
  }
  robot_frame_ = frame_prefix + "base_footprint";
  map_frame_ = "map";

  map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", rclcpp::QoS(1).transient_local(),
    std::bind(&FrontierExplorerNode::mapCallback, this, std::placeholders::_1));

  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
  state_publisher_ = this->create_publisher<go2_msgs::msg::RobotState>(
    "algorithm_state", TOPIC_QUEUE_DEPTH);

  goal_announcer_ = this->create_publisher<ExplorationGoal>(
    "/exploration_goals", TOPIC_QUEUE_DEPTH);
  goal_announcements_ = this->create_subscription<ExplorationGoal>(
    "/exploration_goals", TOPIC_QUEUE_DEPTH,
    std::bind(&FrontierExplorerNode::onGoalAnnounced, this, std::placeholders::_1));

  state_publish_timer_ = this->create_wall_timer(
    STATE_PUBLISH_PERIOD,
    std::bind(&FrontierExplorerNode::publishCurrentState, this));

  exploration_timer_ = this->create_wall_timer(
    EXPLORATION_PERIOD,
    std::bind(&FrontierExplorerNode::explorationLoop, this));

  setState(go2_msgs::msg::RobotState::EXPLORING);
  RCLCPP_INFO(this->get_logger(), "Frontier exploration started.");
}

bool FrontierExplorerNode::explorationFinished() const
{
  return exploration_finished_;
}

void FrontierExplorerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  latest_map_ = msg;
}

void FrontierExplorerNode::setState(uint8_t state)
{
  current_state_ = state;
  publishCurrentState();
}

void FrontierExplorerNode::publishCurrentState()
{
  go2_msgs::msg::RobotState msg;
  msg.robot_id = robot_id_;
  msg.state = current_state_;
  getRobotPose(msg.pose);
  state_publisher_->publish(msg);
}

void FrontierExplorerNode::finishExploration()
{
  RCLCPP_INFO(this->get_logger(), "Exploration complete, no reachable frontier remains.");
  setState(go2_msgs::msg::RobotState::IDLE);
  exploration_finished_ = true;
}

void FrontierExplorerNode::explorationLoop()
{
  if (exploration_finished_) {
    return;
  }

  if (!latest_map_) {
    RCLCPP_DEBUG(this->get_logger(), "Waiting for map...");
    return;
  }

  if (goal_active_) {
    announceGoal();
    giveWayIfGoalTaken();
    return;
  }

  if (!nav_client_->wait_for_action_server(ACTION_SERVER_WAIT)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), WARNING_THROTTLE_PERIOD.count(),
      "Waiting for Nav2 action server...");
    return;
  }

  robot_utils::Point2D robot_position;
  if (!getRobotPosition(robot_position)) {
    return;
  }

  purgeExpiredBans();

  std::vector<robot_utils::Point2D> banned_positions;
  banned_positions.reserve(banned_goals_.size());
  for (const auto & banned_goal : banned_goals_) {
    banned_positions.push_back(banned_goal.position);
  }

  const auto goal = explorer_.findNextGoal(
    *latest_map_, robot_position, banned_positions, otherRobotGoals());

  if (!goal) {
    ++consecutive_empty_goals_;
    RCLCPP_WARN(
      this->get_logger(), "No valid exploration goal found (%d/%d).",
      consecutive_empty_goals_, EMPTY_GOALS_BEFORE_DONE);

    if (consecutive_empty_goals_ >= EMPTY_GOALS_BEFORE_DONE) {
      finishExploration();
    }
    return;
  }

  consecutive_empty_goals_ = 0;
  sendGoal(*goal);
}

void FrontierExplorerNode::purgeExpiredBans()
{
  const auto now = this->get_clock()->now();
  banned_goals_.erase(
    std::remove_if(
      banned_goals_.begin(), banned_goals_.end(),
      [&](const BannedGoal & banned_goal) {return banned_goal.expires_at <= now;}),
    banned_goals_.end());
}

void FrontierExplorerNode::announceGoal()
{
  ExplorationGoal announcement;
  announcement.robot_id = robot_id_;
  announcement.position.x = last_goal_position_.x;
  announcement.position.y = last_goal_position_.y;
  goal_announcer_->publish(announcement);
}

void FrontierExplorerNode::onGoalAnnounced(const ExplorationGoal & announcement)
{
  if (announcement.robot_id == robot_id_) {
    return;
  }
  other_robot_goals_[announcement.robot_id] = {
    {announcement.position.x, announcement.position.y}, this->get_clock()->now()};
}

bool FrontierExplorerNode::isRecent(const AnnouncedGoal & goal)
{
  return this->get_clock()->now() - goal.received_at < ANNOUNCEMENT_TIMEOUT;
}

std::vector<robot_utils::Point2D> FrontierExplorerNode::otherRobotGoals()
{
  std::vector<robot_utils::Point2D> positions;
  for (const auto & [robot_id, goal] : other_robot_goals_) {
    if (isRecent(goal)) {
      positions.push_back(goal.position);
    }
  }
  return positions;
}

void FrontierExplorerNode::giveWayIfGoalTaken()
{
  if (giving_way_) {
    return;
  }
  for (const auto & [robot_id, goal] : other_robot_goals_) {
    const bool has_priority = robot_id < robot_id_;
    if (has_priority && isRecent(goal) &&
      FrontierExplorer::isNearAny(
        last_goal_position_, {goal.position}, FrontierExplorer::OTHER_ROBOT_GOAL_RADIUS))
    {
      RCLCPP_INFO(
        this->get_logger(), "%s is already going near (x=%.2f, y=%.2f), choosing another goal.",
        robot_id.c_str(), last_goal_position_.x, last_goal_position_.y);
      giving_way_ = true;
      nav_client_->async_cancel_all_goals();
      return;
    }
  }
}

bool FrontierExplorerNode::getRobotPose(geometry_msgs::msg::Pose & robot_pose)
{
  try {
    const auto transform =
      tf_buffer_.lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
    robot_pose.position.x = transform.transform.translation.x;
    robot_pose.position.y = transform.transform.translation.y;
    robot_pose.position.z = transform.transform.translation.z;
    robot_pose.orientation = transform.transform.rotation;
    return true;
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), WARNING_THROTTLE_PERIOD.count(),
      "Could not get robot transform: %s", exception.what());
    return false;
  }
}

bool FrontierExplorerNode::getRobotPosition(robot_utils::Point2D & robot_position)
{
  geometry_msgs::msg::Pose robot_pose;
  if (!getRobotPose(robot_pose)) {
    return false;
  }

  robot_position.x = robot_pose.position.x;
  robot_position.y = robot_pose.position.y;
  return true;
}

void FrontierExplorerNode::sendGoal(const geometry_msgs::msg::PoseStamped & pose)
{
  NavigateToPose::Goal goal_msg;
  goal_msg.pose = pose;

  goal_active_ = true;
  giving_way_ = false;
  last_goal_position_ = {pose.pose.position.x, pose.pose.position.y};
  announceGoal();

  RCLCPP_INFO(
    this->get_logger(), "Sending exploration goal: x=%.2f, y=%.2f",
    pose.pose.position.x, pose.pose.position.y);

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback = std::bind(
    &FrontierExplorerNode::goalResponseCallback, this, std::placeholders::_1);
  options.result_callback = std::bind(
    &FrontierExplorerNode::resultCallback, this, std::placeholders::_1);

  nav_client_->async_send_goal(goal_msg, options);
}

void FrontierExplorerNode::goalResponseCallback(
  GoalHandleNavigateToPose::SharedPtr goal_handle)
{
  if (!goal_handle) {
    RCLCPP_WARN(this->get_logger(), "Nav2 rejected the exploration goal.");
    goal_active_ = false;
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Nav2 accepted the exploration goal.");
}

void FrontierExplorerNode::resultCallback(
  const GoalHandleNavigateToPose::WrappedResult & result)
{
  goal_active_ = false;

  if (giving_way_) {
    giving_way_ = false;
    return;
  }

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(this->get_logger(), "Exploration goal reached.");
      break;

    case rclcpp_action::ResultCode::ABORTED:
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_WARN(
        this->get_logger(),
        "Exploration goal failed (x=%.2f, y=%.2f), banning for %lds.",
        last_goal_position_.x, last_goal_position_.y, BAN_DURATION.count());
      banned_goals_.push_back(
        {last_goal_position_, this->get_clock()->now() + BAN_DURATION});
      break;

    default:
      RCLCPP_WARN(this->get_logger(), "Unknown Nav2 result.");
      break;
  }
}

}  // namespace go2_self_exploration

int main(int argc, char ** argv)
{
  constexpr auto SPIN_PERIOD = std::chrono::milliseconds(100);
  constexpr auto LAST_STATE_FLUSH_DELAY = std::chrono::milliseconds(200);

  rclcpp::init(argc, argv);
  auto node = std::make_shared<go2_self_exploration::FrontierExplorerNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  while (rclcpp::ok() && !node->explorationFinished()) {
    executor.spin_once(SPIN_PERIOD);
  }

  rclcpp::sleep_for(LAST_STATE_FLUSH_DELAY);
  rclcpp::shutdown();
  return 0;
}
