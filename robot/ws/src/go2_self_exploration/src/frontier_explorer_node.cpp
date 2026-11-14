// Copyright 2026 INF3995-102
#include "go2_self_exploration/frontier_explorer_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace go2_self_exploration
{
FrontierExplorerNode::FrontierExplorerNode(const rclcpp::NodeOptions & options)
: Node("frontier_explorer_node", options),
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
  status_publisher_ = this->create_publisher<go2_msgs::msg::ExplorationStatus>(
    "exploration_status", TOPIC_QUEUE_DEPTH);

  goal_announcer_ = this->create_publisher<ExplorationGoal>(
    "/exploration_goals", TOPIC_QUEUE_DEPTH);
  goal_announcements_ = this->create_subscription<ExplorationGoal>(
    "/exploration_goals", TOPIC_QUEUE_DEPTH,
    std::bind(&FrontierExplorerNode::onGoalAnnounced, this, std::placeholders::_1));

  // go2_nav's cliff_guard holds the robot short of a drop, whatever Nav2
  // asks: the goal past it is set aside at once, rather than after Nav2 has
  // tried and recovered for a minute against the edge.
  drop_announcer_ = this->create_publisher<geometry_msgs::msg::Pose>(
    "/exploration_drops", TOPIC_QUEUE_DEPTH);
  drop_announcements_ = this->create_subscription<geometry_msgs::msg::Pose>(
    "/exploration_drops", TOPIC_QUEUE_DEPTH,
    std::bind(&FrontierExplorerNode::onDropAnnounced, this, std::placeholders::_1));

  cliff_stops_ = this->create_subscription<go2_msgs::msg::SafetyAlert>(
    "cliff_stop", TOPIC_QUEUE_DEPTH,
    std::bind(&FrontierExplorerNode::onCliffStop, this, std::placeholders::_1));

  state_publish_timer_ = this->create_wall_timer(
    STATE_PUBLISH_PERIOD,
    std::bind(&FrontierExplorerNode::publishCurrentState, this));

  start_service_ = this->create_service<go2_msgs::srv::StartExploration>(
    "exploration/start",
    std::bind(&FrontierExplorerNode::startExploration, this,
      std::placeholders::_1, std::placeholders::_2));
  stop_service_ = this->create_service<go2_msgs::srv::StopExploration>(
    "exploration/stop",
    std::bind(&FrontierExplorerNode::stopExploration, this,
      std::placeholders::_1, std::placeholders::_2));

  exploration_timer_ = this->create_wall_timer(
    EXPLORATION_PERIOD,
    std::bind(&FrontierExplorerNode::explorationLoop, this));

  RCLCPP_INFO(this->get_logger(), "Frontier exploration ready.");
}

bool FrontierExplorerNode::explorationFinished() const
{
  return is_exploration_finished();
}

bool FrontierExplorerNode::is_exploration_finished() const
{
  return exploration_finished_;
}

uint8_t FrontierExplorerNode::get_current_status() const
{
  return current_status_;
}

bool FrontierExplorerNode::is_exploration_active() const
{
  return exploration_active_;
}

void FrontierExplorerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  latest_map_ = msg;
}

void FrontierExplorerNode::setStatus(uint8_t status)
{
  current_status_ = status;
  publishCurrentState();
}

void FrontierExplorerNode::publishCurrentState()
{
  go2_msgs::msg::ExplorationStatus msg;
  msg.robot_id = robot_id_;
  msg.status = current_status_;
  status_publisher_->publish(msg);
}

void FrontierExplorerNode::startExploration(
  const std::shared_ptr<go2_msgs::srv::StartExploration::Request> request,
  std::shared_ptr<go2_msgs::srv::StartExploration::Response> response)
{
  if (!request->robot_id.empty() && request->robot_id != robot_id_) {
    response->success = false;
    response->message = "Robot ID does not match";
    return;
  }
  if (exploration_active_) {
    response->success = false;
    response->message = "Exploration is already active";
    return;
  }

  exploration_active_ = true;
  exploration_finished_ = false;
  consecutive_empty_goals_ = 0;
  consecutive_goal_failures_ = 0;
  drops_.clear();
  doubted_drops_.clear();
  visited_goals_.clear();
  setStatus(go2_msgs::msg::ExplorationStatus::RUNNING);
  response->success = true;
  response->message = "Exploration started";
}

void FrontierExplorerNode::stopExploration(
  const std::shared_ptr<go2_msgs::srv::StopExploration::Request> request,
  std::shared_ptr<go2_msgs::srv::StopExploration::Response> response)
{
  if (!request->robot_id.empty() && request->robot_id != robot_id_) {
    response->success = false;
    response->message = "Robot ID does not match";
    return;
  }

  exploration_active_ = false;
  if (active_goal_handle_) {
    nav_client_->async_cancel_goal(active_goal_handle_);
    active_goal_handle_.reset();
  }
  goal_active_ = false;
  exploration_finished_ = false;
  consecutive_goal_failures_ = 0;
  setStatus(go2_msgs::msg::ExplorationStatus::CANCELED);
  response->success = true;
  response->message = "Exploration stopped";
}

void FrontierExplorerNode::finishExploration()
{
  RCLCPP_INFO(this->get_logger(), "Exploration complete, no reachable frontier remains.");
  setStatus(go2_msgs::msg::ExplorationStatus::SUCCEEDED);
  exploration_active_ = false;
  exploration_finished_ = true;
}

void FrontierExplorerNode::handleNoGoal(
  const robot_utils::Point2D & robot_position,
  const std::vector<robot_utils::Point2D> & banned_positions)
{
  if (explorer_.findNextGoal(*latest_map_, robot_position, banned_positions, {}, drops_,
      visited_goals_))
  {
    consecutive_empty_goals_ = 0;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), WARNING_THROTTLE_PERIOD.count(),
      "Every frontier left is near another robot's goal, waiting.");
    return;
  }

  if (doubtUnconfirmedDrops() &&
    explorer_.findNextGoal(*latest_map_, robot_position, banned_positions, {}, drops_,
      visited_goals_))
  {
    consecutive_empty_goals_ = 0;
    RCLCPP_INFO(
      this->get_logger(), "Only frontiers past a drop are left, looking at the drop again.");
    return;
  }

  ++consecutive_empty_goals_;
  RCLCPP_WARN(
    this->get_logger(), "No valid exploration goal found (%d/%d).",
    consecutive_empty_goals_, EMPTY_GOALS_BEFORE_DONE);

  if (consecutive_empty_goals_ >= EMPTY_GOALS_BEFORE_DONE) {
    finishExploration();
  }
}

void FrontierExplorerNode::explorationLoop()
{
  if (!exploration_active_ || exploration_finished_) {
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
    *latest_map_, robot_position, banned_positions, otherRobotGoals(), drops_, visited_goals_);

  if (!goal) {
    handleNoGoal(robot_position, banned_positions);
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
      [&](const BannedGoal & banned_goal) {
        return banned_goal.expires_at <= now;
      }),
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

void FrontierExplorerNode::onDropAnnounced(const geometry_msgs::msg::Pose & drop)
{
  const robot_utils::Point2D edge{drop.position.x, drop.position.y};
  auto apart = [&](const FrontierExplorer::Drop & other) {
      return std::hypot(other.edge.x - edge.x, other.edge.y - edge.y);
    };
  // The robot's own announcement comes back on the topic.
  auto same = [&](const FrontierExplorer::Drop & other) {return apart(other) == 0.0;};
  auto near = [&](const FrontierExplorer::Drop & other) {
      return apart(other) <= SAME_DROP_RADIUS;
    };
  if (std::any_of(drops_.begin(), drops_.end(), same) ||
    std::any_of(doubted_drops_.begin(), doubted_drops_.end(), same))
  {
    return;
  }
  const auto doubted = std::remove_if(doubted_drops_.begin(), doubted_drops_.end(), near);
  const bool confirmed = doubted != doubted_drops_.end();
  doubted_drops_.erase(doubted, doubted_drops_.end());
  if (confirmed || std::none_of(drops_.begin(), drops_.end(), near)) {
    const double yaw = 2.0 * std::atan2(drop.orientation.z, drop.orientation.w);
    drops_.push_back({edge, {std::cos(yaw), std::sin(yaw)}, confirmed});
  }
}

bool FrontierExplorerNode::doubtUnconfirmedDrops()
{
  const auto unconfirmed = std::stable_partition(
    drops_.begin(), drops_.end(), [](const FrontierExplorer::Drop & drop) {
      return drop.confirmed;
    });
  const bool any = unconfirmed != drops_.end();
  doubted_drops_.insert(doubted_drops_.end(), unconfirmed, drops_.end());
  drops_.erase(unconfirmed, drops_.end());
  return any;
}

void FrontierExplorerNode::onCliffStop(const go2_msgs::msg::SafetyAlert & stop)
{
  if (!goal_active_ || giving_way_ || stop.cause != go2_msgs::msg::SafetyAlert::CLIFF ||
    this->get_clock()->now() - last_goal_sent_at_ < CLIFF_GRACE)
  {
    return;
  }
  RCLCPP_WARN(
    this->get_logger(),
    "A drop stands between the robot and its goal (x=%.2f, y=%.2f), banning it for %lds.",
    last_goal_position_.x, last_goal_position_.y, BAN_DURATION.count());
  banned_goals_.push_back({last_goal_position_, this->get_clock()->now() + BAN_DURATION});
  // The ban runs out; the drop does not. Without this the robot went back to
  // the floor below a ledge every 30 s, and the mission never ended.
  robot_utils::Point2D robot;
  if (stop.has_position && getRobotPosition(robot)) {
    const double dx = stop.x - robot.x;
    const double dy = stop.y - robot.y;
    const double length = std::hypot(dx, dy);
    if (length > 1e-3) {
      const double yaw = std::atan2(dy, dx);
      geometry_msgs::msg::Pose drop;
      drop.position.x = stop.x;
      drop.position.y = stop.y;
      drop.orientation.z = std::sin(yaw / 2.0);
      drop.orientation.w = std::cos(yaw / 2.0);
      onDropAnnounced(drop);
      drop_announcer_->publish(drop);
    }
  }
  // Not a failure of Nav2's: the result of the cancel is not counted.
  giving_way_ = true;
  nav_client_->async_cancel_all_goals();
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
  last_goal_sent_at_ = this->get_clock()->now();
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
    ++consecutive_goal_failures_;
    if (consecutive_goal_failures_ >= MAX_CONSECUTIVE_GOAL_FAILURES) {
      exploration_active_ = false;
      exploration_finished_ = true;
      setStatus(go2_msgs::msg::ExplorationStatus::FAILED);
    }
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Nav2 accepted the exploration goal.");
  active_goal_handle_ = goal_handle;
}

void FrontierExplorerNode::resultCallback(
  const GoalHandleNavigateToPose::WrappedResult & result)
{
  goal_active_ = false;
  active_goal_handle_.reset();

  if (giving_way_) {
    giving_way_ = false;
    return;
  }

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(this->get_logger(), "Exploration goal reached.");
      consecutive_goal_failures_ = 0;
      // A frontier still there once its goal is reached cannot be seen from
      // there, however often the robot returns: with a ban that ran out, two
      // robots circled such frontiers on a finished map. Nav2 can even report
      // success without moving, when the planner's tolerance ends the path
      // short of a blocked goal.
      visited_goals_.push_back(last_goal_position_);
      break;

    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_WARN(
        this->get_logger(),
        "Exploration goal failed (x=%.2f, y=%.2f), banning for %lds.",
        last_goal_position_.x, last_goal_position_.y, BAN_DURATION.count());
      banned_goals_.push_back(
        {last_goal_position_, this->get_clock()->now() + BAN_DURATION});
      ++consecutive_goal_failures_;
      if (consecutive_goal_failures_ >= MAX_CONSECUTIVE_GOAL_FAILURES) {
        exploration_active_ = false;
        exploration_finished_ = true;
        setStatus(go2_msgs::msg::ExplorationStatus::FAILED);
      }
      break;

    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO(this->get_logger(), "Exploration goal canceled.");
      break;

    default:
      RCLCPP_WARN(this->get_logger(), "Unknown Nav2 result.");
      break;
  }
}

}  // namespace go2_self_exploration
