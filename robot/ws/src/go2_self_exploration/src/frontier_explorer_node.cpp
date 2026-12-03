// Copyright 2026 INF3995-102
#include "go2_self_exploration/frontier_explorer_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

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
  own_map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "map", rclcpp::QoS(1).reliable().transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {own_map_ = map;});

  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
  status_publisher_ = this->create_publisher<go2_msgs::msg::ExplorationStatus>(
    "exploration_status", TOPIC_QUEUE_DEPTH);

  goal_announcer_ = this->create_publisher<ExplorationGoal>(
    "/exploration_goals", TOPIC_QUEUE_DEPTH);
  goal_announcements_ = this->create_subscription<ExplorationGoal>(
    "/exploration_goals", TOPIC_QUEUE_DEPTH,
    std::bind(&FrontierExplorerNode::onGoalAnnounced, this, std::placeholders::_1));

  // cliff_guard holds the robot at a drop whatever Nav2 asks: drop the goal at
  // once instead of letting Nav2 retry against the edge.
  drop_announcer_ = this->create_publisher<geometry_msgs::msg::Pose>(
    "/exploration_drops", TOPIC_QUEUE_DEPTH);
  drop_announcements_ = this->create_subscription<geometry_msgs::msg::Pose>(
    "/exploration_drops", TOPIC_QUEUE_DEPTH,
    std::bind(&FrontierExplorerNode::onDropAnnounced, this, std::placeholders::_1));

  zone_subscription_ = this->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "geofence", rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&FrontierExplorerNode::onZone, this, std::placeholders::_1));

  cliff_stops_ = this->create_subscription<go2_msgs::msg::SafetyAlert>(
    "cliff_stop", TOPIC_QUEUE_DEPTH,
    std::bind(&FrontierExplorerNode::onCliffStop, this, std::placeholders::_1));

  completion_announcer_ = this->create_publisher<go2_msgs::msg::ExplorationStatus>(
    "/exploration_complete", TOPIC_QUEUE_DEPTH);
  completion_announcements_ = this->create_subscription<go2_msgs::msg::ExplorationStatus>(
    "/exploration_complete", TOPIC_QUEUE_DEPTH,
    std::bind(&FrontierExplorerNode::onCompletionAnnounced, this, std::placeholders::_1));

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
  consecutive_explored_maps_ = 0;
  consecutive_goal_failures_ = 0;
  entry_attempts_ = 0;
  entry_distance_ = std::numeric_limits<double>::infinity();
  last_entry_.reset();
  drops_.clear();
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
  dropGoal();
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

void FrontierExplorerNode::dropGoal()
{
  if (active_goal_handle_) {
    nav_client_->async_cancel_goal(active_goal_handle_);
    active_goal_handle_.reset();
  } else if (goal_active_) {
    // Nav2 has not answered yet: the goal has no handle to cancel it by.
    nav_client_->async_cancel_all_goals();
  }
  ++goal_sequence_;
  goal_active_ = false;
  giving_way_ = false;
  abandoning_ = false;
}

void FrontierExplorerNode::handleNoGoal(
  const robot_utils::Point2D & robot_position,
  const std::vector<robot_utils::Point2D> & banned_positions, bool other_goals_skipped)
{
  // Without other robots' goals, the search again would find nothing again.
  if (other_goals_skipped &&
    explorer_.findNextGoal(
      *latest_map_, robot_position, banned_positions, {}, drops_, visited_goals_, zone_))
  {
    consecutive_empty_goals_ = 0;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), WARNING_THROTTLE_PERIOD.count(),
      "Every frontier left is near another robot's goal, waiting.");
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

  if (stopIfMapExplored()) {
    return;
  }

  if (goal_active_) {
    announceGoal();
    giveWayIfGoalTaken();
    stopIfFullyExplored();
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

  if (sendZoneEntryGoal(robot_position)) {
    return;
  }

  const auto banned_positions = bannedPositions();
  const auto other_goals = otherRobotGoals();
  const auto goal = explorer_.findNextGoal(
    *latest_map_, robot_position, banned_positions, other_goals, drops_, visited_goals_, zone_);

  if (!goal) {
    handleNoGoal(robot_position, banned_positions, !other_goals.empty());
    return;
  }

  consecutive_empty_goals_ = 0;
  sendGoal(*goal);
}

void FrontierExplorerNode::onZone(const geometry_msgs::msg::PolygonStamped & zone)
{
  if (!zone.header.frame_id.empty() && zone.header.frame_id != map_frame_) {
    RCLCPP_WARN(
      this->get_logger(), "Ignoring a safety zone in frame %s, not %s.",
      zone.header.frame_id.c_str(), map_frame_.c_str());
    return;
  }
  std::vector<go2_nav::ZonePoint> vertices;
  for (const auto & point : zone.polygon.points) {
    vertices.push_back({point.x, point.y});
  }
  std::string why;
  zone_ = vertices.empty() ? std::nullopt : go2_nav::Geofence::from(vertices, &why);
  if (!vertices.empty() && !zone_) {
    RCLCPP_WARN(this->get_logger(), "Ignoring the safety zone: %s", why.c_str());
  }
  if (zone_ && goal_active_ && !giving_way_ &&
    !zone_->contains(
      {last_goal_position_.x, last_goal_position_.y}, FrontierExplorer::ROBOT_RADIUS))
  {
    RCLCPP_INFO(
      this->get_logger(), "Goal (x=%.2f, y=%.2f) is outside the new safety zone, choosing another.",
      last_goal_position_.x, last_goal_position_.y);
    giving_way_ = true;
    nav_client_->async_cancel_all_goals();
  }
}

bool FrontierExplorerNode::sendZoneEntryGoal(const robot_utils::Point2D & robot_position)
{
  const go2_nav::ZonePoint robot{robot_position.x, robot_position.y};
  if (!zone_ || zone_->contains(robot, FrontierExplorer::ROBOT_RADIUS)) {
    entry_attempts_ = 0;
    entry_distance_ = std::numeric_limits<double>::infinity();
    last_entry_.reset();
    return false;
  }
  // Clear of where the other robots walk in, or the second one cannot get there.
  const std::string name = go2_nav::robot_name(robot_frame_);
  std::vector<go2_nav::NamedPoint> robots = go2_nav::other_robots(
    tf_buffer_, map_frame_, name, "base_footprint", this->get_clock()->now());
  robots.push_back({name, robot});
  const auto entry =
    go2_nav::shared_entry_point(*zone_, robots, name, FrontierExplorer::ROBOT_RADIUS);
  if (!entry) {
    return false;
  }
  // The entry moves when the other robot does: progress is measured toward where it is now.
  if (!last_entry_ ||
    std::hypot(entry->x - last_entry_->x, entry->y - last_entry_->y) > PROGRESS_DISTANCE)
  {
    entry_distance_ = std::numeric_limits<double>::infinity();
  }
  last_entry_ = entry;
  // However the last one ended (Nav2 may succeed short of a blocked entry), the robot is still out;
  // but one that got it closer, such as a step to the edge of its map, was no failure.
  const double distance = std::hypot(entry->x - robot.x, entry->y - robot.y);
  if (distance < entry_distance_ - PROGRESS_DISTANCE) {
    entry_distance_ = distance;
    entry_attempts_ = 0;
  }
  if (++entry_attempts_ > MAX_CONSECUTIVE_GOAL_FAILURES) {
    RCLCPP_ERROR(this->get_logger(), "Could not enter the safety zone, giving up.");
    exploration_active_ = false;
    exploration_finished_ = true;
    setStatus(go2_msgs::msg::ExplorationStatus::FAILED);
    return true;
  }
  RCLCPP_INFO(
    this->get_logger(), "Outside the safety zone (x=%.2f, y=%.2f), entering it first.",
    robot.x, robot.y);
  const go2_nav::ZonePoint step = go2_nav::step_on_own_map(
    tf_buffer_, map_frame_, own_map_.get(), *entry,
    FrontierExplorer::ROBOT_RADIUS + go2_nav::STEP_CLEARANCE_MARGIN);
  if (step.x != entry->x || step.y != entry->y) {
    RCLCPP_INFO(
      this->get_logger(), "The way in is off this robot's map: walking to (%.2f, %.2f) first.",
      step.x, step.y);
  }
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = map_frame_;
  goal.header.stamp = this->get_clock()->now();
  goal.pose.position.x = step.x;
  goal.pose.position.y = step.y;
  const double yaw = std::atan2(step.y - robot.y, step.x - robot.x);
  goal.pose.orientation.z = std::sin(yaw / 2.0);
  goal.pose.orientation.w = std::cos(yaw / 2.0);
  sendGoal(goal, true);
  return true;
}

std::vector<robot_utils::Point2D> FrontierExplorerNode::bannedPositions()
{
  const auto now = this->get_clock()->now();
  banned_goals_.erase(
    std::remove_if(
      banned_goals_.begin(), banned_goals_.end(),
      [&](const BannedGoal & banned_goal) {
        return banned_goal.expires_at <= now;
      }),
    banned_goals_.end());
  std::vector<robot_utils::Point2D> positions;
  positions.reserve(banned_goals_.size());
  for (const auto & banned_goal : banned_goals_) {
    positions.push_back(banned_goal.position);
  }
  return positions;
}

void FrontierExplorerNode::stopIfFullyExplored()
{
  // An entry goal claims no frontier, and a goal being cancelled is already on its way out.
  if (goal_is_entry_ || giving_way_ || abandoning_) {
    return;
  }
  robot_utils::Point2D robot_position;
  if (!getRobotPosition(robot_position)) {
    return;
  }
  // Other robots' goals left out, as in handleNoGoal: a frontier one of them is heading to is
  // not explored yet, and this robot's own goal is among those found.
  if (explorer_.findNextGoal(
      *latest_map_, robot_position, bannedPositions(), {}, drops_, visited_goals_, zone_))
  {
    consecutive_empty_goals_ = 0;
    return;
  }
  ++consecutive_empty_goals_;
  if (consecutive_empty_goals_ < EMPTY_GOALS_BEFORE_DONE) {
    return;
  }
  RCLCPP_INFO(
    this->get_logger(), "The map is fully explored, leaving the goal (x=%.2f, y=%.2f).",
    last_goal_position_.x, last_goal_position_.y);
  dropGoal();
  finishExploration();
}

bool FrontierExplorerNode::stopIfMapExplored()
{
  const auto coverage = explorer_.coverage(*latest_map_, zone_, visited_goals_);
  if (!coverage.complete()) {
    consecutive_explored_maps_ = 0;
    return false;
  }
  if (++consecutive_explored_maps_ < EXPLORED_CHECKS_BEFORE_DONE) {
    return false;
  }
  RCLCPP_INFO(
    this->get_logger(),
    "The map is explored (%.1f%% of it known): only the inside of walls and obstacles and their "
    "small shadows are left. Stopping the fleet.", 100.0 * coverage.ratio());
  dropGoal();
  finishExploration();
  go2_msgs::msg::ExplorationStatus completion;
  completion.robot_id = robot_id_;
  completion.status = go2_msgs::msg::ExplorationStatus::SUCCEEDED;
  completion_announcer_->publish(completion);
  return true;
}

void FrontierExplorerNode::onCompletionAnnounced(
  const go2_msgs::msg::ExplorationStatus & completion)
{
  if (completion.robot_id == robot_id_ || !exploration_active_ || exploration_finished_) {
    return;
  }
  RCLCPP_INFO(
    this->get_logger(), "%s found the map explored, stopping too.", completion.robot_id.c_str());
  dropGoal();
  finishExploration();
}

void FrontierExplorerNode::announceGoal()
{
  if (goal_is_entry_) {
    return;  // it claims no frontier
  }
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
  if (giving_way_ || goal_is_entry_) {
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
  // A drop seen once is kept for the whole mission, without duplicates (our own
  // announcement comes back too).
  const robot_utils::Point2D edge{drop.position.x, drop.position.y};
  const bool known = std::any_of(
    drops_.begin(), drops_.end(), [&](const FrontierExplorer::Drop & other) {
      return std::hypot(other.edge.x - edge.x, other.edge.y - edge.y) <= SAME_DROP_RADIUS;
    });
  if (!known) {
    const double yaw = 2.0 * std::atan2(drop.orientation.z, drop.orientation.w);
    drops_.push_back({edge, {std::cos(yaw), std::sin(yaw)}});
  }
  // Another robot found the drop while this one heads past it: cancel now
  // rather than walk up to the edge.
  if (goal_active_ && !giving_way_ && FrontierExplorer::isPastDrop(last_goal_position_, drops_)) {
    RCLCPP_WARN(
      this->get_logger(), "The goal (x=%.2f, y=%.2f) is past a drop just reported, leaving it.",
      last_goal_position_.x, last_goal_position_.y);
    giving_way_ = true;
    nav_client_->async_cancel_all_goals();
  }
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
  // The ban expires, the drop does not: remember the drop too, or the robot
  // returns to it every BAN_DURATION.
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
  // Not a Nav2 failure: the cancelled result is not counted.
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

void FrontierExplorerNode::sendGoal(const geometry_msgs::msg::PoseStamped & pose, bool entry)
{
  goal_is_entry_ = entry;
  NavigateToPose::Goal goal_msg;
  goal_msg.pose = pose;

  goal_active_ = true;
  giving_way_ = false;
  abandoning_ = false;
  last_goal_position_ = {pose.pose.position.x, pose.pose.position.y};
  last_goal_sent_at_ = this->get_clock()->now();
  best_distance_remaining_ = std::numeric_limits<double>::infinity();
  last_progress_at_ = last_goal_sent_at_;
  route_changes_ = 0;
  const uint64_t sequence = ++goal_sequence_;
  announceGoal();

  RCLCPP_INFO(
    this->get_logger(), "Sending exploration goal: x=%.2f, y=%.2f",
    pose.pose.position.x, pose.pose.position.y);

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback =
    [this, sequence](GoalHandleNavigateToPose::SharedPtr handle) {
      goalResponseCallback(handle, sequence);
    };
  options.feedback_callback =
    [this, sequence](
    GoalHandleNavigateToPose::SharedPtr handle,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      if (sequence == goal_sequence_) {
        feedbackCallback(handle, feedback);
      }
    };
  options.result_callback =
    [this, sequence](const GoalHandleNavigateToPose::WrappedResult & result) {
      if (sequence == goal_sequence_) {
        resultCallback(result);
      }
    };

  nav_client_->async_send_goal(goal_msg, options);
}

void FrontierExplorerNode::feedbackCallback(
  GoalHandleNavigateToPose::SharedPtr,
  const std::shared_ptr<const NavigateToPose::Feedback> feedback)
{
  // Zero until Nav2 has a path.
  if (!goal_active_ || giving_way_ || abandoning_ || feedback->distance_remaining <= 0.0F) {
    return;
  }
  if (noProgress(feedback->distance_remaining, this->get_clock()->now())) {
    RCLCPP_WARN(
      this->get_logger(), "No progress towards (x=%.2f, y=%.2f) for %lds, giving it up.",
      last_goal_position_.x, last_goal_position_.y, NO_PROGRESS_TIMEOUT.count());
    abandoning_ = true;
    if (active_goal_handle_) {
      nav_client_->async_cancel_goal(active_goal_handle_);
    }
  }
}

bool FrontierExplorerNode::noProgress(double distance_remaining, const rclcpp::Time & now)
{
  const bool new_route = distance_remaining > best_distance_remaining_ + ROUTE_CHANGE_DISTANCE &&
    route_changes_ < MAX_ROUTE_CHANGES;
  if (distance_remaining < best_distance_remaining_ - PROGRESS_DISTANCE || new_route) {
    route_changes_ += new_route ? 1 : 0;
    best_distance_remaining_ = distance_remaining;
    last_progress_at_ = now;
    return false;
  }
  return now - last_progress_at_ > rclcpp::Duration(NO_PROGRESS_TIMEOUT);
}

void FrontierExplorerNode::goalResponseCallback(
  GoalHandleNavigateToPose::SharedPtr goal_handle, uint64_t sequence)
{
  if (sequence != goal_sequence_) {
    // Dropped before Nav2 answered, by a stop or the end of the exploration: the cancel sent
    // then may have reached Nav2 before the goal did, and the robot would walk to it.
    if (goal_handle) {
      nav_client_->async_cancel_goal(goal_handle);
    }
    return;
  }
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
    abandoning_ = false;
    return;
  }

  const auto code = abandoning_ ? rclcpp_action::ResultCode::ABORTED : result.code;
  abandoning_ = false;
  switch (code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(this->get_logger(), "Exploration goal reached.");
      consecutive_goal_failures_ = 0;
      // A frontier still there once its goal is reached cannot be seen from
      // there however often the robot returns (with an expiring ban, two
      // robots circled such frontiers on a finished map). Nav2 can even
      // report success without moving, when the planner's tolerance ends the
      // path short of a blocked goal.
      if (!goal_is_entry_) {
        visited_goals_.push_back(last_goal_position_);
      }
      break;

    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_WARN(
        this->get_logger(),
        "Exploration goal failed (x=%.2f, y=%.2f), banning for %lds.",
        last_goal_position_.x, last_goal_position_.y, BAN_DURATION.count());
      if (!goal_is_entry_) {
        banned_goals_.push_back(
          {last_goal_position_, this->get_clock()->now() + BAN_DURATION});
      }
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
