#include "go2_self_exploration/frontier_explorer_node.hpp"

#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

namespace go2_self_exploration
{

FrontierExplorerNode::FrontierExplorerNode()
: Node("frontier_explorer_node"),
  tf_buffer_(this->get_clock()),
  tf_listener_(tf_buffer_)
{
    // Todo: Modify when we will implement namespace
    robot_id_ = this->declare_parameter<std::string>("robot_id", "go2_1");

    map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", TOPIC_QUEUE_DEPTH,
        std::bind(&FrontierExplorerNode::mapCallback, this, std::placeholders::_1));

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    state_publisher_ = this->create_publisher<go2_msgs::msg::RobotState>(
        "robot_state", TOPIC_QUEUE_DEPTH);

    state_publish_timer_ = this->create_wall_timer(
        STATE_PUBLISH_PERIOD, std::bind(&FrontierExplorerNode::publishCurrentState, this));

    start_mission_service_ = this->create_service<go2_msgs::srv::StartMission>(
        "start_mission",
        std::bind(&FrontierExplorerNode::handleStartMission, this,
                  std::placeholders::_1, std::placeholders::_2));

    stop_mission_service_ = this->create_service<go2_msgs::srv::StopMission>(
        "stop_mission",
        std::bind(&FrontierExplorerNode::handleStopMission, this,
                  std::placeholders::_1, std::placeholders::_2));

    exploration_timer_ = this->create_wall_timer(
        EXPLORATION_PERIOD, std::bind(&FrontierExplorerNode::explorationLoop, this));

    setState(go2_msgs::msg::RobotState::IDLE);
    RCLCPP_INFO(this->get_logger(), "Frontier Explorer Node started.");
}

void FrontierExplorerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    latest_map_ = msg;
}

void FrontierExplorerNode::setState(uint8_t state)
{
    current_state_ = state;
    publishCurrentState(); // publish immediately when the state changes
}

void FrontierExplorerNode::publishCurrentState()
{
    go2_msgs::msg::RobotState msg;
    msg.robot_id = robot_id_;
    msg.state = current_state_;
    if (!getRobotPose(msg.pose))
    {
        return;
    }
    state_publisher_->publish(msg);
}

void FrontierExplorerNode::explorationLoop()
{
    if (!exploring_)
    {
        return;
    }

    if (!latest_map_)
    {
        RCLCPP_DEBUG(this->get_logger(), "Waiting for map...");
        return;
    }

    if (goal_active_)
    {
        return;
    }

    if (!nav_client_->wait_for_action_server(ACTION_SERVER_WAIT))
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), WARNING_THROTTLE_PERIOD.count(),
            "Waiting for Nav2 action server...");
        return;
    }

    robot_utils::Point2D robot_position;
    if (!getRobotPosition(robot_position))
    {
        return;
    }

    purgeExpiredBans();

    std::vector<robot_utils::Point2D> banned_positions;
    banned_positions.reserve(banned_goals_.size());
    for (const auto& banned_goal : banned_goals_)
    {
        banned_positions.push_back(banned_goal.position);
    }

    const auto goal = explorer_.findNextGoal(
        *latest_map_, robot_position, banned_positions);

    if (!goal)
    {
        ++consecutive_empty_goals_;
        RCLCPP_WARN(
            this->get_logger(), "No valid exploration goal found (%d/%d).",
            consecutive_empty_goals_, EMPTY_GOALS_BEFORE_DONE);

        if (consecutive_empty_goals_ >= EMPTY_GOALS_BEFORE_DONE)
        {
            exploring_ = false;
            RCLCPP_INFO(
                this->get_logger(),
                "Exploration complete, no reachable frontier remains.");
            setState(go2_msgs::msg::RobotState::IDLE);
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
        std::remove_if(banned_goals_.begin(), banned_goals_.end(),
                       [&](const BannedGoal& banned_goal) {
                           return banned_goal.expires_at <= now;
                       }),
        banned_goals_.end());
}

bool FrontierExplorerNode::getRobotPose(geometry_msgs::msg::Pose& robot_pose)
{
    try
    {
        const auto transform = tf_buffer_.lookupTransform("map", "base_footprint", tf2::TimePointZero);
        robot_pose.position.x = transform.transform.translation.x;
        robot_pose.position.y = transform.transform.translation.y;
        robot_pose.position.z = transform.transform.translation.z;
        robot_pose.orientation = transform.transform.rotation;
        return true;
    }
    catch (const tf2::TransformException& exception)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), WARNING_THROTTLE_PERIOD.count(),
            "Could not get robot transform: %s", exception.what());
        return false;
    }
}

bool FrontierExplorerNode::getRobotPosition(robot_utils::Point2D& robot_position)
{
    geometry_msgs::msg::Pose robot_pose;
    if (!getRobotPose(robot_pose))
    {
        return false;
    }

    robot_position.x = robot_pose.position.x;
    robot_position.y = robot_pose.position.y;
    return true;
}

void FrontierExplorerNode::sendGoal(const geometry_msgs::msg::PoseStamped& pose)
{
    NavigateToPose::Goal goal_msg;
    goal_msg.pose = pose;

    goal_active_ = true;
    last_goal_position_ = {pose.pose.position.x, pose.pose.position.y};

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
    if (!goal_handle)
    {
        RCLCPP_WARN(this->get_logger(), "Nav2 rejected the exploration goal.");
        goal_active_ = false;
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Nav2 accepted the exploration goal.");
}

void FrontierExplorerNode::resultCallback(
    const GoalHandleNavigateToPose::WrappedResult& result)
{
    goal_active_ = false;

    switch (result.code)
    {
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

void FrontierExplorerNode::handleStartMission(
    const std::shared_ptr<go2_msgs::srv::StartMission::Request> request,
    std::shared_ptr<go2_msgs::srv::StartMission::Response> response)
{
    if (request->robot_id != robot_id_)
    {
        response->success = false;
        response->message = "unknown robot_id";
        return;
    }

    if (exploring_)
    {
        response->success = false;
        response->message = "mission already in progress";
        return;
    }

    robot_utils::Point2D dummy;
    if (!getRobotPosition(dummy))
    {
        response->success = false;
        response->message = "robot localization not ready yet, try again shortly";
        return;
    }

    exploring_ = true;
    consecutive_empty_goals_ = 0;
    setState(go2_msgs::msg::RobotState::EXPLORING);

    RCLCPP_INFO(this->get_logger(), "Mission started.");
    response->success = true;
    response->message = "";
}

void FrontierExplorerNode::handleStopMission(
    const std::shared_ptr<go2_msgs::srv::StopMission::Request> request,
    std::shared_ptr<go2_msgs::srv::StopMission::Response> response)
{
    if (request->robot_id != robot_id_)
    {
        response->success = false;
        response->message = "unknown robot_id";
        return;
    }

    if (!exploring_)
    {
        response->success = false;
        response->message = "no active mission to stop";
        return;
    }

    exploring_ = false;

    if (goal_active_)
    {
        nav_client_->async_cancel_all_goals();
        goal_active_ = false;
    }

    setState(go2_msgs::msg::RobotState::IDLE);

    RCLCPP_INFO(this->get_logger(), "Mission stopped by operator.");
    response->success = true;
    response->message = "";
}

void FrontierExplorerNode::publishState(uint8_t state)
{
    go2_msgs::msg::RobotState message;
    message.robot_id = robot_id_;
    message.state = state;
    state_publisher_->publish(message);
}

}  // namespace go2_self_exploration

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<go2_self_exploration::FrontierExplorerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
