#pragma once

#include "go2_self_exploration/frontier_explorer.hpp"
#include "go2_msgs/msg/robot_state.hpp"
#include "go2_msgs/srv/start_mission.hpp"
#include "go2_msgs/srv/stop_mission.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

namespace go2_self_exploration
{

class FrontierExplorerNode : public rclcpp::Node
{
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    FrontierExplorerNode();

private:
    struct BannedGoal
    {
        robot_utils::Point2D position;
        rclcpp::Time expires_at;
    };

    static constexpr int EMPTY_GOALS_BEFORE_DONE = 5;
    static constexpr double BAN_RADIUS = 0.3;
    static constexpr std::chrono::seconds BAN_DURATION{30};
    static constexpr std::size_t TOPIC_QUEUE_DEPTH = 10;
    static constexpr std::chrono::seconds STATE_PUBLISH_PERIOD{1};
    static constexpr std::chrono::seconds EXPLORATION_PERIOD{1};
    static constexpr std::chrono::milliseconds ACTION_SERVER_WAIT{100};
    static constexpr std::chrono::milliseconds WARNING_THROTTLE_PERIOD{5000};
    
    FrontierExplorer explorer_;
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    rclcpp::TimerBase::SharedPtr exploration_timer_;
    rclcpp::Publisher<go2_msgs::msg::RobotState>::SharedPtr state_publisher_;
    rclcpp::Service<go2_msgs::srv::StartMission>::SharedPtr start_mission_service_;
    rclcpp::Service<go2_msgs::srv::StopMission>::SharedPtr stop_mission_service_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    bool exploring_{false};
    int consecutive_empty_goals_{0};
    bool goal_active_{false};
    robot_utils::Point2D last_goal_position_{0.0, 0.0};
    std::vector<BannedGoal> banned_goals_;

    std::string robot_id_;
    rclcpp::TimerBase::SharedPtr state_publish_timer_;
    uint8_t current_state_{go2_msgs::msg::RobotState::IDLE};

    void publishCurrentState();
    void setState(uint8_t state);
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void explorationLoop();
    void purgeExpiredBans();
    bool getRobotPose(geometry_msgs::msg::Pose& robot_pose);
    bool getRobotPosition(robot_utils::Point2D& robot_position);
    void sendGoal(const geometry_msgs::msg::PoseStamped& pose);
    void goalResponseCallback(GoalHandleNavigateToPose::SharedPtr goal_handle);
    void resultCallback(const GoalHandleNavigateToPose::WrappedResult& result);
    void handleStartMission(
        const std::shared_ptr<go2_msgs::srv::StartMission::Request> request,
        std::shared_ptr<go2_msgs::srv::StartMission::Response> response);
    void handleStopMission(
        const std::shared_ptr<go2_msgs::srv::StopMission::Request> request,
        std::shared_ptr<go2_msgs::srv::StopMission::Response> response);
    void publishState(uint8_t state);
};

}  // namespace go2_self_exploration
