#include "go2_self_exploration/frontier_explorer.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <vector>

using namespace std::chrono_literals;

namespace go2_self_exploration
{

class FrontierExplorerNode : public rclcpp::Node
{
public:

    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    FrontierExplorerNode()
        : Node("frontier_explorer_node"),
          tf_buffer_(this->get_clock()),
          tf_listener_(tf_buffer_)
    {
        map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map", 10,
            std::bind(&FrontierExplorerNode::mapCallback, this, std::placeholders::_1));

        nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

        exploration_timer_ = this->create_wall_timer(
            1s, std::bind(&FrontierExplorerNode::explorationLoop, this));

        RCLCPP_INFO(this->get_logger(), "Frontier Explorer Node started.");
    }

private:

    struct BannedGoal {
        robot_utils::Point2D position;
        rclcpp::Time expires_at;
    };

    // ================================================================
    // ROS callbacks
    // ================================================================

    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        latest_map_ = msg;
    }

    void explorationLoop()
    {
        if (!latest_map_)
        {
            RCLCPP_DEBUG(this->get_logger(), "Waiting for map...");
            return;
        }

        if (goal_active_)
        {
            return;
        }

        if (!nav_client_->wait_for_action_server(100ms))
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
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
        for (const auto& b : banned_goals_) {
            banned_positions.push_back(b.position);
        }

        const auto goal = explorer_.findNextGoal(
            *latest_map_, robot_position, banned_positions, kBanRadius);

        if (!goal)
        {
            RCLCPP_WARN(this->get_logger(), "No valid exploration goal found.");
            return;
        }

        sendGoal(*goal);
    }

    void purgeExpiredBans()
    {
        const auto now = this->get_clock()->now();
        banned_goals_.erase(
            std::remove_if(banned_goals_.begin(), banned_goals_.end(),
                [&](const BannedGoal& b) { return b.expires_at <= now; }),
            banned_goals_.end());
    }

    // ================================================================
    // TF2
    // ================================================================

    bool getRobotPosition(robot_utils::Point2D& robot_position)
    {
        try
        {
            const auto transform = tf_buffer_.lookupTransform(
                "map", "base_footprint", tf2::TimePointZero);

            robot_position.x = transform.transform.translation.x;
            robot_position.y = transform.transform.translation.y;
            return true;
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "Could not get robot transform: %s", ex.what());
            return false;
        }
    }

    // ================================================================
    // Nav2
    // ================================================================

    void sendGoal(const geometry_msgs::msg::PoseStamped& pose)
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

    void goalResponseCallback(GoalHandleNavigateToPose::SharedPtr goal_handle)
    {
        if (!goal_handle)
        {
            RCLCPP_WARN(this->get_logger(), "Nav2 rejected the exploration goal.");
            goal_active_ = false;
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Nav2 accepted the exploration goal.");
    }

    void resultCallback(const GoalHandleNavigateToPose::WrappedResult& result)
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
                    last_goal_position_.x, last_goal_position_.y, kBanDuration.count());
                banned_goals_.push_back(
                    {last_goal_position_, this->get_clock()->now() + kBanDuration});
                break;

            default:
                RCLCPP_WARN(this->get_logger(), "Unknown Nav2 result.");
                break;
        }
    }

    // ================================================================
    // Members
    // ================================================================

    FrontierExplorer explorer_;

    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    rclcpp::TimerBase::SharedPtr exploration_timer_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    bool goal_active_{false};
    robot_utils::Point2D last_goal_position_{0.0, 0.0};
    std::vector<BannedGoal> banned_goals_;

    static constexpr double kBanRadius = 0.3;         // mètres
    static constexpr std::chrono::seconds kBanDuration{30};
};

} // namespace go2_self_exploration


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<go2_self_exploration::FrontierExplorerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}