#include <algorithm>
#include <chrono>
#include <csignal>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <go2_msgs/msg/robot_state.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace
{
volatile std::sig_atomic_t g_stop_requested = 0;

void requestStop(int /*signal*/)
{
    g_stop_requested = 1;
}
}  // namespace

class StraightLineAlgorithm : public rclcpp::Node
{
    std::string robot_id_;
    double forward_speed_;
    double connect_timeout_;
    double publish_rate_;
    int stop_burst_count_;
    double heading_gain_;
    double cross_track_gain_;
    double max_yaw_rate_;

    double current_yaw_ = 0.0;
    double current_x_ = 0.0;
    double current_y_ = 0.0;
    bool has_heading_ = false;

    double target_yaw_ = 0.0;
    double start_x_ = 0.0;
    double start_y_ = 0.0;
    bool heading_locked_ = false;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::Publisher<go2_msgs::msg::RobotState>::SharedPtr algorithm_state_publisher_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;

  public:
    StraightLineAlgorithm() : Node("straight_line_algorithm")
    {
        robot_id_ = this->declare_parameter("robot_id", "go2");
        forward_speed_ = this->declare_parameter("forward_speed", 0.15);
        connect_timeout_ = this->declare_parameter("connect_timeout", 10.0);
        publish_rate_ = this->declare_parameter("publish_rate", 10.0);
        stop_burst_count_ = this->declare_parameter("stop_burst_count", 5);

        heading_gain_ = this->declare_parameter("heading_gain", 1.0);

        cross_track_gain_ = this->declare_parameter("cross_track_gain", 0.5);

        max_yaw_rate_ = this->declare_parameter("max_yaw_rate", 0.3);

        if (publish_rate_ <= 0.0)
        {
            RCLCPP_WARN(this->get_logger(), "publish_rate must be positive, falling back to 10 Hz");
            publish_rate_ = 10.0;
        }

        cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        algorithm_state_publisher_ =
            this->create_publisher<go2_msgs::msg::RobotState>("algorithm_state", 10);
        odometry_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10,
            std::bind(&StraightLineAlgorithm::odometryCallback_, this, std::placeholders::_1));
    }

    void run()
    {
        RCLCPP_INFO(this->get_logger(), "Mission started, driving forward at %.2f m/s",
                    forward_speed_);
        publishState_(go2_msgs::msg::RobotState::EXPLORING);

        const auto heartbeat_every = static_cast<size_t>(publish_rate_);
        size_t tick = 0;

        waitForSubscriber_();

        rclcpp::WallRate rate(publish_rate_);
        while (rclcpp::ok() && g_stop_requested == 0)
        {
            rclcpp::spin_some(this->get_node_base_interface());

            publishVelocity_(forward_speed_, headingCorrection_());

            if (heartbeat_every > 0 && tick % heartbeat_every == 0 && tick > 0)
                publishState_(go2_msgs::msg::RobotState::EXPLORING);

            tick++;
            rate.sleep();
        }

        stop_();
    }

  private:
    void waitForSubscriber_()
    {
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::duration<double>(connect_timeout_);

        rclcpp::WallRate rate(publish_rate_);
        while (rclcpp::ok() && g_stop_requested == 0 &&
               cmd_vel_publisher_->get_subscription_count() == 0)
        {
            if (std::chrono::steady_clock::now() >= deadline)
            {
                RCLCPP_WARN(this->get_logger(),
                            "Nothing subscribed to cmd_vel after %.1f s. Driving anyway, but "
                            "check that the simulation is running.",
                            connect_timeout_);
                return;
            }
            rclcpp::spin_some(this->get_node_base_interface());
            rate.sleep();
        }

        RCLCPP_INFO(this->get_logger(), "Gait controller connected, starting to accelerate");
    }

    void odometryCallback_(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        const auto &q = msg->pose.pose.orientation;
        current_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        has_heading_ = true;
    }

    double headingCorrection_()
    {
        if (heading_gain_ <= 0.0 || !has_heading_)
            return 0.0;

        if (!heading_locked_)
        {
            target_yaw_ = current_yaw_;
            start_x_ = current_x_;
            start_y_ = current_y_;
            heading_locked_ = true;
            RCLCPP_INFO(this->get_logger(), "Holding the line from (%.2f, %.2f) at %.3f rad",
                        start_x_, start_y_, target_yaw_);
        }

        double error = target_yaw_ - current_yaw_;
        while (error > M_PI)
            error -= 2.0 * M_PI;
        while (error < -M_PI)
            error += 2.0 * M_PI;

        const double cross_track = -(current_x_ - start_x_) * std::sin(target_yaw_) +
                                   (current_y_ - start_y_) * std::cos(target_yaw_);

        const double correction = heading_gain_ * error - cross_track_gain_ * cross_track;
        return std::clamp(correction, -max_yaw_rate_, max_yaw_rate_);
    }

    void publishVelocity_(double speed, double yaw_rate)
    {
        geometry_msgs::msg::Twist command;
        command.linear.x = speed;
        command.angular.z = yaw_rate;
        cmd_vel_publisher_->publish(command);
    }

    void publishState_(uint8_t state)
    {
        go2_msgs::msg::RobotState message;
        message.robot_id = robot_id_;
        message.state = state;
        algorithm_state_publisher_->publish(message);
    }

    void stop_()
    {
        RCLCPP_INFO(this->get_logger(), "Stop requested, halting the robot");

        const geometry_msgs::msg::Twist stop_command;
        for (int i = 0; i < stop_burst_count_; i++)
        {
            cmd_vel_publisher_->publish(stop_command);
            rclcpp::sleep_for(std::chrono::milliseconds(20));
        }

        RCLCPP_INFO(this->get_logger(), "Mission stopped");
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, requestStop);
    std::signal(SIGTERM, requestStop);

    auto node = std::make_shared<StraightLineAlgorithm>();
    node->run();

    rclcpp::shutdown();

    return 0;
}
