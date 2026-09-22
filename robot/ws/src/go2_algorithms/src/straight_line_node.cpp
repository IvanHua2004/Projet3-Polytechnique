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
// Set by the signal handler, read by the main loop. A signal handler may touch
// almost nothing safely, so it writes this flag and returns; every decision
// based on it is taken back in normal code.
volatile std::sig_atomic_t g_stop_requested = 0;

void requestStop(int /*signal*/)
{
    g_stop_requested = 1;
}
}  // namespace

// The simplest possible mission algorithm: walk straight ahead until told to
// stop. It exists to exercise the path dashboard -> backend -> node_controller
// -> algorithm -> topic -> node_controller -> backend -> dashboard end to end,
// so it deliberately does no navigation, no mapping and no obstacle avoidance.
//
// It is started and stopped by go2_controller's node_controller, never by the
// dashboard directly. See robot/README.md, "Web dashboard bridge".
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

    // Latest measured heading, and the one we are holding. has_heading_ stays
    // false until the first odometry message, because a target of 0 rad would
    // otherwise mean "turn to face world x" rather than "keep going the way
    // you are pointing".
    double current_yaw_ = 0.0;
    double current_x_ = 0.0;
    double current_y_ = 0.0;
    bool has_heading_ = false;

    // The line being followed: a point on it and its direction.
    double target_yaw_ = 0.0;
    double start_x_ = 0.0;
    double start_y_ = 0.0;
    bool heading_locked_ = false;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::Publisher<go2_msgs::msg::RobotState>::SharedPtr robot_state_publisher_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;

  public:
    StraightLineAlgorithm() : Node("straight_line_algorithm")
    {
        robot_id_ = this->declare_parameter("robot_id", "go2");
        forward_speed_ = this->declare_parameter("forward_speed", 0.15);
        connect_timeout_ = this->declare_parameter("connect_timeout", 10.0);
        publish_rate_ = this->declare_parameter("publish_rate", 10.0);
        stop_burst_count_ = this->declare_parameter("stop_burst_count", 5);

        // Straight ahead is not what a bare linear.x command produces. The
        // gait is open loop, its left and right strides are never exactly
        // symmetric, and the error integrates: measured 22 September 2026, the
        // robot ended 4.7 m sideways after 6 m forward. So the heading is held
        // closed loop against odometry. 0 disables it and restores the drift.
        heading_gain_ = this->declare_parameter("heading_gain", 1.0);
        // Holding the heading alone is not enough. A proportional heading
        // controller settles at whatever error balances the gait's constant
        // asymmetry, so the robot does travel in a straight line, just a
        // slanted one: measured 22 September 2026, 0.78 m sideways over 9.37 m,
        // about 4.8 degrees. Feeding back how far it has strayed from the line
        // itself, and not only which way it points, is what removes that.
        cross_track_gain_ = this->declare_parameter("cross_track_gain", 0.5);
        // Capped well under the 0.4 rad/s that champ_base's own
        // velocity_smoother.yaml gives as this gait's angular limit.
        max_yaw_rate_ = this->declare_parameter("max_yaw_rate", 0.3);

        if (publish_rate_ <= 0.0)
        {
            RCLCPP_WARN(this->get_logger(), "publish_rate must be positive, falling back to 10 Hz");
            publish_rate_ = 10.0;
        }

        // Relative topic names, so a namespaced launch moves them with the rest
        // of the robot instead of leaving them at the root.
        cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        robot_state_publisher_ = this->create_publisher<go2_msgs::msg::RobotState>("robot_state", 10);
        odometry_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10,
            std::bind(&StraightLineAlgorithm::odometryCallback_, this, std::placeholders::_1));
    }

    // Drives forward until a signal arrives, then stops the robot and says so.
    // This is a hand written loop rather than a timer plus rclcpp::spin because
    // the shutdown path matters here: spin only returns once the context is
    // already down, and a dead context cannot publish the message that stops
    // the robot.
    void run()
    {
        RCLCPP_INFO(this->get_logger(), "Mission started, driving forward at %.2f m/s",
                    forward_speed_);
        publishState_(go2_msgs::msg::RobotState::EXPLORING);

        // One state message per second. The dashboard only needs the
        // transitions, but a heartbeat is what later lets the backend tell a
        // running mission apart from a node that died without a word.
        const auto heartbeat_every = static_cast<size_t>(publish_rate_);
        size_t tick = 0;

        waitForSubscriber_();

        // The full speed is commanded outright. Ramping it up was tried and
        // removed: CHAMP lurches about a radian per second of yaw as it goes
        // from standing to trotting, whatever velocity it is given, and the
        // ramp changed nothing. Measured over the first two seconds on
        // 22 September 2026: 1.05 rad/s with the speed commanded outright,
        // 1.07 rad/s with a 1.5 s ramp, and 1.03 rad/s driving the robot with a
        // constant Twist and no algorithm at all. It is the gait engaging, not
        // the size of the command, and it is what teleop does too.
        rclcpp::WallRate rate(publish_rate_);
        while (rclcpp::ok() && g_stop_requested == 0)
        {
            // Spun first, so the heading used below is this tick's, not the
            // previous one's.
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
    // Blocks until something subscribes to cmd_vel, or the timeout expires.
    //
    // This publisher is created milliseconds before the loop below, and DDS
    // discovery takes far longer than that: 2.6 s, measured on a loaded
    // machine. Messages published before the match are dropped, so a ramp
    // started right away is spent on nobody and the first velocity the robot
    // ever receives is the full speed, which is the step the ramp exists to
    // avoid.
    //
    // A subscriber is not the same as a robot that can move: what executes the
    // gait is joint_group_effort_controller, which robot.launch.py does not
    // spawn until 30 s in. Waiting for that is go2_controller's job, before it
    // ever launches this node, so that the check covers every algorithm rather
    // than each one repeating it.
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
        // Yaw straight out of the quaternion. tf2 would do this too, and would
        // cost this package a dependency for one line of trigonometry.
        const auto &q = msg->pose.pose.orientation;
        current_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        has_heading_ = true;
    }

    // Angular velocity that holds the heading the robot set off with.
    double headingCorrection_()
    {
        if (heading_gain_ <= 0.0 || !has_heading_)
            return 0.0;

        // Locked on the first tick that has odometry, which is after
        // waitForSubscriber_, so it is the heading the robot is actually
        // standing at when the mission starts rather than wherever the world
        // happens to call zero.
        if (!heading_locked_)
        {
            target_yaw_ = current_yaw_;
            start_x_ = current_x_;
            start_y_ = current_y_;
            heading_locked_ = true;
            RCLCPP_INFO(this->get_logger(), "Holding the line from (%.2f, %.2f) at %.3f rad",
                        start_x_, start_y_, target_yaw_);
        }

        // Wrapped into [-pi, pi], or a heading either side of the discontinuity
        // would command a full turn the long way round.
        double error = target_yaw_ - current_yaw_;
        while (error > M_PI)
            error -= 2.0 * M_PI;
        while (error < -M_PI)
            error += 2.0 * M_PI;

        // Signed distance to the line, positive when the robot has strayed to
        // the left of it, so it subtracts: strayed left, turn right.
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

    // battery_percent and pose are left at their defaults on purpose: the
    // simulation has no battery, and the pose belongs to the odometry chain,
    // not to this node. node_controller forwards only the state field.
    void publishState_(uint8_t state)
    {
        go2_msgs::msg::RobotState message;
        message.robot_id = robot_id_;
        message.state = state;
        robot_state_publisher_->publish(message);
    }

    void stop_()
    {
        RCLCPP_INFO(this->get_logger(), "Stop requested, halting the robot");

        // No ramp on the way down, unlike the way up: R.F.2 gives one second to
        // bring the robot to a halt, and a decelerating quadruped simply stops
        // stepping, which is not what topples it.
        //
        // One zero Twist would be enough for a reliable subscriber. This is the
        // message that decides whether the robot keeps walking, and the process
        // exits right after, so it goes out as a short burst with time for DDS
        // to flush it before the publisher is destroyed.
        const geometry_msgs::msg::Twist stop_command;
        for (int i = 0; i < stop_burst_count_; i++)
        {
            cmd_vel_publisher_->publish(stop_command);
            rclcpp::sleep_for(std::chrono::milliseconds(20));
        }

        publishState_(go2_msgs::msg::RobotState::IDLE);
        rclcpp::sleep_for(std::chrono::milliseconds(100));

        RCLCPP_INFO(this->get_logger(), "Mission stopped");
    }
};

int main(int argc, char **argv)
{
    // SignalHandlerOptions::None disables rclcpp's own SIGINT handling. The
    // default handler shuts the context down the moment Ctrl-C or a SIGINT from
    // node_controller arrives, which invalidates every publisher; the robot
    // would then be left walking with no way left to tell it to stop. Taking the
    // signal ourselves lets stop_() run first and shut down afterwards.
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, requestStop);
    std::signal(SIGTERM, requestStop);

    auto node = std::make_shared<StraightLineAlgorithm>();
    node->run();

    rclcpp::shutdown();

    return 0;
}
