#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "go2_msgs/msg/robot_state.hpp"
#include "go2_msgs/srv/return_home.hpp"
#include "go2_msgs/srv/self_identify.hpp"
#include "go2_msgs/srv/start_mission.hpp"
#include "go2_msgs/srv/stop_mission.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

/*
TODO - implementation checklist

1. Build the package from the ROS 2 Jazzy container:
  cd /home/ws
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select go2_state_manager --symlink-install

2. Keep one instance of this node per robot. robot.launch.py starts it inside
  PushROSNamespace, so relative topics become /robot1/state and /robot1/odom.

3. Verify the 2 Hz requirement:
  ros2 topic hz /robot1/state
  The result must be at least 1 Hz, normally close to 2 Hz.

4. Verify the battery model:
  ros2 topic echo /robot1/state
  battery_percent must decrease while idle and decrease faster while the
  odometry reports a linear or angular speed above moving_speed_threshold.

5. Verify the ERROR transitions:
  - Stop publishing odom. ERROR must be published after odom_timeout_seconds.
  - Abort three different Nav2 goals. ERROR must become reachable.

6. Add unit tests before considering the package complete. Test battery drain,
  the odom timeout, repeated aborts, and the state publication period.

7. Review the state vocabulary with the API owner. RobotState.msg calls the
  moving state EXPLORING while the web contract calls it MOVING. Keep the ROS
  interface stable unless an explicit interface change is approved.

8. Complete the missing state transitions in this class:
   - Add transition_to(uint8_t next_state) in the private section, next to
     publish_state(). Make it the only function that changes state_ and log
     every transition.
   - Add create_service() calls in the constructor for start_mission,
     stop_mission, self_identify, and return_home using the imported service
     types below.
   - Add one callback per service. Validate request->robot_id, reject commands
     while in ERROR unless a reset policy is defined, and fill response fields.
   - StartMission should transition IDLE -> EXPLORING. The callback must also
     send a Nav2 goal; changing the enum alone does not move the robot.
   - ReturnHome should save/target the home pose and transition to RETURNING.
     Add a Nav2 return goal and transition to IDLE only after Nav2 succeeds.
   - SelfIdentify should save the previous state, transition to IDENTIFYING,
     run the identification behavior, then restore the previous state after a
     timer. The current package has no identification actuator yet, so add the
     required publisher/action when its interface is chosen.
   - StopMission should cancel the active Nav2 goal and transition to IDLE.
   - Update nav_status_callback so a successful goal transitions to IDLE for
     EXPLORING or RETURNING, while an aborted goal increments the error count.
   - Add an explicit ERROR recovery/reset command or document that ERROR is
     latched permanently. Do not silently overwrite ERROR in publish_state().

9. Add the corresponding service handles and state data members near the
   existing subscriptions and state variables. The imported service headers
   are intentionally added now so the TODO can be implemented without first
   changing the dependency list.
*/

using namespace std::chrono_literals;

class StateManager final : public rclcpp::Node
{
public:
  StateManager()
  : Node("state_manager"),
    last_update_(std::chrono::steady_clock::now()),
    last_odom_(this->get_clock()->now())
  {
    // Parameters make the model tunable in simulation and on a real robot.
    // Add a YAML file and pass it from robot.launch.py once the defaults are
    // validated experimentally.
    robot_id_ = this->declare_parameter<std::string>("robot_id", "");
    if (robot_id_.empty()) {
      robot_id_ = this->get_namespace();
      if (!robot_id_.empty() && robot_id_.front() == '/') {
        robot_id_.erase(0, 1);
      }
    }

    initial_battery_ = this->declare_parameter<double>("initial_battery_percent", 100.0);
    idle_drain_ = this->declare_parameter<double>("idle_drain_percent_per_second", 0.0138);
    moving_drain_ = this->declare_parameter<double>("moving_drain_percent_per_second", 0.0277);
    moving_speed_threshold_ = this->declare_parameter<double>("moving_speed_threshold", 0.02);
    odom_timeout_ = this->declare_parameter<double>("odom_timeout_seconds", 2.0);
    abort_limit_ = this->declare_parameter<int>("nav_abort_limit", 3);

    // All names are relative on purpose. The launch namespace gives each
    // robot an independent state topic and independent input subscriptions.
    battery_percent_ = std::clamp(initial_battery_, 0.0, 100.0);
    publisher_ = this->create_publisher<go2_msgs::msg::RobotState>("state", 10);
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10, std::bind(&StateManager::odom_callback, this, std::placeholders::_1));
    nav_status_subscription_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
      "navigate_to_pose/_action/status", 10,
      std::bind(&StateManager::nav_status_callback, this, std::placeholders::_1));
    // TODO: Add four service servers here. Keep service names relative so each
    // robot gets /robot1/start_mission, /robot1/stop_mission, etc.
    // TODO: Add a Nav2 action client here for mission and return-home goals.
    // 500 ms is exactly 2 Hz, twice the requested minimum of 1 Hz.
    timer_ = this->create_wall_timer(500ms, std::bind(&StateManager::publish_state, this));
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    // odom is both the pose source and the required-topic heartbeat. If this
    // callback stops running, publish_state() will eventually enter ERROR.
    pose_ = message->pose.pose;
    linear_speed_ = std::hypot(message->twist.twist.linear.x, message->twist.twist.linear.y);
    angular_speed_ = std::abs(message->twist.twist.angular.z);
    last_odom_ = this->get_clock()->now();
    has_odom_ = true;
  }

  void nav_status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr message)
  {
    // Nav2 republishes the same terminal status more than once. Store one
    // status per goal so one aborted goal increments the counter only once.
    bool navigation_active = false;
    for (const auto &status : message->status_list) {
      const std::string goal_id(reinterpret_cast<const char *>(status.goal_info.goal_id.uuid.data()), 16);
      const auto previous = goal_statuses_.find(goal_id);
      if (status.status == action_msgs::msg::GoalStatus::STATUS_ABORTED &&
        (previous == goal_statuses_.end() || previous->second != status.status))
      {
        ++consecutive_aborts_;
      }
      if (status.status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) {
        consecutive_aborts_ = 0;
      }
      goal_statuses_[goal_id] = status.status;
      navigation_active = navigation_active ||
        status.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
        status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
        status.status == action_msgs::msg::GoalStatus::STATUS_CANCELING;
    }
    navigation_active_ = navigation_active;
    // Repeated aborts are a persistent navigation fault, not just a transient
    // failed goal, so the state machine enters the reachable ERROR state.
    if (consecutive_aborts_ >= abort_limit_) {
      state_ = go2_msgs::msg::RobotState::ERROR;
    }
  }

  void publish_state()
  {
    // TODO: Move all state_ assignments into transition_to(). This function
    // should only calculate observations, update battery, and publish them.
    // Use elapsed time instead of subtracting a fixed amount per callback so
    // battery drain remains correct if the executor is delayed.
    const auto now_steady = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now_steady - last_update_).count();
    last_update_ = now_steady;
    // Angular motion counts as movement too: rotations consume more power
    // even when the planar linear velocity is near zero.
    const bool moving = linear_speed_ > moving_speed_threshold_ ||
      angular_speed_ > moving_speed_threshold_;
    battery_percent_ = std::max(0.0, battery_percent_ - (moving ? moving_drain_ : idle_drain_) * elapsed);

    // A silent required topic must override normal IDLE/EXPLORING transitions.
    if (!has_odom_ || (this->get_clock()->now() - last_odom_).seconds() > odom_timeout_) {
      state_ = go2_msgs::msg::RobotState::ERROR;
    } else if (state_ != go2_msgs::msg::RobotState::ERROR) {
      state_ = navigation_active_ ? go2_msgs::msg::RobotState::EXPLORING :
        go2_msgs::msg::RobotState::IDLE;
    }

    // Publish every timer tick, even when no field changed, so consumers can
    // use the topic frequency itself as a liveness signal.
    go2_msgs::msg::RobotState message;
    message.robot_id = robot_id_;
    message.state = state_;
    message.battery_percent = static_cast<float>(battery_percent_);
    message.pose = pose_;
    publisher_->publish(message);
  }

  std::string robot_id_;
  double initial_battery_{100.0};
  double battery_percent_{100.0};
  double idle_drain_{0.0138};
  double moving_drain_{0.0277};
  double moving_speed_threshold_{0.02};
  double odom_timeout_{2.0};
  int abort_limit_{3};
  double linear_speed_{0.0};
  double angular_speed_{0.0};
  bool has_odom_{false};
  bool navigation_active_{false};
  uint8_t state_{go2_msgs::msg::RobotState::IDLE};
  int consecutive_aborts_{0};
  geometry_msgs::msg::Pose pose_;
  rclcpp::Time last_odom_;
  std::chrono::steady_clock::time_point last_update_;
  std::map<std::string, uint8_t> goal_statuses_;
  // TODO: Add service handles using the imported go2_msgs service types:
  // rclcpp::Service<go2_msgs::srv::StartMission>::SharedPtr start_mission_service_;
  // rclcpp::Service<go2_msgs::srv::StopMission>::SharedPtr stop_mission_service_;
  // rclcpp::Service<go2_msgs::srv::SelfIdentify>::SharedPtr self_identify_service_;
  // rclcpp::Service<go2_msgs::srv::ReturnHome>::SharedPtr return_home_service_;
  // TODO: Add a Nav2 action client, home pose, previous state, and identify timer.
  rclcpp::Publisher<go2_msgs::msg::RobotState>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_status_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StateManager>());
  rclcpp::shutdown();
  return 0;
}
