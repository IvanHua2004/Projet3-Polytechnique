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
#include "go2_msgs/msg/exploration_status.hpp"
#include "go2_msgs/msg/robot_state.hpp"
#include "go2_msgs/srv/return_home.hpp"
#include "go2_msgs/srv/self_identify.hpp"
#include "go2_msgs/srv/start_exploration.hpp"
#include "go2_msgs/srv/start_mission.hpp"
#include "go2_msgs/srv/stop_exploration.hpp"
#include "go2_msgs/srv/stop_mission.hpp"
#include "go2_state_manager/identify_gesture.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

/*
Remaining implementation work:

1. Integrate the Nav2 action client:
   - Send the mission goal when StartMission is accepted.
   - Cancel the active goal when StopMission is accepted.
   - Send home_pose_ as the return-home goal.
   - Track the manager's goal UUID and ignore terminal statuses from other
     Nav2 clients.

2. Complete the identification behavior by connecting an actuator or action
   once its interface is defined. The timer-based state restoration is already
   in place.

3. Define ERROR recovery. Until a reset service or recovery policy is agreed
   on, ERROR remains latched intentionally.

4. Run and extend the unit tests in test/state_manager_node_test.cpp as the
  state machine gains new external integrations.

5. Validate the node in the namespaced launch setup, for example:
   source install/setup.bash
   ros2 topic hz /robot1/state
   ros2 service list | grep robot1
*/

using namespace std::chrono_literals;
using go2_state_manager::IdentifyGesture;
using go2_state_manager::identify_pose;

struct BehaviorDefinition
{
  std::string start_service;
  std::string stop_service;
};

const std::map<std::string, BehaviorDefinition> BEHAVIORS = {
  {"frontier_exploration", {"exploration/start", "exploration/stop"}},
  {"straight_line_test", {"straight_line/start", "straight_line/stop"}},
  {"trajectory_planner", {"trajectory_planner/start", "trajectory_planner/stop"}},
};

constexpr auto DEFAULT_BEHAVIOR = "frontier_exploration";

class StateManager final : public rclcpp::Node
{
public:
  explicit StateManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("state_manager", options),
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
    if (robot_id_.empty()) {
      robot_id_ = "go2";
    }

    initial_battery_ = this->declare_parameter<double>("initial_battery_percent", 100.0);
    idle_drain_ = this->declare_parameter<double>("idle_drain_percent_per_second", 0.0138);
    moving_drain_ = this->declare_parameter<double>("moving_drain_percent_per_second", 0.0277);
    moving_speed_threshold_ = this->declare_parameter<double>("moving_speed_threshold", 0.02);
    odom_timeout_ = this->declare_parameter<double>("odom_timeout_seconds", 2.0);
    abort_limit_ = this->declare_parameter<int>("nav_abort_limit", 3);
    identify_gesture_.duration = this->declare_parameter<double>("identify_duration", 3.0);
    identify_gesture_.amplitude = this->declare_parameter<double>("identify_amplitude", 0.25);
    identify_gesture_.frequency = this->declare_parameter<double>("identify_frequency", 1.0);

    // All names are relative on purpose. The launch namespace gives each
    // robot an independent state topic and independent input subscriptions.
    battery_percent_ = std::clamp(initial_battery_, 0.0, 100.0);
    publisher_ = this->create_publisher<go2_msgs::msg::RobotState>("state", 10);
    body_pose_publisher_ = this->create_publisher<geometry_msgs::msg::Pose>("body_pose", 10);
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10, std::bind(&StateManager::odom_callback, this, std::placeholders::_1));
    nav_status_subscription_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
      "navigate_to_pose/_action/status", 10,
      std::bind(&StateManager::nav_status_callback, this, std::placeholders::_1));
    start_mission_service_ = create_service<go2_msgs::srv::StartMission>(
      "mission_manager/start",
      std::bind(&StateManager::start_mission_callback, this,
        std::placeholders::_1, std::placeholders::_2));
    stop_mission_service_ = create_service<go2_msgs::srv::StopMission>(
      "mission_manager/stop",
      std::bind(&StateManager::stop_mission_callback, this,
        std::placeholders::_1, std::placeholders::_2));
    const std::string identify_service_name = "/" + robot_id_ + "/identify";
    identify_service_ = create_service<go2_msgs::srv::SelfIdentify>(
      identify_service_name,
      std::bind(&StateManager::self_identify_callback, this,
        std::placeholders::_1, std::placeholders::_2));
    self_identify_service_ = create_service<go2_msgs::srv::SelfIdentify>(
      "mission_manager/self_identify",
      std::bind(&StateManager::self_identify_callback, this,
        std::placeholders::_1, std::placeholders::_2));
    return_home_service_ = create_service<go2_msgs::srv::ReturnHome>(
      "mission_manager/return_home",
      std::bind(&StateManager::return_home_callback, this,
        std::placeholders::_1, std::placeholders::_2));

    // Navigation goal sending remains isolated from exploration coordination.
    // 500 ms is exactly 2 Hz, twice the requested minimum of 1 Hz.
    timer_ = this->create_wall_timer(500ms, std::bind(&StateManager::publish_state, this));
    for (const auto & [algorithm_id, definition] : BEHAVIORS) {
      auto & clients = behavior_clients_[algorithm_id];
      clients.start = create_client<go2_msgs::srv::StartExploration>(definition.start_service);
      clients.stop = create_client<go2_msgs::srv::StopExploration>(definition.stop_service);
    }
    exploration_status_subscription_ = create_subscription<go2_msgs::msg::ExplorationStatus>(
      "exploration_status", 10,
      std::bind(&StateManager::exploration_status_callback, this, std::placeholders::_1));
  }

private:
  bool valid_robot(const std::string &requested_robot_id) const
  {
    return requested_robot_id.empty() || requested_robot_id == robot_id_;
  }

  void transition_to(uint8_t next_state, const std::string & reason = "")
  {
    if (state_ == next_state) {
      return;
    }

    if (next_state == go2_msgs::msg::RobotState::ERROR) {
      RCLCPP_ERROR(
        get_logger(), "State transition: %u -> %u (reason: %s)",
        static_cast<unsigned>(state_), static_cast<unsigned>(next_state), reason.c_str());
    } else if (!reason.empty()) {
      RCLCPP_INFO(
        get_logger(), "State transition: %u -> %u (reason: %s)",
        static_cast<unsigned>(state_), static_cast<unsigned>(next_state), reason.c_str());
    } else {
      RCLCPP_INFO(
        get_logger(), "State transition: %u -> %u",
        static_cast<unsigned>(state_), static_cast<unsigned>(next_state));
    }
    state_ = next_state;
    publish_state();
  }

  bool start_mission(const std::string & algorithm_id)
  {
    if (state_ == go2_msgs::msg::RobotState::ERROR ||
      state_ != go2_msgs::msg::RobotState::IDLE || mission_start_pending_ ||
      mission_stop_pending_)
    {
      return false;
    }

    const auto behavior = behavior_clients_.find(algorithm_id);
    if (behavior == behavior_clients_.end()) {
      return false;
    }
    if (!behavior->second.start->service_is_ready() &&
      !behavior->second.start->wait_for_service(std::chrono::seconds(1)))
    {
      return false;
    }

    auto request = std::make_shared<go2_msgs::srv::StartExploration::Request>();
    request->robot_id = robot_id_;
    active_algorithm_ = algorithm_id;
    mission_start_pending_ = true;
    transition_to(go2_msgs::msg::RobotState::STARTING, "Mission start requested for " + algorithm_id);
    behavior->second.start->async_send_request(
      request,
      [this](rclcpp::Client<go2_msgs::srv::StartExploration>::SharedFuture future) {
        mission_start_pending_ = false;
        const auto response = future.get();
        if (!response->success) {
          RCLCPP_ERROR(get_logger(), "Exploration rejected start: %s", response->message.c_str());
          active_algorithm_.clear();
          transition_to(go2_msgs::msg::RobotState::IDLE, "Exploration rejected start: " + response->message);
          return;
        }
        consecutive_aborts_ = 0;
        transition_to(go2_msgs::msg::RobotState::EXPLORING, "Exploration started");
      });
    return true;
  }

  bool stop_mission()
  {
    if (mission_start_pending_ || mission_stop_pending_) {
      return false;
    }

    if (state_ == go2_msgs::msg::RobotState::IDENTIFYING) {
      stop_identify(go2_msgs::msg::RobotState::IDLE);
      return true;
    }

    if (state_ != go2_msgs::msg::RobotState::EXPLORING &&
      state_ != go2_msgs::msg::RobotState::RETURNING)
    {
      return false;
    }

    if (state_ == go2_msgs::msg::RobotState::EXPLORING) {
      const auto behavior = behavior_clients_.find(active_algorithm_);
      if (behavior == behavior_clients_.end()) {
        return false;
      }
      if (!behavior->second.stop->service_is_ready() &&
        !behavior->second.stop->wait_for_service(std::chrono::seconds(1)))
      {
        return false;
      }
      auto request = std::make_shared<go2_msgs::srv::StopExploration::Request>();
      request->robot_id = robot_id_;
      mission_stop_pending_ = true;
      behavior->second.stop->async_send_request(
        request,
        [this](rclcpp::Client<go2_msgs::srv::StopExploration>::SharedFuture future) {
          mission_stop_pending_ = false;
          const auto response = future.get();
          navigation_active_ = false;
          active_algorithm_.clear();
          if (response->success) {
            transition_to(go2_msgs::msg::RobotState::IDLE);
          } else {
            RCLCPP_ERROR(get_logger(), "Exploration rejected stop: %s", response->message.c_str());
            transition_to(go2_msgs::msg::RobotState::IDLE, "Exploration rejected stop: " + response->message);
          }
        });
      return true;
    }
    navigation_active_ = false;
    active_algorithm_.clear();
    transition_to(go2_msgs::msg::RobotState::IDLE);
    return true;
  }

  bool return_home()
  {
    if (state_ == go2_msgs::msg::RobotState::ERROR ||
      (state_ != go2_msgs::msg::RobotState::IDLE &&
       state_ != go2_msgs::msg::RobotState::EXPLORING))
    {
      return false;
    }

    home_pose_ = pose_;
    navigation_active_ = true;
    // TODO: send a Nav2 goal to home_pose_.
    transition_to(go2_msgs::msg::RobotState::RETURNING);
    return true;
  }

  bool self_identify()
  {
    if (state_ == go2_msgs::msg::RobotState::ERROR ||
      state_ == go2_msgs::msg::RobotState::IDENTIFYING)
    {
      return false;
    }

    previous_state_ = state_;
    transition_to(go2_msgs::msg::RobotState::IDENTIFYING, "Self-identify gesture requested");
    identify_started_ = std::chrono::steady_clock::now();
    identify_timer_ = create_wall_timer(20ms, [this]() {
      play_identify();
    });
    return true;
  }

  void play_identify()
  {
    if (state_ != go2_msgs::msg::RobotState::IDENTIFYING) {
      return;
    }
    const auto now_steady = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now_steady - identify_started_).count();
    if (elapsed >= identify_gesture_.duration) {
      stop_identify(previous_state_);
      return;
    }
    body_pose_publisher_->publish(identify_pose(identify_gesture_, elapsed));
  }

  void stop_identify(uint8_t next_state = go2_msgs::msg::RobotState::IDLE)
  {
    if (identify_timer_) {
      identify_timer_->cancel();
      identify_timer_.reset();
    }
    geometry_msgs::msg::Pose neutral;
    neutral.orientation.w = 1.0;
    body_pose_publisher_->publish(neutral);
    transition_to(next_state, "Self-identify gesture finished");
  }

  void start_mission_callback(
    const std::shared_ptr<go2_msgs::srv::StartMission::Request> request,
    std::shared_ptr<go2_msgs::srv::StartMission::Response> response)
  {
    const std::string algorithm_id =
      request->algorithm_id.empty() ? DEFAULT_BEHAVIOR : request->algorithm_id;
    response->success = valid_robot(request->robot_id) && start_mission(algorithm_id);
    response->message = response->success ? "Mission started" : "Mission rejected";
  }

  void stop_mission_callback(
    const std::shared_ptr<go2_msgs::srv::StopMission::Request> request,
    std::shared_ptr<go2_msgs::srv::StopMission::Response> response)
  {
    response->success = valid_robot(request->robot_id) && stop_mission();
    response->message = response->success ? "Mission stopped" : "Stop rejected";
  }

  void self_identify_callback(
    const std::shared_ptr<go2_msgs::srv::SelfIdentify::Request> request,
    std::shared_ptr<go2_msgs::srv::SelfIdentify::Response> response)
  {
    if (!valid_robot(request->robot_id)) {
      response->success = false;
      response->message = "This is robot '" + robot_id_ + "', not '" + request->robot_id + "'";
      return;
    }
    if (state_ == go2_msgs::msg::RobotState::IDENTIFYING) {
      response->success = false;
      response->message = "Already identifying";
      return;
    }
    if (state_ == go2_msgs::msg::RobotState::ERROR) {
      response->success = false;
      response->message = "Robot is in error";
      return;
    }
    if (state_ != go2_msgs::msg::RobotState::IDLE) {
      response->success = false;
      response->message = "A mission is running";
      return;
    }
    response->success = self_identify();
    response->message = response->success ? "Identifying" : "Identification rejected";
  }

  void return_home_callback(
    const std::shared_ptr<go2_msgs::srv::ReturnHome::Request> request,
    std::shared_ptr<go2_msgs::srv::ReturnHome::Response> response)
  {
    response->success = valid_robot(request->robot_id) && return_home();
    response->message = response->success ? "Return-home started" : "Return-home rejected";
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    pose_ = message->pose.pose;
    linear_speed_ = std::hypot(message->twist.twist.linear.x, message->twist.twist.linear.y);
    angular_speed_ = std::abs(message->twist.twist.angular.z);
    last_odom_ = this->get_clock()->now();
    has_odom_ = true;

    // Fall detection: check roll and pitch tilt from orientation quaternion
    const auto &q = message->pose.pose.orientation;
    const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    const double pitch = std::asin(sinp);

    constexpr double MAX_TILT_RAD = 1.05;  // ~60 degrees
    if (std::abs(roll) > MAX_TILT_RAD || std::abs(pitch) > MAX_TILT_RAD) {
      transition_to(go2_msgs::msg::RobotState::ERROR, "Robot fell over (tilt > 60 deg)");
    }
  }

  void exploration_status_callback(
    const go2_msgs::msg::ExplorationStatus::SharedPtr message)
  {
    if (state_ != go2_msgs::msg::RobotState::EXPLORING) {
      return;
    }
    if (message->status == go2_msgs::msg::ExplorationStatus::SUCCEEDED ||
      message->status == go2_msgs::msg::ExplorationStatus::CANCELED)
    {
      navigation_active_ = false;
      active_algorithm_.clear();
      transition_to(go2_msgs::msg::RobotState::IDLE);
    } else if (message->status == go2_msgs::msg::ExplorationStatus::FAILED) {
      navigation_active_ = false;
      active_algorithm_.clear();
      transition_to(go2_msgs::msg::RobotState::IDLE, "Exploration ended (status FAILED)");
    }
  }

  void nav_status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr message)
  {
    // Nav2 republishes the same terminal status more than once. Store one
    // status per goal so one aborted goal increments the counter only once.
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
        navigation_active_ = false;
        if (state_ == go2_msgs::msg::RobotState::RETURNING)
        {
          transition_to(go2_msgs::msg::RobotState::IDLE, "Returned home successfully");
        }
      }
      goal_statuses_[goal_id] = status.status;
    }
  }

  void publish_state()
  {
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
  bool mission_start_pending_{false};
  bool mission_stop_pending_{false};
  std::string active_algorithm_;
  uint8_t state_{go2_msgs::msg::RobotState::IDLE};
  int consecutive_aborts_{0};
  geometry_msgs::msg::Pose pose_;
  rclcpp::Time last_odom_;
  std::chrono::steady_clock::time_point last_update_;
  std::map<std::string, uint8_t> goal_statuses_;
  geometry_msgs::msg::Pose home_pose_;
  uint8_t previous_state_{go2_msgs::msg::RobotState::IDLE};
  IdentifyGesture identify_gesture_;
  std::chrono::steady_clock::time_point identify_started_;
  rclcpp::TimerBase::SharedPtr identify_timer_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr body_pose_publisher_;
  rclcpp::Service<go2_msgs::srv::StartMission>::SharedPtr start_mission_service_;
  rclcpp::Service<go2_msgs::srv::StopMission>::SharedPtr stop_mission_service_;
  rclcpp::Service<go2_msgs::srv::SelfIdentify>::SharedPtr identify_service_;
  rclcpp::Service<go2_msgs::srv::SelfIdentify>::SharedPtr self_identify_service_;
  rclcpp::Service<go2_msgs::srv::ReturnHome>::SharedPtr return_home_service_;
  rclcpp::Publisher<go2_msgs::msg::RobotState>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<go2_msgs::msg::ExplorationStatus>::SharedPtr exploration_status_subscription_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_status_subscription_;
  struct BehaviorClients
  {
    rclcpp::Client<go2_msgs::srv::StartExploration>::SharedPtr start;
    rclcpp::Client<go2_msgs::srv::StopExploration>::SharedPtr stop;
  };
  std::map<std::string, BehaviorClients> behavior_clients_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#ifndef STATE_MANAGER_NODE_NO_MAIN
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StateManager>());
  rclcpp::shutdown();
  return 0;
}
#endif
