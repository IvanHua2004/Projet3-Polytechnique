#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "go2_msgs/msg/exploration_status.hpp"
#include "go2_msgs/msg/robot_state.hpp"
#include "go2_msgs/msg/trajectory_status.hpp"
#include "go2_msgs/srv/follow_trajectory.hpp"
#include "go2_msgs/srv/return_home.hpp"
#include "go2_msgs/srv/self_identify.hpp"
#include "go2_msgs/srv/start_exploration.hpp"
#include "go2_msgs/srv/start_mission.hpp"
#include "go2_msgs/srv/stop_exploration.hpp"
#include "go2_msgs/srv/stop_mission.hpp"
#include "go2_state_manager/fallback_service.hpp"
#include "go2_state_manager/identify_gesture.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using go2_state_manager::IdentifyGesture;
using go2_state_manager::identify_pose;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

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

class StateManager final : public rclcpp::Node, public go2_state_manager::IFallbackHandler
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
    lock_battery_percent_ = this->declare_parameter<bool>("lock_battery_percent", false);
    idle_drain_ = this->declare_parameter<double>("idle_drain_percent_per_second", 0.0138);
    moving_drain_ = this->declare_parameter<double>("moving_drain_percent_per_second", 0.0277);
    moving_speed_threshold_ = this->declare_parameter<double>("moving_speed_threshold", 0.02);
    odom_timeout_ = this->declare_parameter<double>("odom_timeout_seconds", 2.0);
    abort_limit_ = this->declare_parameter<int>("nav_abort_limit", 3);
    identify_gesture_.duration = this->declare_parameter<double>("identify_duration", 3.0);
    identify_gesture_.amplitude = this->declare_parameter<double>("identify_amplitude", 0.25);
    identify_gesture_.frequency = this->declare_parameter<double>("identify_frequency", 1.0);
    home_tolerance_ = this->declare_parameter<double>("home_tolerance", 1.0);
    home_frame_id_ = this->declare_parameter<std::string>("home_frame_id", "map");
    configured_home_ = this->declare_parameter<bool>("home_pose_configured", false);
    configured_home_x_ = this->declare_parameter<double>("home_x", 0.0);
    configured_home_y_ = this->declare_parameter<double>("home_y", 0.0);
    low_battery_threshold_ = this->declare_parameter<double>("low_battery_threshold", 30.0);
    max_rth_retries_ = this->declare_parameter<int>("max_rth_retries", 2);
    trajectory_abort_limit_ = this->declare_parameter<int>("trajectory_abort_limit", 1);
    // NOT_READY until this robot's Nav2 says it is active. Nav2 can abort its
    // own bringup and leave its servers up but inactive. robot.launch.py turns
    // this on when Nav2 runs.
    wait_for_nav2_ = this->declare_parameter<bool>("wait_for_nav2", false);

    // All names are relative on purpose. The launch namespace gives each
    // robot an independent state topic and independent input subscriptions.
    battery_percent_ = std::clamp(initial_battery_, 0.0, 100.0);
    publisher_ = this->create_publisher<go2_msgs::msg::RobotState>("state", 10);
    body_pose_publisher_ = this->create_publisher<geometry_msgs::msg::Pose>("body_pose", 10);
    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10, std::bind(&StateManager::odom_callback, this, std::placeholders::_1));
    nav_status_subscription_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
      "navigate_to_pose/_action/status", 10,
      std::bind(&StateManager::nav_status_callback, this, std::placeholders::_1));
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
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
    const std::string rth_service_name = "/" + robot_id_ + "/return_home";
    direct_return_home_service_ = create_service<go2_msgs::srv::ReturnHome>(
      rth_service_name,
      std::bind(&StateManager::return_home_callback, this,
        std::placeholders::_1, std::placeholders::_2));
    return_home_service_ = create_service<go2_msgs::srv::ReturnHome>(
      "mission_manager/return_home",
      std::bind(&StateManager::return_home_callback, this,
        std::placeholders::_1, std::placeholders::_2));
    follow_trajectory_service_ = create_service<go2_msgs::srv::FollowTrajectory>(
      "/" + robot_id_ + "/follow_trajectory",
      std::bind(&StateManager::follow_trajectory_callback, this,
        std::placeholders::_1, std::placeholders::_2));
    trajectory_status_publisher_ = create_publisher<go2_msgs::msg::TrajectoryStatus>(
      "/" + robot_id_ + "/trajectory_status", 10);

    fallback_service_ = std::make_unique<go2_state_manager::FallbackService>(*this, robot_id_, *this);

    // Navigation goal sending remains isolated from exploration coordination.
    // 500 ms is exactly 2 Hz, twice the requested minimum of 1 Hz.
    timer_ = this->create_wall_timer(
      500ms, [this]() {publish_state(true);});
    for (const auto & [algorithm_id, definition] : BEHAVIORS) {
      auto & clients = behavior_clients_[algorithm_id];
      clients.start = create_client<go2_msgs::srv::StartExploration>(definition.start_service);
      clients.stop = create_client<go2_msgs::srv::StopExploration>(definition.stop_service);
    }
    exploration_status_subscription_ = create_subscription<go2_msgs::msg::ExplorationStatus>(
      "exploration_status", 10,
      std::bind(&StateManager::exploration_status_callback, this, std::placeholders::_1));
    if (wait_for_nav2_) {
      nav2_active_client_ =
        create_client<std_srvs::srv::Trigger>("lifecycle_manager_navigation/is_active");
      nav2_timer_ = create_wall_timer(1s, std::bind(&StateManager::check_nav2_active, this));
    }
  }

private:
  bool ready() const
  {
    return (!wait_for_nav2_ || nav2_active_) &&
      (!fallback_service_ || !fallback_service_->is_robot_communication_lost());
  }

  // IFallbackHandler implementation
  bool execute_return_home(const std::string & reason) override
  {
    return return_home(reason);
  }

  void execute_safe_stop(const std::string & reason) override
  {
    perform_safe_stop(reason);
  }

  void report_communication_error(const std::string & reason) override
  {
    transition_to(go2_msgs::msg::RobotState::ERROR, reason);
  }

  bool has_initial_pose() const override
  {
    return has_initial_pose_;
  }

  bool is_ready() const override
  {
    return ready();
  }

  uint8_t current_state() const override
  {
    return state_;
  }

  void check_nav2_active()
  {
    // The lifecycle manager answers only once its bringup is over.
    // A ready NavigateToPose action server is the authoritative fallback when
    // the lifecycle manager service is unavailable or delayed.
    if (!nav2_active_ && nav_client_ && nav_client_->action_server_is_ready()) {
      nav2_active_ = true;
      nav2_timer_->cancel();
      RCLCPP_INFO(get_logger(), "Nav2 action server is active, the robot is ready");
      return;
    }
    if (nav2_check_pending_ && std::chrono::steady_clock::now() - nav2_check_sent_ > 30s) {
      nav2_active_client_->prune_pending_requests();
      nav2_check_pending_ = false;
    }
    if (nav2_active_ || nav2_check_pending_ || !nav2_active_client_->service_is_ready()) {
      return;
    }
    nav2_check_pending_ = true;
    nav2_check_sent_ = std::chrono::steady_clock::now();
    nav2_active_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>(),
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        nav2_check_pending_ = false;
        if (future.get()->success) {
          nav2_active_ = true;
          nav2_timer_->cancel();
          RCLCPP_INFO(get_logger(), "Nav2 is active, the robot is ready");
        }
      });
  }

  bool valid_robot(const std::string &requested_robot_id) const
  {
    return requested_robot_id.empty() || requested_robot_id == robot_id_;
  }

  void transition_to(uint8_t next_state, const std::string & reason = "")
  {
    if (state_ == next_state) {
      return;
    }

    if (state_ == go2_msgs::msg::RobotState::NAVIGATING &&
      trajectory_status_ == go2_msgs::msg::TrajectoryStatus::RUNNING)
    {
      abandon_trajectory(go2_msgs::msg::TrajectoryStatus::CANCELED, reason);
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

    if (fallback_service_ && !fallback_service_->can_start_mission()) {
      RCLCPP_WARN(
        get_logger(),
        "Cannot start mission: communication with robot is lost (odometry timeout)");
      return false;
    }

    if (battery_percent_ <= low_battery_threshold_) {
      RCLCPP_WARN(
        get_logger(),
        "Cannot start mission: battery level (%.1f%%) is at or below threshold (%.1f%%)",
        battery_percent_, low_battery_threshold_);
      return false;
    }
    if (!ready()) {
      RCLCPP_WARN(get_logger(), "Cannot start mission: Nav2 is not active yet");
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

    // Only record home pose if not yet recorded from odom (preserve original spawn position forever)
    if (!has_initial_pose_ && has_odom_) {
      home_pose_ = pose_;
      has_initial_pose_ = true;
      RCLCPP_INFO(
        get_logger(),
        "Recorded home pose at mission start: x=%.2f, y=%.2f, z=%.2f, frame='%s'",
        home_pose_.position.x, home_pose_.position.y, home_pose_.position.z,
        home_frame_id_.c_str());
    }

    auto request = std::make_shared<go2_msgs::srv::StartExploration::Request>();
    request->robot_id = robot_id_;
    active_algorithm_ = algorithm_id;
    mission_distance_ = 0.0;
    mission_start_pending_ = true;
    if (fallback_service_) {
      fallback_service_->notify_mission_started();
    }
    transition_to(go2_msgs::msg::RobotState::STARTING, "Mission start requested for " + algorithm_id);
    behavior->second.start->async_send_request(
      request,
      [this](rclcpp::Client<go2_msgs::srv::StartExploration>::SharedFuture future) {
        mission_start_pending_ = false;
        const auto response = future.get();
        if (state_ != go2_msgs::msg::RobotState::STARTING) {
          return;
        }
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
    if (fallback_service_) {
      fallback_service_->notify_mission_stopped();
    }
    if (mission_start_pending_ || mission_stop_pending_) {
      return false;
    }

    if (state_ == go2_msgs::msg::RobotState::IDENTIFYING) {
      stop_identify(go2_msgs::msg::RobotState::IDLE);
      return true;
    }

    if (state_ == go2_msgs::msg::RobotState::NAVIGATING) {
      end_trajectory(go2_msgs::msg::TrajectoryStatus::CANCELED, "Trajectory cancelled");
      return true;
    }

    if (state_ == go2_msgs::msg::RobotState::IDLE &&
      trajectory_status_ == go2_msgs::msg::TrajectoryStatus::BLOCKED)
    {
      clear_trajectory();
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
          stop_robot();
          if (response->success) {
            transition_to(go2_msgs::msg::RobotState::IDLE);
          } else {
            RCLCPP_ERROR(get_logger(), "Exploration rejected stop: %s", response->message.c_str());
            transition_to(go2_msgs::msg::RobotState::IDLE, "Exploration rejected stop: " + response->message);
          }
        });
      return true;
    }
    if (rth_retry_timer_) {
      rth_retry_timer_->cancel();
      rth_retry_timer_.reset();
    }
    rth_retry_count_ = 0;
    if (rth_goal_handle_ && nav_client_) {
      nav_client_->async_cancel_goal(rth_goal_handle_);
      rth_goal_handle_.reset();
    }
    rth_goal_id_.clear();
    navigation_active_ = false;
    active_algorithm_.clear();
    stop_robot();
    transition_to(go2_msgs::msg::RobotState::IDLE);
    return true;
  }

  void stop_robot()
  {
    geometry_msgs::msg::Twist zero_twist;
    cmd_vel_publisher_->publish(zero_twist);

    geometry_msgs::msg::Pose neutral;
    neutral.orientation.w = 1.0;
    body_pose_publisher_->publish(neutral);
  }

  void stop_for_depleted_battery()
  {
    if (battery_depleted_) {
      return;
    }
    battery_depleted_ = true;
    navigation_active_ = false;
    if (rth_retry_timer_) {
      rth_retry_timer_->cancel();
      rth_retry_timer_.reset();
    }
    if (rth_goal_handle_ && nav_client_) {
      nav_client_->async_cancel_goal(rth_goal_handle_);
      rth_goal_handle_.reset();
    }
    if (!active_algorithm_.empty()) {
      const auto behavior = behavior_clients_.find(active_algorithm_);
      active_algorithm_.clear();
      if (behavior != behavior_clients_.end() && behavior->second.stop->service_is_ready()) {
        auto request = std::make_shared<go2_msgs::srv::StopExploration::Request>();
        request->robot_id = robot_id_;
        behavior->second.stop->async_send_request(request);
      }
    }
    stop_robot();
    transition_to(
      go2_msgs::msg::RobotState::IDLE,
      "Battery depleted; mission stopped and robot halted");
    RCLCPP_WARN(get_logger(), "Battery depleted; cancelling navigation and holding zero velocity");
  }

  void complete_return_home()
  {
    if (state_ != go2_msgs::msg::RobotState::RETURNING) {
      return;
    }
    if (fallback_service_) {
      fallback_service_->notify_return_home_finished();
    }
    if (rth_retry_timer_) {
      rth_retry_timer_->cancel();
      rth_retry_timer_.reset();
    }
    rth_retry_count_ = 0;
    navigation_active_ = false;
    if (rth_goal_handle_ && nav_client_) {
      nav_client_->async_cancel_goal(rth_goal_handle_);
      rth_goal_handle_.reset();
    }
    rth_goal_id_.clear();
    stop_robot();
    transition_to(
      go2_msgs::msg::RobotState::IDLE,
      "Returned to starting point (within 1m) and immobilized in stable posture");
  }

  void abort_return_home(const std::string & reason)
  {
    if (state_ != go2_msgs::msg::RobotState::RETURNING) {
      return;
    }
    if (fallback_service_) {
      fallback_service_->notify_return_home_finished();
    }
    if (rth_retry_timer_) {
      rth_retry_timer_->cancel();
      rth_retry_timer_.reset();
    }
    rth_retry_count_ = 0;
    navigation_active_ = false;
    if (rth_goal_handle_ && nav_client_) {
      nav_client_->async_cancel_goal(rth_goal_handle_);
      rth_goal_handle_.reset();
    }
    rth_goal_id_.clear();
    stop_robot();
    transition_to(go2_msgs::msg::RobotState::ERROR, reason);
  }

  void perform_safe_stop(const std::string & reason)
  {
    navigation_active_ = false;

    if (rth_retry_timer_) {
      rth_retry_timer_->cancel();
      rth_retry_timer_.reset();
    }
    rth_retry_count_ = 0;
    if (rth_goal_handle_ && nav_client_) {
      nav_client_->async_cancel_goal(rth_goal_handle_);
      rth_goal_handle_.reset();
    }
    rth_goal_id_.clear();

    if (trajectory_goal_handle_ && nav_client_) {
      nav_client_->async_cancel_goal(trajectory_goal_handle_);
      trajectory_goal_handle_.reset();
    }

    if (!active_algorithm_.empty()) {
      const auto behavior = behavior_clients_.find(active_algorithm_);
      active_algorithm_.clear();
      if (behavior != behavior_clients_.end() && behavior->second.stop->service_is_ready()) {
        auto request = std::make_shared<go2_msgs::srv::StopExploration::Request>();
        request->robot_id = robot_id_;
        behavior->second.stop->async_send_request(request);
      }
    }

    stop_robot();
    transition_to(go2_msgs::msg::RobotState::IDLE, reason);
  }

  double distance_to_home() const
  {
    const double current_x = configured_home_ ?
      configured_home_x_ + pose_.position.x - initial_odom_pose_.position.x :
      pose_.position.x;
    const double current_y = configured_home_ ?
      configured_home_y_ + pose_.position.y - initial_odom_pose_.position.y :
      pose_.position.y;
    return std::hypot(
      current_x - home_pose_.position.x,
      current_y - home_pose_.position.y);
  }

  double current_home_frame_x() const
  {
    return configured_home_ ?
      configured_home_x_ + pose_.position.x - initial_odom_pose_.position.x :
      pose_.position.x;
  }

  double current_home_frame_y() const
  {
    return configured_home_ ?
      configured_home_y_ + pose_.position.y - initial_odom_pose_.position.y :
      pose_.position.y;
  }

  bool return_home(
    const std::string & reason = "RTH command received, navigating to starting point")
  {
    if (state_ == go2_msgs::msg::RobotState::ERROR ||
      state_ == go2_msgs::msg::RobotState::RETURNING ||
      !has_initial_pose_ || !ready())
    {
      return false;
    }

    if (state_ != go2_msgs::msg::RobotState::IDLE &&
      state_ != go2_msgs::msg::RobotState::EXPLORING &&
      state_ != go2_msgs::msg::RobotState::NAVIGATING)
    {
      return false;
    }

    if (rth_retry_timer_) {
      rth_retry_timer_->cancel();
      rth_retry_timer_.reset();
    }
    rth_retry_count_ = 0;
    rth_abort_count_ = 0;

    if (rth_goal_handle_ && nav_client_) {
      nav_client_->async_cancel_goal(rth_goal_handle_);
      rth_goal_handle_.reset();
    }
    rth_goal_id_.clear();

    transition_to(
      go2_msgs::msg::RobotState::RETURNING,
      reason);

    // Await response of StopExploration before dispatching return home goal to avoid Nav2 race conditions
    if (!active_algorithm_.empty()) {
      const auto behavior = behavior_clients_.find(active_algorithm_);
      active_algorithm_.clear();
      if (behavior != behavior_clients_.end() && behavior->second.stop->service_is_ready()) {
        auto request = std::make_shared<go2_msgs::srv::StopExploration::Request>();
        request->robot_id = robot_id_;
        behavior->second.stop->async_send_request(
          request,
          [this](rclcpp::Client<go2_msgs::srv::StopExploration>::SharedFuture future) {
            (void)future;
            if (state_ == go2_msgs::msg::RobotState::RETURNING) {
              // Give Nav2 and controller_server time to cleanly halt the previous goal
              rth_retry_timer_ = this->create_wall_timer(
                600ms,
                [this]() {
                  if (rth_retry_timer_) {
                    rth_retry_timer_->cancel();
                    rth_retry_timer_.reset();
                  }
                  if (state_ == go2_msgs::msg::RobotState::RETURNING) {
                    send_return_home_goal();
                    navigation_active_ = true;
                  }
                });
            }
          });
        return true;
      }
    }

    send_return_home_goal();
    navigation_active_ = true;
    return true;
  }

  void send_return_home_goal()
  {
    if (!nav_client_) {
      return;
    }

    NavigateToPose::Goal goal;
    goal.pose.header.stamp = rclcpp::Time(0);
    goal.pose.header.frame_id = home_frame_id_.empty() ? "map" : home_frame_id_;
    goal.pose.pose = home_pose_;
    if (goal.pose.pose.orientation.w == 0.0 &&
      goal.pose.pose.orientation.x == 0.0 &&
      goal.pose.pose.orientation.y == 0.0 &&
      goal.pose.pose.orientation.z == 0.0)
    {
      goal.pose.pose.orientation.w = 1.0;
    }

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback =
      std::bind(&StateManager::rth_goal_response_callback, this, std::placeholders::_1);
    options.result_callback =
      std::bind(&StateManager::rth_result_callback, this, std::placeholders::_1);

    nav_client_->async_send_goal(goal, options);
  }

  void rth_goal_response_callback(GoalHandleNavigateToPose::SharedPtr goal_handle)
  {
    if (!goal_handle) {
      RCLCPP_WARN(get_logger(), "Nav2 rejected the return-home goal.");
      if (state_ != go2_msgs::msg::RobotState::RETURNING) {
        return;
      }
      if (rth_retry_count_ < max_rth_retries_) {
        ++rth_retry_count_;
        RCLCPP_INFO(
          get_logger(),
          "Retrying return-home goal (%d/%d)...",
          rth_retry_count_, max_rth_retries_);
        rth_retry_timer_ = this->create_wall_timer(
          500ms,
          [this]() {
            if (rth_retry_timer_) {
              rth_retry_timer_->cancel();
              rth_retry_timer_.reset();
            }
            if (state_ == go2_msgs::msg::RobotState::RETURNING) {
              send_return_home_goal();
            }
          });
      } else {
        RCLCPP_ERROR(
          get_logger(),
          "Nav2 rejected return-home goal after %d retries. Transitioning to ERROR.",
          max_rth_retries_);
        abort_return_home("Nav2 rejected return-home goal");
      }
      return;
    }
    RCLCPP_INFO(get_logger(), "Nav2 accepted the return-home goal.");
    rth_retry_count_ = 0;
    rth_goal_handle_ = goal_handle;
    const auto & uuid = goal_handle->get_goal_id();
    rth_goal_id_ = std::string(reinterpret_cast<const char *>(uuid.data()), 16);
  }

  void rth_result_callback(const GoalHandleNavigateToPose::WrappedResult & result)
  {
    rth_goal_handle_.reset();
    if (state_ != go2_msgs::msg::RobotState::RETURNING) {
      return;
    }

    const double dist = distance_to_home();
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED || dist <= home_tolerance_) {
      RCLCPP_INFO(
        get_logger(),
        "Return-to-home navigation succeeded (dist=%.2f <= %.2f).",
        dist, home_tolerance_);
      complete_return_home();
    } else if (result.code == rclcpp_action::ResultCode::ABORTED &&
      rth_abort_count_ < abort_limit_)
    {
      // Nav2 also aborts on a passing hiccup, such as a late transform under load.
      ++rth_abort_count_;
      RCLCPP_WARN(
        get_logger(),
        "Return-home navigation aborted (dist=%.2f), sending it again (%d/%d).",
        dist, rth_abort_count_, abort_limit_);
      send_return_home_goal();
    } else {
      RCLCPP_WARN(
        get_logger(),
        "Return-home navigation ended with code %d (dist=%.2f > %.2f). Transitioning to ERROR.",
        static_cast<int>(result.code), dist, home_tolerance_);
      abort_return_home(
        "Return-to-home navigation failed before reaching starting point (dist=" +
        std::to_string(dist) + "m > tolerance " + std::to_string(home_tolerance_) + "m)");
    }
  }

  std::string trajectory_refusal(const std::vector<geometry_msgs::msg::Point> & waypoints) const
  {
    if (waypoints.empty()) {
      return "The trajectory has no waypoint";
    }
    for (const auto & waypoint : waypoints) {
      if (!std::isfinite(waypoint.x) || !std::isfinite(waypoint.y)) {
        return "Waypoints must have finite coordinates";
      }
    }
    if (state_ == go2_msgs::msg::RobotState::ERROR) {
      return "Robot is in error";
    }
    if (!ready()) {
      return "The robot is not ready: its Nav2 is not active yet";
    }
    if (state_ != go2_msgs::msg::RobotState::IDLE || mission_start_pending_ ||
      mission_stop_pending_)
    {
      return "The robot is busy";
    }
    if (battery_percent_ <= low_battery_threshold_) {
      return "Battery too low to follow a trajectory";
    }
    if (!nav_client_ || !nav_client_->action_server_is_ready()) {
      return "Nav2 is not available";
    }
    return "";
  }

  bool follow_trajectory(const std::vector<geometry_msgs::msg::Point> & waypoints)
  {
    if (!trajectory_refusal(waypoints).empty()) {
      return false;
    }
    trajectory_ = waypoints;
    trajectory_index_ = 0;
    trajectory_abort_count_ = 0;
    trajectory_status_ = go2_msgs::msg::TrajectoryStatus::RUNNING;
    trajectory_message_ = "Driving to waypoint 1";
    transition_to(
      go2_msgs::msg::RobotState::NAVIGATING,
      "Manual trajectory of " + std::to_string(trajectory_.size()) + " waypoint(s)");
    navigation_active_ = true;
    send_trajectory_goal();
    publish_trajectory_status();
    return true;
  }

  void send_trajectory_goal()
  {
    NavigateToPose::Goal goal;
    goal.pose.header.stamp = rclcpp::Time(0);
    goal.pose.header.frame_id = "map";
    goal.pose.pose.position = trajectory_.at(trajectory_index_);
    goal.pose.pose.position.z = 0.0;
    goal.pose.pose.orientation.w = 1.0;

    const auto sequence = ++trajectory_goal_sequence_;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback =
      [this, sequence](GoalHandleNavigateToPose::SharedPtr goal_handle) {
        if (sequence != trajectory_goal_sequence_) {
          if (goal_handle) {
            nav_client_->async_cancel_goal(goal_handle);
          }
          return;
        }
        if (!goal_handle) {
          end_trajectory(
            go2_msgs::msg::TrajectoryStatus::BLOCKED,
            "Nav2 rejected waypoint " + std::to_string(trajectory_index_ + 1));
          return;
        }
        trajectory_goal_handle_ = goal_handle;
      };
    options.result_callback =
      [this, sequence](const GoalHandleNavigateToPose::WrappedResult & result) {
        if (sequence != trajectory_goal_sequence_) {
          return;
        }
        trajectory_result(result.code);
      };
    nav_client_->async_send_goal(goal, options);
  }

  void trajectory_result(rclcpp_action::ResultCode code)
  {
    trajectory_goal_handle_.reset();
    if (state_ != go2_msgs::msg::RobotState::NAVIGATING) {
      return;
    }
    if (code == rclcpp_action::ResultCode::SUCCEEDED) {
      advance_trajectory();
    } else if (code == rclcpp_action::ResultCode::ABORTED &&
      trajectory_abort_count_ < trajectory_abort_limit_)
    {
      ++trajectory_abort_count_;
      RCLCPP_WARN(
        get_logger(), "Waypoint %zu aborted, sending it again (%d/%d)",
        trajectory_index_ + 1, trajectory_abort_count_, trajectory_abort_limit_);
      send_trajectory_goal();
    } else if (code == rclcpp_action::ResultCode::CANCELED) {
      end_trajectory(
        go2_msgs::msg::TrajectoryStatus::CANCELED,
        "Navigation to waypoint " + std::to_string(trajectory_index_ + 1) + " was cancelled");
    } else {
      end_trajectory(
        go2_msgs::msg::TrajectoryStatus::BLOCKED,
        "Waypoint " + std::to_string(trajectory_index_ + 1) + " cannot be reached");
    }
  }

  void advance_trajectory()
  {
    ++trajectory_index_;
    trajectory_abort_count_ = 0;
    if (trajectory_index_ >= trajectory_.size()) {
      trajectory_index_ = trajectory_.size() - 1;
      end_trajectory(go2_msgs::msg::TrajectoryStatus::SUCCEEDED, "Trajectory completed");
      return;
    }
    trajectory_message_ = "Driving to waypoint " + std::to_string(trajectory_index_ + 1);
    send_trajectory_goal();
    publish_trajectory_status();
  }

  void abandon_trajectory(uint8_t status, const std::string & message)
  {
    ++trajectory_goal_sequence_;
    if (trajectory_goal_handle_ && nav_client_) {
      nav_client_->async_cancel_goal(trajectory_goal_handle_);
    }
    trajectory_goal_handle_.reset();
    trajectory_status_ = status;
    trajectory_message_ = message;
    if (status == go2_msgs::msg::TrajectoryStatus::BLOCKED) {
      RCLCPP_WARN(get_logger(), "Trajectory blocked: %s", message.c_str());
    }
    publish_trajectory_status();
  }

  void end_trajectory(uint8_t status, const std::string & message)
  {
    abandon_trajectory(status, message);
    navigation_active_ = false;
    stop_robot();
    transition_to(go2_msgs::msg::RobotState::IDLE, message);
  }

  void clear_trajectory()
  {
    trajectory_.clear();
    trajectory_index_ = 0;
    trajectory_abort_count_ = 0;
    trajectory_status_ = go2_msgs::msg::TrajectoryStatus::IDLE;
    trajectory_message_.clear();
    stop_robot();
    publish_trajectory_status();
  }

  void publish_trajectory_status()
  {
    go2_msgs::msg::TrajectoryStatus message;
    message.robot_id = robot_id_;
    message.status = trajectory_status_;
    message.current_waypoint = static_cast<uint32_t>(trajectory_index_);
    message.waypoint_count = static_cast<uint32_t>(trajectory_.size());
    message.waypoints = trajectory_;
    message.message = trajectory_message_;
    trajectory_status_publisher_->publish(message);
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
    if (!valid_robot(request->robot_id)) {
      response->success = false;
      response->message = "This is robot '" + robot_id_ + "', not '" + request->robot_id + "'";
      return;
    }
    if (fallback_service_ && !fallback_service_->can_start_mission()) {
      response->success = false;
      response->message = "Cannot start mission: communication with robot is lost (odometry timeout)";
      return;
    }
    if (battery_percent_ <= low_battery_threshold_) {
      response->success = false;
      response->message = "Battery too low to start mission";
      return;
    }
    if (!ready()) {
      response->success = false;
      response->message = "The robot is not ready: its Nav2 is not active yet";
      return;
    }
    const std::string algorithm_id =
      request->algorithm_id.empty() ? DEFAULT_BEHAVIOR : request->algorithm_id;
    response->success = start_mission(algorithm_id);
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
    if (!valid_robot(request->robot_id)) {
      response->success = false;
      response->message = "This is robot '" + robot_id_ + "', not '" + request->robot_id + "'";
      return;
    }
    if (!has_initial_pose_) {
      response->success = false;
      response->message = "No initial pose recorded from /odom yet";
      return;
    }
    response->success = return_home();
    response->message = response->success ? "Return-home started" : "Return-home rejected";
  }

  void follow_trajectory_callback(
    const std::shared_ptr<go2_msgs::srv::FollowTrajectory::Request> request,
    std::shared_ptr<go2_msgs::srv::FollowTrajectory::Response> response)
  {
    if (!valid_robot(request->robot_id)) {
      response->success = false;
      response->message = "This is robot '" + robot_id_ + "', not '" + request->robot_id + "'";
      return;
    }
    response->message = trajectory_refusal(request->waypoints);
    response->success = response->message.empty() && follow_trajectory(request->waypoints);
    if (response->success) {
      response->message = "Following " + std::to_string(request->waypoints.size()) +
        " waypoint(s)";
    }
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    const auto & position = message->pose.pose.position;
    const double speed = std::hypot(message->twist.twist.linear.x, message->twist.twist.linear.y);
    if (has_odom_ && speed > moving_speed_threshold_ &&
      (state_ == go2_msgs::msg::RobotState::EXPLORING ||
      state_ == go2_msgs::msg::RobotState::RETURNING))
    {
      mission_distance_ +=
        std::hypot(position.x - pose_.position.x, position.y - pose_.position.y);
    }
    pose_ = message->pose.pose;
    linear_speed_ = speed;
    angular_speed_ = std::abs(message->twist.twist.angular.z);
    last_odom_ = this->get_clock()->now();
    has_odom_ = true;
    if (fallback_service_) {
      fallback_service_->record_odometry(last_odom_);
    }

    // Record the initial pose (/odom) when the state machine starts
    if (!has_initial_pose_) {
      initial_odom_pose_ = message->pose.pose;
      if (configured_home_) {
        home_pose_.position.x = configured_home_x_;
        home_pose_.position.y = configured_home_y_;
        home_pose_.position.z = message->pose.pose.position.z;
        home_pose_.orientation = message->pose.pose.orientation;
      } else {
        home_pose_ = message->pose.pose;
      }
      // Do not overwrite home_frame_id_ with local odom frame; keep the global map frame
      if (home_frame_id_.empty() || (!message->header.frame_id.empty() &&
        message->header.frame_id.find("odom") == std::string::npos))
      {
        home_frame_id_ = message->header.frame_id;
      }
      has_initial_pose_ = true;
      RCLCPP_INFO(
        get_logger(),
        "Recorded initial pose: x=%.2f, y=%.2f, z=%.2f, frame='%s'",
        home_pose_.position.x, home_pose_.position.y, home_pose_.position.z,
        home_frame_id_.c_str());
    }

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
      return;
    }

    // Check if robot has returned to starting point (within tolerance) and stopped
    if (state_ == go2_msgs::msg::RobotState::RETURNING && navigation_active_) {
      const double dist = distance_to_home();
      const bool stopped = linear_speed_ <= moving_speed_threshold_ &&
        angular_speed_ <= moving_speed_threshold_;
      if (dist <= home_tolerance_ && stopped) {
        complete_return_home();
      }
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
        if (state_ == go2_msgs::msg::RobotState::RETURNING) {
          if (!rth_goal_id_.empty() && goal_id == rth_goal_id_) {
            consecutive_aborts_ = 0;
            complete_return_home();
          }
        } else {
          consecutive_aborts_ = 0;
        }
      }
      goal_statuses_[goal_id] = status.status;
    }
  }

  void publish_state(bool from_timer = false)
  {
    // Use elapsed time instead of subtracting a fixed amount per callback so
    // battery drain remains correct if the executor is delayed.
    if (!lock_battery_percent_ && !(from_timer && !has_odom_)) {
      const auto now_steady = std::chrono::steady_clock::now();
      const double elapsed = std::chrono::duration<double>(now_steady - last_update_).count();
      last_update_ = now_steady;
      // Angular motion counts as movement too: rotations consume more power
      // even when the planar linear velocity is near zero.
      const bool moving = linear_speed_ > moving_speed_threshold_ ||
        angular_speed_ > moving_speed_threshold_;
      const double drain_rate = moving ? moving_drain_ : idle_drain_;
      const double discharged = drain_rate * elapsed;
      battery_percent_ = std::max(0.0, battery_percent_ - discharged);
      total_discharged_percent_ += discharged;
    } else {
      battery_percent_ = std::clamp(initial_battery_, 0.0, 100.0);
    }

    if (battery_percent_ <= 0.0) {
      battery_percent_ = 0.0;
      stop_for_depleted_battery();
    } else if (battery_depleted_) {
      stop_robot();
    }

    // Automatic triggering of the RTH action when the threshold (30% by default) is crossed
    if ((state_ == go2_msgs::msg::RobotState::EXPLORING ||
      state_ == go2_msgs::msg::RobotState::NAVIGATING) &&
      battery_percent_ <= low_battery_threshold_)
    {
      RCLCPP_WARN(
        get_logger(),
        "Battery level (%.1f%%) hit threshold (%.1f%%). Triggering automatic Return-to-Home.",
        battery_percent_, low_battery_threshold_);
      return_home();
    }

    if (state_ == go2_msgs::msg::RobotState::RETURNING) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Returning home: dist=%.2fm (current: x=%.2f, y=%.2f -> home: x=%.2f, y=%.2f)",
        distance_to_home(), current_home_frame_x(), current_home_frame_y(),
        home_pose_.position.x, home_pose_.position.y);
    }

    if (!ready_logged_ && has_odom_ && nav_client_ &&
      nav_client_->action_server_is_ready())
    {
      ready_logged_ = true;
      RCLCPP_INFO(
        get_logger(),
        "[%s] All set, ready to explore!",
        robot_id_.c_str());
    }

    // Publish every timer tick, even when no field changed, so consumers can
    // use the topic frequency itself as a liveness signal.
    go2_msgs::msg::RobotState message;
    message.robot_id = robot_id_;
    message.state = state_ == go2_msgs::msg::RobotState::IDLE && !ready() ?
      go2_msgs::msg::RobotState::NOT_READY : state_;
    message.battery_percent = static_cast<float>(battery_percent_);
    message.pose = pose_;
    message.mission_distance = static_cast<float>(mission_distance_);
    message.distance_to_home = static_cast<float>(has_initial_pose_ ? distance_to_home() : 0.0);
    publisher_->publish(message);
    if (from_timer) {
      publish_trajectory_status();
      if (fallback_service_) {
        fallback_service_->check_health();
      }
    }
  }

  std::string robot_id_;
  double initial_battery_{100.0};
  bool lock_battery_percent_{false};
  double battery_percent_{100.0};
  bool battery_depleted_{false};
  double low_battery_threshold_{30.0};
  double total_discharged_percent_{0.0};
  double idle_drain_{0.0138};
  double moving_drain_{0.0277};
  double moving_speed_threshold_{0.02};
  double odom_timeout_{2.0};
  int abort_limit_{3};
  double linear_speed_{0.0};
  double angular_speed_{0.0};
  double mission_distance_{0.0};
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
  geometry_msgs::msg::Pose initial_odom_pose_;
  double home_tolerance_{1.0};
  std::string home_frame_id_{"map"};
  bool configured_home_{false};
  double configured_home_x_{0.0};
  double configured_home_y_{0.0};
  bool has_initial_pose_{false};
  bool ready_logged_{false};
  bool wait_for_nav2_{false};
  bool nav2_active_{false};
  bool nav2_check_pending_{false};
  std::chrono::steady_clock::time_point nav2_check_sent_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav2_active_client_;
  rclcpp::TimerBase::SharedPtr nav2_timer_;
  std::string rth_goal_id_;
  GoalHandleNavigateToPose::SharedPtr rth_goal_handle_;
  int max_rth_retries_{2};
  int rth_retry_count_{0};
  int rth_abort_count_{0};
  rclcpp::TimerBase::SharedPtr rth_retry_timer_;
  std::vector<geometry_msgs::msg::Point> trajectory_;
  std::size_t trajectory_index_{0};
  uint8_t trajectory_status_{go2_msgs::msg::TrajectoryStatus::IDLE};
  std::string trajectory_message_;
  int trajectory_abort_limit_{1};
  int trajectory_abort_count_{0};
  uint64_t trajectory_goal_sequence_{0};
  GoalHandleNavigateToPose::SharedPtr trajectory_goal_handle_;
  rclcpp::Service<go2_msgs::srv::FollowTrajectory>::SharedPtr follow_trajectory_service_;
  rclcpp::Publisher<go2_msgs::msg::TrajectoryStatus>::SharedPtr trajectory_status_publisher_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::Service<go2_msgs::srv::ReturnHome>::SharedPtr direct_return_home_service_;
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
  std::unique_ptr<go2_state_manager::FallbackService> fallback_service_;

public:
  go2_state_manager::FallbackService & fallback_service() { return *fallback_service_; }
  const go2_state_manager::FallbackService & fallback_service() const { return *fallback_service_; }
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
