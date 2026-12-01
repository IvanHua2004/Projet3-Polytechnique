// Copyright 2026 INF3995-102
#ifndef GO2_STATE_MANAGER__FALLBACK_SERVICE_HPP_
#define GO2_STATE_MANAGER__FALLBACK_SERVICE_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"

#ifndef STATE_MANAGER_INTERNALS
#define STATE_MANAGER_INTERNALS private
#endif

namespace go2_state_manager
{

/**
 * @brief Interface providing the callbacks required by FallbackService to interact
 * with the robot's state machine, respecting the Single Responsibility Principle.
 */
class IFallbackHandler
{
public:
  virtual ~IFallbackHandler() = default;
  virtual bool execute_return_home(const std::string & reason) = 0;
  virtual void execute_safe_stop(const std::string & reason) = 0;
  virtual void report_communication_error(const std::string & reason) = 0;
  virtual bool has_initial_pose() const = 0;
  virtual bool is_ready() const = 0;
  virtual uint8_t current_state() const = 0;
};

/**
 * @brief Service responsible for monitoring communication links (Ground Station and Robot platform)
 * and triggering the appropriate fallback behavior upon communication loss.
 */
class FallbackService
{
public:
  FallbackService(
    rclcpp::Node & node,
    const std::string & robot_id,
    IFallbackHandler & handler);

  void on_heartbeat();
  void record_odometry(const rclcpp::Time & odom_time);
  void notify_mission_started();
  void notify_mission_stopped();
  void notify_return_home_finished();

  bool can_start_mission() const;
  bool is_robot_communication_lost() const;
  bool is_ground_station_lost() const;
  bool is_fallback_in_progress() const;

  void check_health();
  void trigger_fallback(const std::string & trigger_cause);
  void trigger_safe_stop(const std::string & reason);

  void set_heartbeat_timeout(double seconds);
  void set_odom_timeout(double seconds);
  void set_fallback_behavior(const std::string & behavior);
  void set_enable_heartbeat_check(bool enable);

  double heartbeat_timeout() const;
  double odom_timeout() const;
  const std::string & fallback_behavior() const;
  bool enable_heartbeat_check() const;

STATE_MANAGER_INTERNALS:
  void handle_trigger_fallback_service(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  rclcpp::Node & node_;
  std::string robot_id_;
  IFallbackHandler & handler_;

  double heartbeat_timeout_{3.0};
  double odom_timeout_{2.0};
  std::string fallback_behavior_{"return_to_base"};
  bool enable_heartbeat_check_{true};

  bool has_odom_{false};
  rclcpp::Time last_odom_;
  bool robot_communication_lost_{false};

  bool heartbeat_received_{false};
  std::chrono::steady_clock::time_point last_heartbeat_;
  bool ground_station_lost_{false};
  bool fallback_in_progress_{false};

  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_subscription_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr direct_heartbeat_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_fallback_service_;
};

}  // namespace go2_state_manager

#endif  // GO2_STATE_MANAGER__FALLBACK_SERVICE_HPP_
