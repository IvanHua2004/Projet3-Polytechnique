// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "go2_state_manager/constants.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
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
  void on_raw_odometry();
  void on_imu();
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
  static bool sim_clock_started(const rclcpp::Time & now);
  bool raw_odom_timed_out(const rclcpp::Time & now) const;
  bool imu_timed_out(const rclcpp::Time & now) const;
  void restore_robot_communication_if_healthy(const rclcpp::Time & now);
  void handle_trigger_fallback_service(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  rclcpp::Node & node_;
  std::string robot_id_;
  IFallbackHandler & handler_;

  double heartbeat_timeout_{defaults::HEARTBEAT_TIMEOUT_SECONDS};
  double odom_timeout_{defaults::ODOM_TIMEOUT_SECONDS};
  std::string fallback_behavior_{defaults::FALLBACK_BEHAVIOR};
  bool enable_heartbeat_check_{defaults::ENABLE_HEARTBEAT_CHECK};

  // On the node clock, not steady_clock: in simulation that is the sim time, so a Gazebo
  // stall that freezes the sensors also freezes the clock and is not taken for a lost
  // robot. Without use_sim_time (the real robot) the node clock is the system time.
  bool has_raw_odom_{false};
  rclcpp::Time last_raw_odom_{0, 0, RCL_ROS_TIME};
  bool has_imu_{false};
  rclcpp::Time last_imu_{0, 0, RCL_ROS_TIME};
  bool robot_communication_lost_{false};

  bool heartbeat_received_{false};
  std::chrono::steady_clock::time_point last_heartbeat_;
  bool ground_station_lost_{false};
  bool fallback_in_progress_{false};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr raw_odom_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_subscription_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr direct_heartbeat_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_fallback_service_;
};

}  // namespace go2_state_manager
