// Copyright 2026 INF3995-102
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "go2_msgs/msg/exploration_status.hpp"
#include "go2_msgs/msg/safety_alert.hpp"
#include "go2_msgs/srv/follow_trajectory.hpp"
#include "go2_msgs/srv/return_home.hpp"
#include "go2_msgs/srv/self_identify.hpp"
#include "go2_msgs/srv/set_battery_threshold.hpp"
#include "go2_msgs/srv/set_geofence.hpp"
#include "go2_msgs/srv/start_mission.hpp"
#include "go2_msgs/srv/start_patrol.hpp"
#include "go2_msgs/srv/stop_mission.hpp"
#include "go2_nav/geofence.hpp"
#include "go2_state_manager/battery_monitor.hpp"
#include "go2_state_manager/constants.hpp"
#include "go2_state_manager/fall_detector.hpp"
#include "go2_state_manager/fallback_service.hpp"
#include "go2_state_manager/geofence_guard.hpp"
#include "go2_state_manager/geofence_policy.hpp"
#include "go2_state_manager/home_pose_tracker.hpp"
#include "go2_state_manager/identify_gesture.hpp"
#include "go2_state_manager/identify_gesture_player.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/mapping_pauser.hpp"
#include "go2_state_manager/mission_runner.hpp"
#include "go2_state_manager/patrol.hpp"
#include "go2_state_manager/pose_math.hpp"
#include "go2_state_manager/readiness_monitor.hpp"
#include "go2_state_manager/return_home.hpp"
#include "go2_state_manager/robot_base.hpp"
#include "go2_state_manager/ros_types.hpp"
#include "go2_state_manager/slope_detector.hpp"
#include "go2_state_manager/state_machine.hpp"
#include "go2_state_manager/trajectory_follower.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace go2_state_manager
{

class StateManager final : public rclcpp::Node, public IFallbackHandler
{
public:
  explicit StateManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  FallbackService & fallback_service() {return *fallback_service_;}
  const FallbackService & fallback_service() const {return *fallback_service_;}

STATE_MANAGER_INTERNALS:
  void declare_parameters();
  void create_interfaces();

  bool ready() const;
  bool execute_return_home(const std::string & reason) override;
  void execute_safe_stop(const std::string & reason) override;
  void report_communication_error(const std::string & reason) override;
  bool has_initial_pose() const override;
  bool is_ready() const override;
  uint8_t current_state() const override;
  void halt_motion();
  bool valid_robot(const std::string & requested_robot_id) const;
  std::string wrong_robot_message(const std::string & requested_robot_id) const;
  void on_leaving_state(uint8_t state, const std::string & reason);
  void publish_state(bool from_timer = false);
  void log_status(const RobotState & message, const std::optional<double> & home_distance);
  void nav_status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr message);

  void update_battery(bool from_timer);
  void stop_for_depleted_battery();
  void return_home_on_low_battery();
  bool is_battery_low() const;
  void set_battery_threshold_callback(
    const std::shared_ptr<go2_msgs::srv::SetBatteryThreshold::Request> request,
    std::shared_ptr<go2_msgs::srv::SetBatteryThreshold::Response> response);

  bool start_mission(const std::string & algorithm_id);
  bool can_recover_from_error() const;
  bool stop_mission();
  void start_mission_callback(
    const std::shared_ptr<go2_msgs::srv::StartMission::Request> request,
    std::shared_ptr<go2_msgs::srv::StartMission::Response> response);
  void stop_mission_callback(
    const std::shared_ptr<go2_msgs::srv::StopMission::Request> request,
    std::shared_ptr<go2_msgs::srv::StopMission::Response> response);
  void exploration_status_callback(const go2_msgs::msg::ExplorationStatus::SharedPtr message);

  bool return_home(
    const std::string & reason = "RTH command received, navigating to starting point");
  void return_home_callback(
    const std::shared_ptr<go2_msgs::srv::ReturnHome::Request> request,
    std::shared_ptr<go2_msgs::srv::ReturnHome::Response> response);

  std::string trajectory_refusal(const std::vector<geometry_msgs::msg::Point> & waypoints) const;
  bool follow_trajectory(const std::vector<geometry_msgs::msg::Point> & waypoints);
  void follow_trajectory_callback(
    const std::shared_ptr<go2_msgs::srv::FollowTrajectory::Request> request,
    std::shared_ptr<go2_msgs::srv::FollowTrajectory::Response> response);

  void apply_geofence(std::optional<go2_nav::Geofence> zone);
  bool can_reenter_geofence() const;
  void enter_geofence_if_outside();
  // While walking in: to the point the robots agree on now, once it has moved.
  void reaim_geofence_entry();
  void set_geofence_callback(
    const std::shared_ptr<go2_msgs::srv::SetGeofence::Request> request,
    std::shared_ptr<go2_msgs::srv::SetGeofence::Response> response);

  std::string patrol_refusal(const std::vector<geometry_msgs::msg::Point> & checkpoints) const;
  bool start_patrol(const std::vector<geometry_msgs::msg::Point> & checkpoints);
  void start_patrol_callback(
    const std::shared_ptr<go2_msgs::srv::StartPatrol::Request> request,
    std::shared_ptr<go2_msgs::srv::StartPatrol::Response> response);

  void self_identify_callback(
    const std::shared_ptr<go2_msgs::srv::SelfIdentify::Request> request,
    std::shared_ptr<go2_msgs::srv::SelfIdentify::Response> response);

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr message);

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr message);
  void report_fall(const Tilt & tilt);

  std::string robot_id_;
  NavClient nav_client_;
  BatteryMonitor battery_monitor_;
  HomePoseTracker home_tracker_;
  GeofencePolicy geofence_policy_;

  StateMachine state_machine_;
  std::unique_ptr<RobotBase> base_;
  std::unique_ptr<ReadinessMonitor> readiness_;
  std::unique_ptr<ReturnHome> return_home_;
  std::unique_ptr<MissionRunner> missions_;
  std::unique_ptr<GeofenceGuard> geofence_;
  std::unique_ptr<TrajectoryFollower> trajectory_;
  std::unique_ptr<Patrol> patrol_;
  std::unique_ptr<IdentifyGesturePlayer> identify_;
  std::unique_ptr<MappingPauser> mapping_;
  std::unique_ptr<FallbackService> fallback_service_;

  ReadinessMonitor::Config readiness_config_;
  ReturnHome::Config return_home_config_;
  TrajectoryFollower::Config trajectory_config_;
  Patrol::Config patrol_config_;
  double moving_speed_threshold_{defaults::MOVING_SPEED_THRESHOLD};
  SlopeDetector slope_detector_{SlopeThresholds{}};
  int consecutive_aborts_{0};
  std::map<std::string, uint8_t> goal_statuses_;
  bool ready_logged_{false};
  FallDetector fall_detector_;
  IdentifyGesture identify_gesture_;

  rclcpp::Publisher<RobotState>::SharedPtr publisher_;
  rclcpp::Publisher<go2_msgs::msg::SafetyAlert>::SharedPtr safety_alert_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<go2_msgs::msg::ExplorationStatus>::SharedPtr
    exploration_status_subscription_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_status_subscription_;
  rclcpp::Service<go2_msgs::srv::StartMission>::SharedPtr start_mission_service_;
  rclcpp::Service<go2_msgs::srv::StopMission>::SharedPtr stop_mission_service_;
  rclcpp::Service<go2_msgs::srv::SelfIdentify>::SharedPtr identify_service_;
  rclcpp::Service<go2_msgs::srv::SelfIdentify>::SharedPtr self_identify_service_;
  rclcpp::Service<go2_msgs::srv::ReturnHome>::SharedPtr return_home_service_;
  rclcpp::Service<go2_msgs::srv::ReturnHome>::SharedPtr direct_return_home_service_;
  rclcpp::Service<go2_msgs::srv::SetBatteryThreshold>::SharedPtr set_battery_threshold_service_;
  rclcpp::Service<go2_msgs::srv::SetBatteryThreshold>::SharedPtr
    direct_set_battery_threshold_service_;
  rclcpp::Service<go2_msgs::srv::FollowTrajectory>::SharedPtr follow_trajectory_service_;
  rclcpp::Service<go2_msgs::srv::SetGeofence>::SharedPtr set_geofence_service_;
  rclcpp::Service<go2_msgs::srv::StartPatrol>::SharedPtr start_patrol_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2_state_manager
