// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "go2_msgs/msg/exploration_status.hpp"
#include "go2_msgs/msg/patrol_snapshot.hpp"
#include "go2_msgs/msg/robot_state.hpp"
#include "go2_msgs/msg/safety_alert.hpp"
#include "go2_msgs/msg/trajectory_status.hpp"
#include "go2_msgs/srv/follow_trajectory.hpp"
#include "go2_msgs/srv/return_home.hpp"
#include "go2_msgs/srv/self_identify.hpp"
#include "go2_msgs/srv/set_battery_threshold.hpp"
#include "go2_msgs/srv/set_geofence.hpp"
#include "go2_msgs/srv/start_patrol.hpp"
#include "go2_msgs/srv/start_exploration.hpp"
#include "go2_msgs/srv/start_mission.hpp"
#include "go2_msgs/srv/stop_exploration.hpp"
#include "go2_msgs/srv/stop_mission.hpp"
#include "go2_nav/geofence.hpp"
#include "go2_nav/map_reach.hpp"
#include "go2_nav/robot_frames.hpp"
#include "go2_state_manager/battery_model.hpp"
#include "go2_state_manager/constants.hpp"
#include "go2_state_manager/fallback_service.hpp"
#include "go2_state_manager/identify_gesture.hpp"
#include "go2_state_manager/pose_math.hpp"
#include "go2_state_manager/slope_detector.hpp"
#include "go2_state_manager/progress.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "slam_toolbox/srv/pause.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#ifndef STATE_MANAGER_INTERNALS
#define STATE_MANAGER_INTERNALS private
#endif

namespace go2_state_manager
{

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using RobotState = go2_msgs::msg::RobotState;
using TrajectoryStatus = go2_msgs::msg::TrajectoryStatus;
using PatrolSnapshot = go2_msgs::msg::PatrolSnapshot;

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
  void perform_safe_stop(const std::string & reason);
  void check_nav2_active();
  void restart_nav2_if_still_inactive();
  void check_controller_active();
  bool valid_robot(const std::string & requested_robot_id) const;
  std::string wrong_robot_message(const std::string & requested_robot_id) const;
  void transition_to(uint8_t next_state, const std::string & reason = "");
  void stop_robot();
  void publish_state(bool from_timer = false);
  void nav_status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr message);

  void update_battery(bool from_timer);
  void stop_for_depleted_battery();
  void return_home_on_low_battery();
  bool away_from_home();
  void set_battery_threshold_callback(
    const std::shared_ptr<go2_msgs::srv::SetBatteryThreshold::Request> request,
    std::shared_ptr<go2_msgs::srv::SetBatteryThreshold::Response> response);

  bool start_mission(const std::string & algorithm_id);
  bool stop_mission();
  bool stop_active_behavior(
    rclcpp::Client<go2_msgs::srv::StopExploration>::CallbackType on_stopped = nullptr);
  void start_mission_callback(
    const std::shared_ptr<go2_msgs::srv::StartMission::Request> request,
    std::shared_ptr<go2_msgs::srv::StartMission::Response> response);
  void stop_mission_callback(
    const std::shared_ptr<go2_msgs::srv::StopMission::Request> request,
    std::shared_ptr<go2_msgs::srv::StopMission::Response> response);
  void exploration_status_callback(const go2_msgs::msg::ExplorationStatus::SharedPtr message);

  void cancel_rth_retry();
  void cancel_rth_goal();
  void reset_return_home();
  void complete_return_home();
  void abort_return_home(const std::string & reason);
  double distance_to_home() const;
  bool rth_arrived() const;
  double current_home_frame_x() const;
  double current_home_frame_y() const;
  bool return_home(
    const std::string & reason = "RTH command received, navigating to starting point");
  void send_return_home_goal();
  void rth_goal_response_callback(GoalHandleNavigateToPose::SharedPtr goal_handle);
  void rth_result_callback(const GoalHandleNavigateToPose::WrappedResult & result);
  void return_home_callback(
    const std::shared_ptr<go2_msgs::srv::ReturnHome::Request> request,
    std::shared_ptr<go2_msgs::srv::ReturnHome::Response> response);

  std::string trajectory_refusal(const std::vector<geometry_msgs::msg::Point> & waypoints) const;
  bool follow_trajectory(const std::vector<geometry_msgs::msg::Point> & waypoints);
  // A manual trajectory, a patrol and the walk back into the safety zone are the
  // same walk from waypoint to waypoint: a patrol pauses at each one and starts
  // over after the last.
  void start_trajectory(
    const std::vector<geometry_msgs::msg::Point> & waypoints, const std::string & reason,
    bool entering_geofence = false, bool patrol = false);
  void send_trajectory_goal();
  void trajectory_result(rclcpp_action::ResultCode code);
  void step_trajectory();
  void resend_trajectory_goal_after(std::chrono::milliseconds delay);
  void advance_trajectory();
  void waypoint_reached();
  void waypoint_unreachable(const std::string & message);
  void abandon_trajectory(uint8_t status, const std::string & message);
  void end_trajectory(uint8_t status, const std::string & message);
  void clear_trajectory();
  void publish_trajectory_status();
  void cliff_stop_callback(const go2_msgs::msg::SafetyAlert & stop);
  void follow_trajectory_callback(
    const std::shared_ptr<go2_msgs::srv::FollowTrajectory::Request> request,
    std::shared_ptr<go2_msgs::srv::FollowTrajectory::Response> response);

  // Empty, with the zone in zone (none for no vertex), or why this robot refuses it.
  std::string geofence_refusal(
    const std::vector<geometry_msgs::msg::Point> & vertices,
    std::optional<go2_nav::Geofence> & zone) const;
  void apply_geofence(std::optional<go2_nav::Geofence> zone);
  void publish_geofence();
  std::optional<std::size_t> first_waypoint_outside(
    const std::vector<geometry_msgs::msg::Point> & waypoints, std::size_t from = 0) const;
  void enter_geofence_if_outside();
  // While walking in: to the point the robots agree on now, once it has moved.
  void reaim_geofence_entry();
  std::optional<go2_nav::ZonePoint> robot_position_in_map() const;
  // Where this robot walks into the zone, clear of where the other robots walk in or stand.
  std::optional<go2_nav::ZonePoint> shared_entry_point(const go2_nav::ZonePoint & position) const;
  // Toward goal (map frame), as far as this robot's Nav2, which plans on its own map only, can go;
  // inside the zone, without leaving it.
  go2_nav::ZonePoint nav_step(const go2_nav::ZonePoint & goal) const;
  void set_geofence_callback(
    const std::shared_ptr<go2_msgs::srv::SetGeofence::Request> request,
    std::shared_ptr<go2_msgs::srv::SetGeofence::Response> response);
  std::string patrol_refusal(const std::vector<geometry_msgs::msg::Point> & checkpoints) const;
  bool start_patrol(const std::vector<geometry_msgs::msg::Point> & checkpoints);
  void arrive_at_checkpoint();
  void camera_callback(const sensor_msgs::msg::Image::SharedPtr message);
  void finish_dwell();
  void publish_snapshot();
  void next_checkpoint();
  void stop_dwell();
  std::string checkpoint_label() const;
  void start_patrol_callback(
    const std::shared_ptr<go2_msgs::srv::StartPatrol::Request> request,
    std::shared_ptr<go2_msgs::srv::StartPatrol::Response> response);

  bool patrolling() const;
  // A patrol goes over ground already mapped: SLAM takes no new scan while one runs. The lidar
  // itself stays on, Nav2 and the odometry need it.
  void sync_mapping();
  uint64_t begin_mapping_request();
  void toggle_mapping();

  bool self_identify();
  void play_identify();
  void stop_identify(uint8_t next_state = RobotState::IDLE);
  void self_identify_callback(
    const std::shared_ptr<go2_msgs::srv::SelfIdentify::Request> request,
    std::shared_ptr<go2_msgs::srv::SelfIdentify::Response> response);

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr message);
  void record_initial_pose(const nav_msgs::msg::Odometry & message);

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr message);
  void update_slope(const sensor_msgs::msg::Imu & message);
  void detect_fall(const sensor_msgs::msg::Imu & message);
  void report_fall(const Tilt & tilt);

  struct BehaviorClients
  {
    rclcpp::Client<go2_msgs::srv::StartExploration>::SharedPtr start;
    rclcpp::Client<go2_msgs::srv::StopExploration>::SharedPtr stop;
  };

  std::string robot_id_;
  double initial_battery_{defaults::INITIAL_BATTERY_PERCENT};
  bool lock_battery_percent_{defaults::LOCK_BATTERY_PERCENT};
  double battery_percent_{defaults::INITIAL_BATTERY_PERCENT};
  bool battery_depleted_{false};
  double low_battery_threshold_{defaults::LOW_BATTERY_THRESHOLD};
  double total_discharged_percent_{0.0};
  double idle_drain_{defaults::IDLE_DRAIN_PERCENT_PER_SECOND};
  double moving_drain_{defaults::MOVING_DRAIN_PERCENT_PER_SECOND};
  double moving_speed_threshold_{defaults::MOVING_SPEED_THRESHOLD};
  double odom_timeout_{defaults::ODOM_TIMEOUT_SECONDS};
  int abort_limit_{defaults::NAV_ABORT_LIMIT};
  double linear_speed_{0.0};
  PlanarVector velocity_{0.0, 0.0};
  SlopeDetector slope_detector_{SlopeThresholds{}};
  double angular_speed_{0.0};
  double mission_distance_{0.0};
  bool has_odom_{false};
  bool navigation_active_{false};
  bool mission_start_pending_{false};
  bool mission_stop_pending_{false};
  std::string active_algorithm_;
  uint8_t state_{RobotState::IDLE};
  std::string error_reason_;
  int consecutive_aborts_{0};
  geometry_msgs::msg::Pose pose_;
  rclcpp::Time last_odom_;
  std::chrono::steady_clock::time_point last_update_;
  std::map<std::string, uint8_t> goal_statuses_;
  geometry_msgs::msg::Pose home_pose_;
  geometry_msgs::msg::Pose initial_odom_pose_;
  double home_tolerance_{defaults::HOME_TOLERANCE};
  std::string home_frame_id_{defaults::HOME_FRAME_ID};
  bool configured_home_{defaults::HOME_POSE_CONFIGURED};
  double configured_home_x_{defaults::HOME_X};
  double configured_home_y_{defaults::HOME_Y};
  bool has_initial_pose_{false};
  bool ready_logged_{false};
  bool wait_for_nav2_{defaults::WAIT_FOR_NAV2};
  bool nav2_active_{false};
  bool nav2_check_pending_{false};
  std::chrono::steady_clock::time_point nav2_check_sent_;
  std::chrono::steady_clock::time_point nav2_wait_started_;
  double nav2_service_grace_{defaults::NAV2_SERVICE_GRACE_SEC};
  double nav2_restart_delay_{defaults::NAV2_RESTART_DELAY_SEC};
  int nav2_restart_limit_{defaults::NAV2_RESTART_LIMIT};
  int nav2_restarts_{0};
  bool nav2_restart_pending_{false};
  bool nav2_gave_up_{false};
  std::chrono::steady_clock::time_point nav2_restart_sent_;
  std::optional<std::chrono::steady_clock::time_point> nav2_inactive_since_;
  std::string wait_for_controller_{defaults::WAIT_FOR_CONTROLLER};
  bool controller_active_{false};
  bool controller_check_pending_{false};
  std::chrono::steady_clock::time_point controller_check_sent_;
  std::string rth_goal_id_;
  GoalHandleNavigateToPose::SharedPtr rth_goal_handle_;
  int max_rth_retries_{defaults::MAX_RTH_RETRIES};
  int rth_retry_count_{0};
  // Aborts and map edges reached, up to nav_abort_limit in a row without getting closer.
  Progress rth_progress_;
  rclcpp::TimerBase::SharedPtr rth_retry_timer_;
  std::vector<geometry_msgs::msg::Point> trajectory_;
  std::size_t trajectory_index_{0};
  uint8_t trajectory_status_{TrajectoryStatus::IDLE};
  std::string trajectory_message_;
  int trajectory_abort_limit_{defaults::TRAJECTORY_ABORT_LIMIT};
  int trajectory_abort_count_{0};
  uint64_t trajectory_goal_sequence_{0};
  // The goal sent stops short of the waypoint, off this robot's map: reaching it, aim again.
  bool trajectory_step_{false};
  // Edges reached, up to nav_abort_limit in a row without getting closer.
  Progress trajectory_step_progress_;
  // Goals of the walk into the zone Nav2 refused in a row, before it was active.
  int trajectory_rejections_{0};
  rclcpp::TimerBase::SharedPtr trajectory_step_timer_;
  GoalHandleNavigateToPose::SharedPtr trajectory_goal_handle_;
  bool patrol_{false};
  uint32_t patrol_lap_{0};
  // Checkpoints given up on in a row: once it is all of them, nothing is reachable.
  std::size_t patrol_skipped_{0};
  double patrol_dwell_{defaults::PATROL_DWELL_SECONDS};
  // The last camera frame received during the pause at a checkpoint.
  sensor_msgs::msg::Image::SharedPtr last_frame_;
  // As last read from slam_toolbox; empty while that is not known.
  std::optional<bool> mapping_paused_;
  bool mapping_request_pending_{false};
  std::chrono::steady_clock::time_point mapping_request_sent_;
  // Only the latest request's answer counts.
  uint64_t mapping_request_sequence_{0};
  std::optional<rclcpp::Time> trajectory_goal_sent_at_;
  uint8_t previous_state_{RobotState::IDLE};
  double robot_radius_{defaults::ROBOT_RADIUS};
  std::optional<go2_nav::Geofence> geofence_;
  // The lab's floor on the physical robot (R.O.2); none in simulation.
  std::optional<go2_nav::Geofence> operating_area_;
  // A new zone was set: an IDLE robot outside it walks in, once.
  bool reentry_pending_{false};
  bool entering_geofence_{false};
  // The automatic return home under the battery threshold was sent; cleared above it.
  bool low_battery_return_sent_{false};
  // Only the latest return-home goal's answers count; a stop still pending sends it itself.
  uint64_t rth_send_sequence_{0};
  bool rth_stop_pending_{false};
  std::string robot_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::optional<rclcpp::Time> tilted_since_;
  bool fall_reported_{false};
  IdentifyGesture identify_gesture_;
  std::chrono::steady_clock::time_point identify_started_;
  std::map<std::string, BehaviorClients> behavior_clients_;

  rclcpp::Publisher<RobotState>::SharedPtr publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr body_pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::Publisher<TrajectoryStatus>::SharedPtr trajectory_status_publisher_;
  rclcpp::Publisher<PatrolSnapshot>::SharedPtr patrol_snapshot_publisher_;
  rclcpp::Publisher<go2_msgs::msg::SafetyAlert>::SharedPtr safety_alert_publisher_;
  rclcpp::Subscription<go2_msgs::msg::SafetyAlert>::SharedPtr cliff_stop_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr geofence_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  // Only while the robot pauses at a checkpoint: a raw frame ten times a
  // second is too much to take in for nothing the rest of the time.
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_subscription_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr own_map_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr own_map_subscription_;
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
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav2_active_client_;
  rclcpp::Client<slam_toolbox::srv::Pause>::SharedPtr pause_mapping_client_;
  rclcpp::AsyncParametersClient::SharedPtr slam_parameters_;
  rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr nav2_manage_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_controllers_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr nav2_timer_;
  rclcpp::TimerBase::SharedPtr controller_timer_;
  rclcpp::TimerBase::SharedPtr identify_timer_;
  rclcpp::TimerBase::SharedPtr dwell_timer_;
  std::unique_ptr<FallbackService> fallback_service_;
};

}  // namespace go2_state_manager
