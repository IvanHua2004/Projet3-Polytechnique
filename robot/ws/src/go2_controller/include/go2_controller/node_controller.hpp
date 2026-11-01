#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <go2_msgs/msg/robot_state.hpp>
#include <go2_msgs/srv/self_identify.hpp>
#include <go2_msgs/srv/start_mission.hpp>
#include <go2_msgs/srv/stop_mission.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "go2_controller/algorithm_process.hpp"
#include "go2_controller/algorithms.hpp"
#include "go2_controller/identify_gesture.hpp"

namespace go2_controller
{

class NodeController : public rclcpp::Node
{
public:
  NodeController();
  void shutdown();

private:
  using ListControllers = controller_manager_msgs::srv::ListControllers;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using Pose = geometry_msgs::msg::Pose;
  using RobotState = go2_msgs::msg::RobotState;
  using SelfIdentify = go2_msgs::srv::SelfIdentify;
  using StartMission = go2_msgs::srv::StartMission;
  using StopMission = go2_msgs::srv::StopMission;
  using Twist = geometry_msgs::msg::Twist;
  using Clock = std::chrono::steady_clock;

  // start_mission's answer is held until the algorithm is launched.
  struct PendingStart
  {
    std::string algorithm_id;
    Clock::time_point deadline;
    std::shared_ptr<rmw_request_id_t> request_header;
  };

  void declare_parameters();
  void create_ros_interfaces();

  void handle_start_mission(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<StartMission::Request> request);
  void handle_stop_mission(
    const std::shared_ptr<StopMission::Request> request,
    std::shared_ptr<StopMission::Response> response);
  std::optional<std::string> refusal_reason(
    const StartMission::Request & request, const std::string & algorithm_id) const;
  void handle_identify(
    const std::shared_ptr<SelfIdentify::Request> request,
    std::shared_ptr<SelfIdentify::Response> response);
  std::optional<std::string> identify_refusal_reason(const SelfIdentify::Request & request) const;

  void start_identify();
  void play_identify();
  void stop_identify();
  bool is_identifying() const;

  void serve_pending_start();
  void ask_controller_manager();
  void watch_joint_controller();
  bool joints_ready() const;
  bool is_required_controller_active(
    const std::vector<controller_manager_msgs::msg::ControllerState> & controllers) const;
  void cancel_pending_start();
  void answer_pending_start(bool success, const std::string & message);
  void answer_start_mission(
    const std::shared_ptr<rmw_request_id_t> & request_header, bool success,
    const std::string & message);

  bool start_algorithm(const std::string & algorithm_id);
  void stop_algorithm();
  void watch_algorithm();
  void relay_algorithm_state(const RobotState & message);
  std::vector<std::string> build_launch_command(const Algorithm & algorithm) const;

  void halt_robot();
  void publish_zero_velocity();
  void cancel_navigation_goals();
  void publish_state(uint8_t state);
  void publish_current_state();
  bool read_pose(Pose & pose) const;

  bool mission_in_progress() const;
  bool robot_is_ready_for(const Algorithm & algorithm) const;
  std::string namespace_without_slash() const;

  std::string robot_id_;
  std::string robot_frame_;
  double stop_grace_period_;
  std::string required_controller_;
  double ready_timeout_;
  IdentifyGesture identify_gesture_;

  AlgorithmProcess algorithm_process_;
  std::optional<Algorithm> running_algorithm_;
  std::optional<PendingStart> pending_start_;
  // In the node's clock, simulation time under use_sim_time, like the gesture's timer.
  // How far into the gesture an identify is, and when it last advanced on each clock.
  struct IdentifyProgress
  {
    double elapsed;
    Clock::time_point last_wall_time;
    rclcpp::Time last_node_time;
  };
  std::optional<IdentifyProgress> identify_progress_;
  double identify_max_speedup_ = 0.0;
  std::optional<uint8_t> last_algorithm_state_;
  bool required_controller_active_ = false;
  bool controller_manager_request_in_flight_ = false;
  // What robot_state last said, repeated by the heartbeat so a late subscriber still learns it.
  RobotState current_state_;

  rclcpp::Publisher<Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::Publisher<Pose>::SharedPtr body_pose_publisher_;
  rclcpp::Publisher<RobotState>::SharedPtr robot_state_publisher_;
  rclcpp::Subscription<RobotState>::SharedPtr algorithm_state_subscription_;
  rclcpp::Client<ListControllers>::SharedPtr controller_manager_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr navigation_client_;
  rclcpp::Service<StartMission>::SharedPtr start_mission_service_;
  rclcpp::Service<StopMission>::SharedPtr stop_mission_service_;
  rclcpp::Service<SelfIdentify>::SharedPtr identify_service_;
  rclcpp::TimerBase::SharedPtr pending_start_timer_;
  rclcpp::TimerBase::SharedPtr joint_controller_watch_timer_;
  rclcpp::TimerBase::SharedPtr algorithm_watch_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr identify_timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}
