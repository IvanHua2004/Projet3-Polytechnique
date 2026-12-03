// Copyright 2026 INF3995-102
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <go2_msgs/msg/robot_state.hpp>
#include <go2_msgs/srv/self_identify.hpp>
#include <go2_msgs/srv/start_mission.hpp>
#include <go2_msgs/srv/stop_mission.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace go2_controller
{

class NodeController : public rclcpp::Node
{
public:
  explicit NodeController(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  void shutdown();

private:
  using Pose = geometry_msgs::msg::Pose;
  using RobotState = go2_msgs::msg::RobotState;
  using SelfIdentify = go2_msgs::srv::SelfIdentify;
  using StartMission = go2_msgs::srv::StartMission;
  using StopMission = go2_msgs::srv::StopMission;
  using StartReply = std::function<void (StartMission::Response)>;

  void declare_parameters();
  void create_ros_interfaces();
  void handle_start_mission(const std::shared_ptr<StartMission::Request> request, StartReply reply);
  void handle_stop_mission(
    const std::shared_ptr<StopMission::Request> request,
    std::shared_ptr<StopMission::Response> response);
  std::optional<std::string> refusal_reason(
    const StartMission::Request & request, const std::string & algorithm_id) const;
  void relay_manager_state(const RobotState & message);
  bool read_pose(Pose & pose) const;
  bool mission_in_progress() const;
  bool is_identifying() const;
  std::string namespace_without_slash() const;

  std::string robot_id_;
  std::string robot_frame_;
  uint8_t manager_state_{RobotState::IDLE};
  bool manager_start_pending_{false};
  bool manager_stop_pending_{false};

  rclcpp::Publisher<RobotState>::SharedPtr robot_state_publisher_;
  rclcpp::Subscription<RobotState>::SharedPtr manager_state_subscription_;
  rclcpp::Client<StartMission>::SharedPtr manager_start_client_;
  rclcpp::Client<StopMission>::SharedPtr manager_stop_client_;
  rclcpp::Service<StartMission>::SharedPtr start_mission_service_;
  rclcpp::Service<StopMission>::SharedPtr stop_mission_service_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace go2_controller
