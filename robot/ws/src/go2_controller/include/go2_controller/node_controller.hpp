#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <go2_msgs/msg/robot_state.hpp>
#include <go2_msgs/srv/self_identify.hpp>
#include <go2_msgs/srv/start_mission.hpp>
#include <go2_msgs/srv/stop_mission.hpp>
#include <rclcpp/rclcpp.hpp>

namespace go2_controller
{

class NodeController : public rclcpp::Node
{
public:
  NodeController();
  void shutdown();

private:
  using RobotState = go2_msgs::msg::RobotState;
  using SelfIdentify = go2_msgs::srv::SelfIdentify;
  using StartMission = go2_msgs::srv::StartMission;
  using StopMission = go2_msgs::srv::StopMission;

  void declare_parameters();
  void create_ros_interfaces();
  void handle_start_mission(
    const std::shared_ptr<StartMission::Request> request,
    std::shared_ptr<StartMission::Response> response);
  void handle_stop_mission(
    const std::shared_ptr<StopMission::Request> request,
    std::shared_ptr<StopMission::Response> response);
  void handle_identify(
    const std::shared_ptr<SelfIdentify::Request> request,
    std::shared_ptr<SelfIdentify::Response> response);
  std::optional<std::string> refusal_reason(
    const StartMission::Request & request, const std::string & algorithm_id) const;
  void relay_manager_state(const RobotState & message);
  bool mission_in_progress() const;
  bool is_identifying() const;
  std::string namespace_without_slash() const;

  std::string robot_id_;
  uint8_t manager_state_{RobotState::IDLE};
  bool manager_start_pending_{false};
  bool manager_stop_pending_{false};
  bool manager_identify_pending_{false};

  rclcpp::Publisher<RobotState>::SharedPtr robot_state_publisher_;
  rclcpp::Subscription<RobotState>::SharedPtr manager_state_subscription_;
  rclcpp::Client<StartMission>::SharedPtr manager_start_client_;
  rclcpp::Client<StopMission>::SharedPtr manager_stop_client_;
  rclcpp::Client<SelfIdentify>::SharedPtr manager_identify_client_;
  rclcpp::Service<StartMission>::SharedPtr start_mission_service_;
  rclcpp::Service<StopMission>::SharedPtr stop_mission_service_;
  rclcpp::Service<SelfIdentify>::SharedPtr identify_service_;
};

}  // namespace go2_controller
