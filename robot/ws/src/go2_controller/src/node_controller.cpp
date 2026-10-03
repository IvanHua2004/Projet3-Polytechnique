#include "go2_controller/node_controller.hpp"

namespace go2_controller
{

namespace
{

constexpr auto DEFAULT_ROBOT_ID = "go2";
constexpr auto DEFAULT_ALGORITHM = "frontier_exploration";

}  // namespace

NodeController::NodeController()
: Node("node_controller")
{
  declare_parameters();
  create_ros_interfaces();
}

void NodeController::shutdown()
{
  // Mission cancellation and state management belong to the state manager.
}

void NodeController::declare_parameters()
{
  robot_id_ = declare_parameter("robot_id", std::string());
  if (robot_id_.empty()) {
    robot_id_ = namespace_without_slash().empty() ? DEFAULT_ROBOT_ID : namespace_without_slash();
  }
}

void NodeController::create_ros_interfaces()
{
  const std::string mission_prefix = "/" + robot_id_ + "/";

  robot_state_publisher_ = create_publisher<RobotState>(mission_prefix + "robot_state", 10);
  manager_state_subscription_ = create_subscription<RobotState>(
    "state", 10,
    [this](const RobotState & message) {relay_manager_state(message);});

  manager_start_client_ = create_client<StartMission>("mission_manager/start");
  manager_stop_client_ = create_client<StopMission>("mission_manager/stop");
  manager_identify_client_ = create_client<SelfIdentify>("mission_manager/self_identify");

  start_mission_service_ = create_service<StartMission>(
    mission_prefix + "start_mission",
    [this](
      const std::shared_ptr<StartMission::Request> request,
      std::shared_ptr<StartMission::Response> response) {
      handle_start_mission(request, response);
    });
  stop_mission_service_ = create_service<StopMission>(
    mission_prefix + "stop_mission",
    [this](
      const std::shared_ptr<StopMission::Request> request,
      std::shared_ptr<StopMission::Response> response) {
      handle_stop_mission(request, response);
    });
  identify_service_ = create_service<SelfIdentify>(
    mission_prefix + "identify",
    [this](
      const std::shared_ptr<SelfIdentify::Request> request,
      std::shared_ptr<SelfIdentify::Response> response) {
      handle_identify(request, response);
    });
}

void NodeController::handle_start_mission(
  const std::shared_ptr<StartMission::Request> request,
  std::shared_ptr<StartMission::Response> response)
{
  const std::string algorithm_id =
    request->algorithm_id.empty() ? DEFAULT_ALGORITHM : request->algorithm_id;
  const std::optional<std::string> refusal = refusal_reason(*request, algorithm_id);
  if (refusal) {
    response->success = false;
    response->message = *refusal;
    return;
  }

  if (!manager_start_client_->service_is_ready() &&
    !manager_start_client_->wait_for_service(std::chrono::seconds(1)))
  {
    response->success = false;
    response->message = "Mission manager is unavailable";
    return;
  }

  auto manager_request = std::make_shared<StartMission::Request>(*request);
  manager_request->robot_id = robot_id_;
  manager_request->algorithm_id = algorithm_id;
  manager_start_pending_ = true;
  manager_start_client_->async_send_request(
    manager_request,
    [this](rclcpp::Client<StartMission>::SharedFuture future) {
      manager_start_pending_ = false;
      const auto manager_response = future.get();
      if (!manager_response->success) {
        RCLCPP_WARN(
          get_logger(), "Mission manager rejected start: %s",
          manager_response->message.c_str());
      }
    });

  response->success = true;
  response->message = "Mission forwarded to state manager";
}

void NodeController::handle_stop_mission(
  const std::shared_ptr<StopMission::Request> request,
  std::shared_ptr<StopMission::Response> response)
{
  if (!request->robot_id.empty() && request->robot_id != robot_id_) {
    response->success = false;
    response->message = "This is robot '" + robot_id_ + "', not '" + request->robot_id + "'";
    return;
  }
  if (!manager_stop_client_->service_is_ready() &&
    !manager_stop_client_->wait_for_service(std::chrono::seconds(1)))
  {
    response->success = false;
    response->message = "Mission manager is unavailable";
    return;
  }

  auto manager_request = std::make_shared<StopMission::Request>(*request);
  manager_request->robot_id = robot_id_;
  manager_stop_pending_ = true;
  manager_stop_client_->async_send_request(
    manager_request,
    [this](rclcpp::Client<StopMission>::SharedFuture future) {
      manager_stop_pending_ = false;
      const auto manager_response = future.get();
      if (!manager_response->success) {
        RCLCPP_WARN(
          get_logger(), "Mission manager rejected stop: %s",
          manager_response->message.c_str());
      }
    });

  response->success = true;
  response->message = "Stop forwarded to state manager";
}

void NodeController::handle_identify(
  const std::shared_ptr<SelfIdentify::Request> request,
  std::shared_ptr<SelfIdentify::Response> response)
{
  if (!request->robot_id.empty() && request->robot_id != robot_id_) {
    response->success = false;
    response->message = "This is robot '" + robot_id_ + "', not '" + request->robot_id + "'";
    return;
  }
  if (mission_in_progress() || manager_start_pending_ || manager_stop_pending_) {
    response->success = false;
    response->message = "A mission is running";
    return;
  }
  if (is_identifying() || manager_identify_pending_) {
    response->success = false;
    response->message = "Already identifying";
    return;
  }
  if (manager_state_ == RobotState::ERROR) {
    response->success = false;
    response->message = "Robot is in error";
    return;
  }
  if (!manager_identify_client_->service_is_ready() &&
    !manager_identify_client_->wait_for_service(std::chrono::seconds(1)))
  {
    response->success = false;
    response->message = "Mission manager is unavailable";
    return;
  }

  auto manager_request = std::make_shared<SelfIdentify::Request>(*request);
  manager_request->robot_id = robot_id_;
  manager_identify_pending_ = true;
  manager_identify_client_->async_send_request(
    manager_request,
    [this](rclcpp::Client<SelfIdentify>::SharedFuture future) {
      manager_identify_pending_ = false;
      const auto manager_response = future.get();
      if (!manager_response->success) {
        RCLCPP_WARN(
          get_logger(), "Mission manager rejected identify: %s",
          manager_response->message.c_str());
      }
    });

  response->success = true;
  response->message = "Identifying";
}

std::optional<std::string> NodeController::refusal_reason(
  const StartMission::Request & request, const std::string & algorithm_id) const
{
  (void)algorithm_id;
  if (!request.robot_id.empty() && request.robot_id != robot_id_) {
    return "This is robot '" + robot_id_ + "', not '" + request.robot_id + "'";
  }
  if (mission_in_progress() || manager_start_pending_ || manager_stop_pending_) {
    return "A mission is already running";
  }
  if (is_identifying() || manager_identify_pending_) {
    return "The robot is identifying itself";
  }
  return std::nullopt;
}

void NodeController::relay_manager_state(const RobotState & message)
{
  manager_state_ = message.state;
  if (manager_state_ == RobotState::IDLE || manager_state_ == RobotState::ERROR) {
    manager_start_pending_ = false;
    manager_stop_pending_ = false;
    manager_identify_pending_ = false;
  }
  RobotState relayed = message;
  relayed.robot_id = robot_id_;
  robot_state_publisher_->publish(relayed);
}

bool NodeController::mission_in_progress() const
{
  return manager_state_ != RobotState::IDLE && manager_state_ != RobotState::ERROR &&
         manager_state_ != RobotState::IDENTIFYING;
}

bool NodeController::is_identifying() const
{
  return manager_state_ == RobotState::IDENTIFYING;
}

std::string NodeController::namespace_without_slash() const
{
  std::string robot_namespace = get_namespace();
  robot_namespace.erase(0, robot_namespace.find_first_not_of('/'));
  return robot_namespace;
}

}  // namespace go2_controller
