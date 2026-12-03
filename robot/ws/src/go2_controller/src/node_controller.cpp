// Copyright 2026 INF3995-102
#include "go2_controller/node_controller.hpp"

namespace go2_controller
{

namespace
{

constexpr auto DEFAULT_ROBOT_ID = "go2_1";
constexpr auto DEFAULT_ALGORITHM = "frontier_exploration";

}  // namespace

NodeController::NodeController(const rclcpp::NodeOptions & options)
: Node("node_controller", options)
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
  robot_frame_ = namespace_without_slash().empty() ?
    "base_footprint" : namespace_without_slash() + "/base_footprint";
}

void NodeController::create_ros_interfaces()
{
  const std::string mission_prefix = "/" + robot_id_ + "/";

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  robot_state_publisher_ = create_publisher<RobotState>(mission_prefix + "robot_state", 10);
  manager_state_subscription_ = create_subscription<RobotState>(
    "state", 10,
    [this](const RobotState & message) {relay_manager_state(message);});

  manager_start_client_ = create_client<StartMission>("mission_manager/start");
  manager_stop_client_ = create_client<StopMission>("mission_manager/stop");

  start_mission_service_ = create_service<StartMission>(
    mission_prefix + "start_mission",
    [this](
      const std::shared_ptr<rmw_request_id_t> header,
      const std::shared_ptr<StartMission::Request> request) {
      handle_start_mission(
        request, [this, header](StartMission::Response response) {
          start_mission_service_->send_response(*header, response);
        });
    });
  stop_mission_service_ = create_service<StopMission>(
    mission_prefix + "stop_mission",
    [this](
      const std::shared_ptr<StopMission::Request> request,
      std::shared_ptr<StopMission::Response> response) {
      handle_stop_mission(request, response);
    });
}

void NodeController::handle_start_mission(
  const std::shared_ptr<StartMission::Request> request, StartReply reply)
{
  StartMission::Response response;
  const std::string algorithm_id =
    request->algorithm_id.empty() ? DEFAULT_ALGORITHM : request->algorithm_id;
  const std::optional<std::string> refusal = refusal_reason(*request, algorithm_id);
  if (refusal) {
    response.success = false;
    response.message = *refusal;
    reply(response);
    return;
  }

  if (!manager_start_client_->service_is_ready() &&
    !manager_start_client_->wait_for_service(std::chrono::seconds(5)))
  {
    response.success = false;
    response.message = "Le gestionnaire de mission ne répond pas";
    reply(response);
    return;
  }

  auto manager_request = std::make_shared<StartMission::Request>(*request);
  manager_request->robot_id = robot_id_;
  manager_request->algorithm_id = algorithm_id;
  manager_start_pending_ = true;
  // Answered only once the manager has: a start it refuses (low battery, no odometry) must not
  // open a mission on the ground station that the robot never runs.
  manager_start_client_->async_send_request(
    manager_request,
    [this, reply](rclcpp::Client<StartMission>::SharedFuture future) {
      manager_start_pending_ = false;
      const auto manager_response = future.get();
      if (!manager_response->success) {
        RCLCPP_WARN(
          get_logger(), "Mission manager rejected start: %s",
          manager_response->message.c_str());
      }
      reply(*manager_response);
    });
}

void NodeController::handle_stop_mission(
  const std::shared_ptr<StopMission::Request> request,
  std::shared_ptr<StopMission::Response> response)
{
  if (!request->robot_id.empty() && request->robot_id != robot_id_) {
    response->success = false;
    response->message = "Ce robot est " + robot_id_ + ", pas " + request->robot_id;
    return;
  }
  if (!manager_stop_client_->service_is_ready() &&
    !manager_stop_client_->wait_for_service(std::chrono::seconds(5)))
  {
    response->success = false;
    response->message = "Le gestionnaire de mission ne répond pas";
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
  response->message = "Arrêt transmis au gestionnaire d'états";
}

std::optional<std::string> NodeController::refusal_reason(
  const StartMission::Request & request, const std::string & algorithm_id) const
{
  (void)algorithm_id;
  if (!request.robot_id.empty() && request.robot_id != robot_id_) {
    return "Ce robot est " + robot_id_ + ", pas " + request.robot_id;
  }
  if (manager_state_ == RobotState::NOT_READY) {
    return "Le robot n'est pas prêt : son Nav2 n'est pas encore actif";
  }
  if (mission_in_progress() || manager_start_pending_ || manager_stop_pending_) {
    return "Une mission est déjà en cours";
  }
  if (is_identifying()) {
    return "Le robot est en train de s'identifier";
  }
  return std::nullopt;
}

void NodeController::relay_manager_state(const RobotState & message)
{
  manager_state_ = message.state;
  if (manager_state_ == RobotState::IDLE || manager_state_ == RobotState::ERROR) {
    manager_start_pending_ = false;
    manager_stop_pending_ = false;
  }
  RobotState relayed = message;
  relayed.robot_id = robot_id_;
  relayed.has_pose = read_pose(relayed.pose);
  robot_state_publisher_->publish(relayed);
}

bool NodeController::read_pose(Pose & pose) const
{
  try {
    const auto transform =
      tf_buffer_->lookupTransform("map", robot_frame_, tf2::TimePointZero).transform;
    pose.position.x = transform.translation.x;
    pose.position.y = transform.translation.y;
    pose.position.z = transform.translation.z;
    pose.orientation = transform.rotation;
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

bool NodeController::mission_in_progress() const
{
  return manager_state_ != RobotState::IDLE && manager_state_ != RobotState::ERROR &&
         manager_state_ != RobotState::IDENTIFYING && manager_state_ != RobotState::NOT_READY;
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
