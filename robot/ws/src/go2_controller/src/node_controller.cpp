#include "go2_controller/node_controller.hpp"

#include <algorithm>

namespace go2_controller
{

namespace
{

constexpr auto PENDING_START_CHECK_PERIOD = std::chrono::milliseconds(500);
constexpr auto ALGORITHM_WATCH_PERIOD = std::chrono::milliseconds(500);
constexpr auto DEFAULT_ROBOT_ID = "go2";

std::string known_algorithm_ids()
{
  std::string ids;
  for (const auto & [id, algorithm] : ALGORITHMS) {
    ids += (ids.empty() ? "" : ", ") + id;
  }
  return "[" + ids + "]";
}

std::chrono::steady_clock::time_point seconds_from_now(double seconds)
{
  const auto duration = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(seconds));
  return std::chrono::steady_clock::now() + duration;
}

}  // namespace

NodeController::NodeController()
: Node("node_controller")
{
  declare_parameters();
  create_ros_interfaces();
}

void NodeController::shutdown()
{
  cancel_pending_start();
}

void NodeController::declare_parameters()
{
  robot_id_ = declare_parameter("robot_id", std::string());
  if (robot_id_.empty()) {
    robot_id_ = namespace_without_slash().empty() ? DEFAULT_ROBOT_ID : namespace_without_slash();
  }

  stop_grace_period_ = declare_parameter("stop_grace_period", 1.0);
  required_controller_ = declare_parameter(
    "required_controller", std::string("joint_group_effort_controller"));
  ready_timeout_ = declare_parameter("ready_timeout", 60.0);
}

void NodeController::create_ros_interfaces()
{
  const std::string mission_prefix = "/" + robot_id_ + "/";

  cmd_vel_publisher_ = create_publisher<Twist>("cmd_vel", 10);
  robot_state_publisher_ = create_publisher<RobotState>(mission_prefix + "robot_state", 10);

  manager_state_subscription_ = create_subscription<RobotState>(
    "state", 10,
    [this](const RobotState & message) {relay_manager_state(message);});

  controller_manager_client_ =
    create_client<ListControllers>("controller_manager/list_controllers");
  manager_start_client_ = create_client<StartMission>("mission_manager/start");
  manager_stop_client_ = create_client<StopMission>("mission_manager/stop");
  navigation_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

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

  pending_start_timer_ =
    create_wall_timer(PENDING_START_CHECK_PERIOD, [this] {serve_pending_start();});
  algorithm_watch_timer_ =
    create_wall_timer(ALGORITHM_WATCH_PERIOD, [this] {watch_algorithm();});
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
    RCLCPP_WARN(get_logger(), "start_mission: %s", response->message.c_str());
    return;
  }

  if (!manager_start_client_->service_is_ready()) {
    response->success = false;
    response->message = "Mission manager is unavailable";
    return;
  }

  auto manager_request = std::make_shared<StartMission::Request>(*request);
  manager_request->robot_id = robot_id_;
  manager_request->algorithm_id = algorithm_id;
  manager_start_client_->async_send_request(manager_request);

  response->success = true;
  response->message = "Mission '" + algorithm_id + "' forwarded";
  RCLCPP_INFO(get_logger(), "start_mission: %s", response->message.c_str());
}

void NodeController::handle_stop_mission(
  const std::shared_ptr<StopMission::Request>,
  std::shared_ptr<StopMission::Response> response)
{
  cancel_pending_start();
  if (manager_stop_client_->service_is_ready()) {
    auto manager_request = std::make_shared<StopMission::Request>();
    manager_request->robot_id = robot_id_;
    manager_stop_client_->async_send_request(manager_request);
  }

  response->success = manager_stop_client_->service_is_ready();
  response->message = response->success ? "Stop forwarded" : "Mission manager is unavailable";
  RCLCPP_INFO(get_logger(), "stop_mission: %s", response->message.c_str());
}

std::optional<std::string> NodeController::refusal_reason(
  const StartMission::Request & request, const std::string & algorithm_id) const
{
  const bool addressed_to_another_robot =
    !request.robot_id.empty() && request.robot_id != robot_id_;
  if (addressed_to_another_robot) {
    return "This is robot '" + robot_id_ + "', not '" + request.robot_id + "'";
  }
  if (ALGORITHMS.count(algorithm_id) == 0) {
    return "Unknown algorithm '" + algorithm_id + "'. Known: " + known_algorithm_ids();
  }
  if (mission_in_progress()) {
    return "A mission is already running";
  }
  return std::nullopt;
}

void NodeController::serve_pending_start()
{
  if (!pending_start_) {
    return;
  }

  if (robot_is_ready_for(ALGORITHMS.at(pending_start_->algorithm_id))) {
    const std::string algorithm_id = pending_start_->algorithm_id;
    pending_start_.reset();
    start_algorithm(algorithm_id);
    return;
  }

  const bool gave_up_waiting = Clock::now() >= pending_start_->deadline;
  if (gave_up_waiting) {
    RCLCPP_ERROR(
      get_logger(),
      "Robot still not ready after %.0fs, giving up on '%s'. Check that '%s' is active "
      "(ros2 control list_controllers) and, for a Nav2 algorithm, that Nav2 is up",
      ready_timeout_, pending_start_->algorithm_id.c_str(), required_controller_.c_str());
    pending_start_.reset();
    publish_state(RobotState::ERROR);
    return;
  }

  ask_controller_manager();
}

void NodeController::ask_controller_manager()
{
  if (controller_manager_request_in_flight_ || !controller_manager_client_->service_is_ready()) {
    return;
  }

  controller_manager_request_in_flight_ = true;
  controller_manager_client_->async_send_request(
    std::make_shared<ListControllers::Request>(),
    [this](rclcpp::Client<ListControllers>::SharedFuture future) {
      controller_manager_request_in_flight_ = false;
      required_controller_active_ = is_required_controller_active(future.get()->controller);
    });
}

bool NodeController::is_required_controller_active(
  const std::vector<controller_manager_msgs::msg::ControllerState> & controllers) const
{
  return std::any_of(
    controllers.begin(), controllers.end(), [this](const auto & controller) {
      return controller.name == required_controller_ && controller.state == "active";
    });
}

void NodeController::cancel_pending_start()
{
  if (pending_start_) {
    RCLCPP_INFO(get_logger(), "Mission cancelled before the robot was ready");
    pending_start_.reset();
  }
}

void NodeController::start_algorithm(const std::string & algorithm_id)
{
  const Algorithm & algorithm = ALGORITHMS.at(algorithm_id);
  last_algorithm_state_.reset();

  if (!algorithm_process_.start(build_launch_command(algorithm))) {
    RCLCPP_ERROR(get_logger(), "Could not start '%s'", algorithm_id.c_str());
    publish_state(RobotState::ERROR);
    return;
  }

  running_algorithm_ = algorithm;
  RCLCPP_INFO(
    get_logger(), "Started '%s' as pid %d (%s %s)", algorithm_id.c_str(),
    algorithm_process_.pid(), algorithm.package.c_str(), algorithm.launch_file.c_str());
}

void NodeController::stop_algorithm()
{
  halt_robot();
  if (!algorithm_process_.is_running()) {
    return;
  }

  const pid_t pid = algorithm_process_.pid();
  const StopOutcome outcome =
    algorithm_process_.stop(std::chrono::duration<double>(stop_grace_period_));
  if (outcome == StopOutcome::KILLED) {
    RCLCPP_ERROR(
      get_logger(), "pid %d ignored SIGINT for %.1fs, killed it", pid, stop_grace_period_);
  }

  halt_robot();
  running_algorithm_.reset();
  publish_state(RobotState::IDLE);
}

void NodeController::watch_algorithm()
{
  const pid_t pid = algorithm_process_.pid();
  if (!algorithm_process_.exited_on_its_own()) {
    return;
  }

  halt_robot();
  running_algorithm_.reset();

  const bool finished_its_mission = last_algorithm_state_ == RobotState::IDLE;
  if (finished_its_mission) {
    RCLCPP_INFO(get_logger(), "pid %d finished its mission", pid);
    publish_state(RobotState::IDLE);
  } else {
    RCLCPP_ERROR(get_logger(), "pid %d exited without finishing its mission", pid);
    publish_state(RobotState::ERROR);
  }
}

void NodeController::relay_manager_state(const RobotState & message)
{
  manager_state_ = message.state;
  RobotState relayed = message;
  relayed.robot_id = robot_id_;
  robot_state_publisher_->publish(relayed);
}

std::vector<std::string> NodeController::build_launch_command(const Algorithm & algorithm) const
{
  std::vector<std::string> command = {
    "ros2", "launch", algorithm.package, algorithm.launch_file, "robot_id:=" + robot_id_};

  const std::string robot_namespace = namespace_without_slash();
  if (!robot_namespace.empty()) {
    command.push_back("namespace:=" + robot_namespace);
  }
  return command;
}

void NodeController::halt_robot()
{
  publish_zero_velocity();
  if (running_algorithm_ && running_algorithm_->uses_nav2) {
    cancel_navigation_goals();
  }
}

void NodeController::publish_zero_velocity()
{
  cmd_vel_publisher_->publish(Twist());
}

void NodeController::cancel_navigation_goals()
{
  if (navigation_client_->action_server_is_ready()) {
    navigation_client_->async_cancel_all_goals();
  }
}

void NodeController::publish_state(uint8_t state)
{
  RobotState message;
  message.robot_id = robot_id_;
  message.state = state;
  robot_state_publisher_->publish(message);
}

bool NodeController::mission_in_progress() const
{
  return pending_start_.has_value() ||
    (manager_state_ != RobotState::IDLE && manager_state_ != RobotState::ERROR);
}

bool NodeController::robot_is_ready_for(const Algorithm & algorithm) const
{
  const bool joints_ready = required_controller_.empty() || required_controller_active_;
  const bool navigation_ready = !algorithm.uses_nav2 ||
    navigation_client_->action_server_is_ready();
  return joints_ready && navigation_ready;
}

std::string NodeController::namespace_without_slash() const
{
  std::string robot_namespace = get_namespace();
  robot_namespace.erase(0, robot_namespace.find_first_not_of('/'));
  return robot_namespace;
}

}
