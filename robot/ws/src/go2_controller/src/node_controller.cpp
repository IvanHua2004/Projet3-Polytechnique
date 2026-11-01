#include "go2_controller/node_controller.hpp"

#include <algorithm>

namespace go2_controller
{

namespace
{

constexpr auto PENDING_START_CHECK_PERIOD = std::chrono::milliseconds(500);
constexpr auto ALGORITHM_WATCH_PERIOD = std::chrono::milliseconds(500);
constexpr auto JOINT_CONTROLLER_WATCH_PERIOD = std::chrono::milliseconds(500);
// robot_state is otherwise only published on a change, so an idle robot would stay silent.
// The backend marks a robot OFFLINE after a few missed beats (OFFLINE_TIMEOUT_SEC).
constexpr auto HEARTBEAT_PERIOD = std::chrono::seconds(1);
constexpr auto IDENTIFY_PERIOD = std::chrono::milliseconds(20);
constexpr auto DEFAULT_ROBOT_ID = "go2_1";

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
  stop_identify();
  cancel_pending_start();
  if (algorithm_process_.is_running()) {
    stop_algorithm();
  }
}

void NodeController::declare_parameters()
{
  robot_id_ = declare_parameter("robot_id", std::string());
  if (robot_id_.empty()) {
    robot_id_ = namespace_without_slash().empty() ? DEFAULT_ROBOT_ID : namespace_without_slash();
  }
  current_state_.robot_id = robot_id_;
  current_state_.state = RobotState::IDLE;
  robot_frame_ = namespace_without_slash().empty() ?
    "base_footprint" : namespace_without_slash() + "/base_footprint";

  stop_grace_period_ = declare_parameter("stop_grace_period", 1.0);
  required_controller_ = declare_parameter(
    "required_controller", std::string("joint_group_effort_controller"));
  ready_timeout_ = declare_parameter("ready_timeout", 60.0);

  identify_gesture_.duration = declare_parameter("identify_duration", 3.0);
  identify_gesture_.amplitude = declare_parameter("identify_amplitude", 0.25);
  identify_gesture_.frequency = declare_parameter("identify_frequency", 1.0);
  identify_max_speedup_ = declare_parameter("identify_max_speedup", 3.5);
}

void NodeController::create_ros_interfaces()
{
  const std::string mission_prefix = "/" + robot_id_ + "/";

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  cmd_vel_publisher_ = create_publisher<Twist>("cmd_vel", 10);
  body_pose_publisher_ = create_publisher<Pose>("body_pose", 10);
  robot_state_publisher_ = create_publisher<RobotState>(mission_prefix + "robot_state", 10);

  algorithm_state_subscription_ = create_subscription<RobotState>(
    "algorithm_state", 10,
    [this](const RobotState & message) {relay_algorithm_state(message);});

  controller_manager_client_ =
    create_client<ListControllers>("controller_manager/list_controllers");
  navigation_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

  // Deferred-response callback: answered with send_response once the algorithm is launched.
  start_mission_service_ = create_service<StartMission>(
    mission_prefix + "start_mission",
    [this](
      const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<StartMission::Request> request) {
      handle_start_mission(request_header, request);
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

  pending_start_timer_ =
    create_wall_timer(PENDING_START_CHECK_PERIOD, [this] {serve_pending_start();});
  joint_controller_watch_timer_ =
    create_wall_timer(JOINT_CONTROLLER_WATCH_PERIOD, [this] {watch_joint_controller();});
  algorithm_watch_timer_ =
    create_wall_timer(ALGORITHM_WATCH_PERIOD, [this] {watch_algorithm();});
  heartbeat_timer_ = create_wall_timer(HEARTBEAT_PERIOD, [this] {publish_current_state();});
  publish_current_state();
}

void NodeController::handle_start_mission(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<StartMission::Request> request)
{
  const std::string algorithm_id =
    request->algorithm_id.empty() ? DEFAULT_ALGORITHM : request->algorithm_id;

  const std::optional<std::string> refusal = refusal_reason(*request, algorithm_id);
  if (refusal) {
    RCLCPP_WARN(get_logger(), "start_mission: %s", refusal->c_str());
    answer_start_mission(request_header, false, *refusal);
    return;
  }

  pending_start_ =
    PendingStart{algorithm_id, seconds_from_now(ready_timeout_), request_header};

  RCLCPP_INFO(
    get_logger(), "start_mission: '%s' waiting for the robot to be ready", algorithm_id.c_str());
  publish_state(RobotState::STARTING);
}

void NodeController::handle_stop_mission(
  const std::shared_ptr<StopMission::Request>,
  std::shared_ptr<StopMission::Response> response)
{
  const bool was_in_progress = mission_in_progress();
  const bool was_identifying = is_identifying();
  stop_identify();
  cancel_pending_start();
  stop_algorithm();

  response->success = true;
  if (was_in_progress) {
    response->message = "Mission stopped";
  } else if (was_identifying) {
    response->message = "Identify stopped";
  } else {
    response->message = "No mission was running";
  }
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
  if (is_identifying()) {
    return "The robot is identifying itself";
  }
  return std::nullopt;
}

void NodeController::handle_identify(
  const std::shared_ptr<SelfIdentify::Request> request,
  std::shared_ptr<SelfIdentify::Response> response)
{
  const std::optional<std::string> refusal = identify_refusal_reason(*request);
  if (refusal) {
    RCLCPP_WARN(get_logger(), "identify: %s", refusal->c_str());
    response->success = false;
    response->message = *refusal;
    return;
  }

  start_identify();
  response->success = true;
  response->message = "Identifying";
  RCLCPP_INFO(get_logger(), "identify: wiggling for %.1fs", identify_gesture_.duration);
}

std::optional<std::string> NodeController::identify_refusal_reason(
  const SelfIdentify::Request & request) const
{
  const bool addressed_to_another_robot =
    !request.robot_id.empty() && request.robot_id != robot_id_;
  if (addressed_to_another_robot) {
    return "This is robot '" + robot_id_ + "', not '" + request.robot_id + "'";
  }
  if (mission_in_progress()) {
    return "A mission is running";
  }
  if (is_identifying()) {
    return "Already identifying";
  }
  if (!joints_ready()) {
    return "The robot is not ready yet: '" + required_controller_ + "' is not active";
  }
  return std::nullopt;
}

void NodeController::start_identify()
{
  identify_progress_ = IdentifyProgress{0.0, Clock::now(), now()};
  publish_state(RobotState::IDENTIFYING);
  identify_timer_ = create_wall_timer(IDENTIFY_PERIOD, [this] {play_identify();});
}

void NodeController::play_identify()
{
  if (!identify_progress_) {
    return;
  }
  // The gesture follows wall time, so the operator sees it last what it should. But a
  // simulation runs slower than real time, and to the robot a wall-timed wiggle is that much
  // faster: past a point the legs twitch and the body never rolls. So it advances no faster
  // than identify_max_speedup times the robot's own clock, and stretches instead.
  const Clock::time_point wall_time = Clock::now();
  const rclcpp::Time node_time = now();
  const double wall_step =
    std::chrono::duration<double>(wall_time - identify_progress_->last_wall_time).count();
  const double node_step = (node_time - identify_progress_->last_node_time).seconds();
  identify_progress_->elapsed +=
    std::clamp(node_step * identify_max_speedup_, 0.0, wall_step);
  identify_progress_->last_wall_time = wall_time;
  identify_progress_->last_node_time = node_time;

  if (identify_progress_->elapsed >= identify_gesture_.duration) {
    stop_identify();
    return;
  }
  body_pose_publisher_->publish(identify_pose(identify_gesture_, identify_progress_->elapsed));
}

void NodeController::stop_identify()
{
  if (!is_identifying()) {
    return;
  }
  // Cancelled rather than reset: this can run inside the timer's own callback.
  identify_timer_->cancel();
  identify_progress_.reset();
  body_pose_publisher_->publish(Pose());
  publish_state(RobotState::IDLE);
}

bool NodeController::is_identifying() const
{
  return identify_progress_.has_value();
}

void NodeController::serve_pending_start()
{
  if (!pending_start_) {
    return;
  }

  const std::string algorithm_id = pending_start_->algorithm_id;
  if (robot_is_ready_for(ALGORITHMS.at(algorithm_id))) {
    const bool started = start_algorithm(algorithm_id);
    answer_pending_start(
      started, started ?
      "Mission '" + algorithm_id + "' started" :
      "Could not launch '" + algorithm_id + "'");
    return;
  }

  const bool gave_up_waiting = Clock::now() >= pending_start_->deadline;
  if (gave_up_waiting) {
    const std::string reason =
      "Robot still not ready after " + std::to_string(static_cast<int>(ready_timeout_)) +
      "s, gave up on '" + algorithm_id + "'. Check that '" + required_controller_ +
      "' is active and, for a Nav2 algorithm, that Nav2 is up";
    RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
    answer_pending_start(false, reason);
    // Not a robot fault, and the caller has the reason: IDLE so the mission can be retried.
    publish_state(RobotState::IDLE);
    return;
  }

  ask_controller_manager();
}

void NodeController::watch_joint_controller()
{
  // A pending start asks for itself; this covers identify, which needs the legs driven too.
  if (!pending_start_ && !joints_ready()) {
    ask_controller_manager();
  }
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
      const bool was_ready = joints_ready();
      required_controller_active_ = is_required_controller_active(future.get()->controller);
      if (joints_ready() != was_ready) {
        // Not left to the heartbeat: the dashboard unlocks the robot on this.
        publish_current_state();
      }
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
    answer_pending_start(false, "Mission cancelled before the robot was ready");
    publish_state(RobotState::IDLE);
  }
}

void NodeController::answer_pending_start(bool success, const std::string & message)
{
  const std::shared_ptr<rmw_request_id_t> request_header = pending_start_->request_header;
  pending_start_.reset();
  answer_start_mission(request_header, success, message);
}

void NodeController::answer_start_mission(
  const std::shared_ptr<rmw_request_id_t> & request_header, bool success,
  const std::string & message)
{
  StartMission::Response response;
  response.success = success;
  response.message = message;
  start_mission_service_->send_response(*request_header, response);
}

bool NodeController::start_algorithm(const std::string & algorithm_id)
{
  const Algorithm & algorithm = ALGORITHMS.at(algorithm_id);
  last_algorithm_state_.reset();

  if (!algorithm_process_.start(build_launch_command(algorithm))) {
    RCLCPP_ERROR(get_logger(), "Could not start '%s'", algorithm_id.c_str());
    publish_state(RobotState::ERROR);
    return false;
  }

  running_algorithm_ = algorithm;
  RCLCPP_INFO(
    get_logger(), "Started '%s' as pid %d (%s %s)", algorithm_id.c_str(),
    algorithm_process_.pid(), algorithm.package.c_str(), algorithm.launch_file.c_str());
  return true;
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

void NodeController::relay_algorithm_state(const RobotState & message)
{
  if (!algorithm_process_.is_running()) {
    return;
  }
  last_algorithm_state_ = message.state;

  current_state_ = message;
  current_state_.robot_id = robot_id_;
  publish_current_state();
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
  current_state_ = RobotState();
  current_state_.robot_id = robot_id_;
  current_state_.state = state;
  publish_current_state();
}

void NodeController::publish_current_state()
{
  RobotState message = current_state_;
  // A robot whose legs are not driven yet is there, but can neither walk nor identify itself.
  if (message.state == RobotState::IDLE && !joints_ready()) {
    message.state = RobotState::NOT_READY;
  }
  message.has_pose = read_pose(message.pose);
  robot_state_publisher_->publish(message);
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
  return algorithm_process_.is_running() || pending_start_.has_value();
}

bool NodeController::robot_is_ready_for(const Algorithm & algorithm) const
{
  const bool navigation_ready = !algorithm.uses_nav2 ||
    navigation_client_->action_server_is_ready();
  return joints_ready() && navigation_ready;
}

bool NodeController::joints_ready() const
{
  return required_controller_.empty() || required_controller_active_;
}

std::string NodeController::namespace_without_slash() const
{
  std::string robot_namespace = get_namespace();
  robot_namespace.erase(0, robot_namespace.find_first_not_of('/'));
  return robot_namespace;
}

}
