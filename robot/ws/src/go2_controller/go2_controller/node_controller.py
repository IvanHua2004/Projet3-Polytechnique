import os
import signal
import subprocess
import time

from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Twist
from go2_controller.algorithms import ALGORITHMS, DEFAULT_ALGORITHM
from go2_msgs.msg import RobotState
from go2_msgs.srv import StartMission, StopMission
import rclpy
from rclpy.node import Node
import rclpy.signals

# How often the controller manager is polled while a start waits for the robot.
READY_POLL_PERIOD_SEC = 0.5
ALGORITHM_WATCH_PERIOD_SEC = 0.5


# Starts and stops mission algorithms on behalf of the web dashboard.
class NodeController(Node):

    def __init__(self):
        super().__init__("node_controller")

        self._robot_id = self.declare_parameter("robot_id", "go2").value
        self._stop_grace_period = self.declare_parameter("stop_grace_period", 1.0).value

        # Controller that must be active before a mission starts; empty skips
        # the check. The wait is long because robot.launch.py holds that
        # spawner behind a TimerAction.
        self._required_controller = self.declare_parameter(
            "required_controller", "joint_group_effort_controller").value
        self._ready_timeout = self.declare_parameter("ready_timeout", 60.0).value
        self._algorithm_process = None
        self._last_algorithm_state = None
        self._pending_start = None
        self._ready_future = None
        self._cmd_vel_publisher = self.create_publisher(Twist, "cmd_vel", 10)
        self._robot_state_publisher = self.create_publisher(RobotState, "robot_state", 10)
        self._controllers_client = self.create_client(
            ListControllers, "controller_manager/list_controllers")

        self.create_subscription(
            RobotState, "algorithm_state", self._relay_algorithm_state, 10)

        self.create_service(StartMission, "start_mission", self._handle_start_mission)
        self.create_service(StopMission, "stop_mission", self._handle_stop_mission)
        self.create_timer(READY_POLL_PERIOD_SEC, self._serve_pending_start)
        self.create_timer(ALGORITHM_WATCH_PERIOD_SEC, self._watch_algorithm)

    def shutdown(self):
        self._cancel_pending_start()
        if self._algorithm_process is not None:
            self._stop_algorithm()

    def _handle_start_mission(self, request, response):
        algorithm_id = request.algorithm_id or DEFAULT_ALGORITHM
        response.success = False

        if request.robot_id and request.robot_id != self._robot_id:
            response.message = (
                f"This is robot '{self._robot_id}', not '{request.robot_id}'")
        elif algorithm_id not in ALGORITHMS:
            response.message = (
                f"Unknown algorithm '{algorithm_id}'. Known: {sorted(ALGORITHMS)}")
        elif self._algorithm_process is not None or self._pending_start is not None:
            response.message = "A mission is already running"
        else:
            self._pending_start = (algorithm_id, time.monotonic() + self._ready_timeout)
            response.success = True
            response.message = f"Mission '{algorithm_id}' accepted"

        # Two call sites on purpose: rclpy ties a severity to the line that logs,
        # and raises if one line logs at two severities, killing the node.
        if response.success:
            self.get_logger().info(f"start_mission: {response.message}")
        else:
            self.get_logger().warning(f"start_mission: {response.message}")
        return response

    # Always succeeds: stopping a robot that is already stopped is not an error.
    def _handle_stop_mission(self, request, response):
        was_running = self._algorithm_process is not None or self._pending_start is not None
        self._cancel_pending_start()
        self._stop_algorithm()

        response.success = True
        response.message = "Mission stopped" if was_running else "No mission was running"
        self.get_logger().info(f"stop_mission: {response.message}")
        return response

    def _relay_algorithm_state(self, message):
        if self._algorithm_process is not None:
            self._last_algorithm_state = message.state
            self._publish_state(message.state)

    def _watch_algorithm(self):
        process = self._algorithm_process
        if process is None or process.poll() is None:
            return

        self._algorithm_process = None
        self._publish_zero_velocity()
        if self._last_algorithm_state == RobotState.IDLE:
            self.get_logger().info(f"pid {process.pid} finished its mission")
            self._publish_state(RobotState.IDLE)
        else:
            self.get_logger().error(f"pid {process.pid} exited without finishing its mission")
            self._publish_state(RobotState.ERROR)

    def _cancel_pending_start(self):
        if self._pending_start is not None:
            self.get_logger().info("Mission cancelled before the robot was ready")
            self._pending_start = None
            self._ready_future = None

    def _serve_pending_start(self):
        if self._pending_start is None:
            return

        algorithm_id, deadline = self._pending_start

        if self._robot_is_drivable():
            self._pending_start = None
            self._start_algorithm(algorithm_id)
        elif time.monotonic() >= deadline:
            self._pending_start = None
            self._ready_future = None
            self.get_logger().error(
                f"Robot still not drivable after {self._ready_timeout:.0f}s, "
                f"giving up on '{algorithm_id}'. Check that the simulation is up and that "
                f"'{self._required_controller}' is active: ros2 control list_controllers")
            self._publish_state(RobotState.ERROR)

    # Whether the controller that moves the joints is active yet. Spread over
    # two timer ticks rather than blocking: this runs on the executor's own
    # thread, and a future of that executor cannot complete while we hold it.
    def _robot_is_drivable(self):
        if not self._required_controller:
            return True

        if self._ready_future is None:
            if not self._controllers_client.service_is_ready():
                return False
            self._ready_future = self._controllers_client.call_async(ListControllers.Request())
            return False

        if not self._ready_future.done():
            return False

        response = self._ready_future.result()
        self._ready_future = None
        return any(
            controller.name == self._required_controller and controller.state == "active"
            for controller in response.controller
        )

    def _start_algorithm(self, algorithm_id):
        algorithm = ALGORITHMS[algorithm_id]
        self._last_algorithm_state = None

        # Its own process group, so the stop signal reaches ros2 launch and
        # every node it spawned, but not this controller.
        self._algorithm_process = subprocess.Popen(
            ["ros2", "launch", algorithm.package, algorithm.launch_file],
            start_new_session=True,
        )
        self.get_logger().info(
            f"Started '{algorithm_id}' as pid {self._algorithm_process.pid} "
            f"({algorithm.package} {algorithm.launch_file})")

    def _stop_algorithm(self):
        self._publish_zero_velocity()

        process = self._algorithm_process
        self._algorithm_process = None
        if process is None:
            return

        self._signal_process_group(process, signal.SIGINT)
        try:
            process.wait(timeout=self._stop_grace_period)
        except subprocess.TimeoutExpired:
            self.get_logger().error(
                f"pid {process.pid} ignored SIGINT for {self._stop_grace_period}s, killing it")
            self._signal_process_group(process, signal.SIGKILL)
            process.wait()

        # Again, now nothing is left alive to publish a velocity after ours.
        self._publish_zero_velocity()
        self._publish_state(RobotState.IDLE)

    def _signal_process_group(self, process, signal_number):
        try:
            os.killpg(os.getpgid(process.pid), signal_number)
        except ProcessLookupError:
            # Already gone, which is the outcome we wanted anyway.
            pass

    def _publish_zero_velocity(self):
        # One message is enough: the publisher is reliable and long discovered.
        self._cmd_vel_publisher.publish(Twist())

    def _publish_state(self, state):
        self._robot_state_publisher.publish(RobotState(robot_id=self._robot_id, state=state))


def _raise_keyboard_interrupt(signal_number, frame):
    raise KeyboardInterrupt


def main(args=None):
    # SignalHandlerOptions.NO: the default shuts the context down at once, and
    # a dead context cannot publish the zero velocity that stops the robot.
    rclpy.init(args=args, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)

    # ros2 launch sends SIGINT, docker stop SIGTERM. One KeyboardInterrupt for
    # both gives a single shutdown path.
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)

    node = NodeController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
