# Bridge between the website backend and the robot's ROS 2 graph. A Socket.IO
# client of the backend and a ROS 2 node at once; no HTTP server on this side.
#
#   dashboard --POST--> backend --"start_mission"--> node_controller
#                                                           |
#                                           subprocess: ros2 launch <algorithm>
#                                                           |
#   dashboard <--"state_update"-- backend <---------- /robot_state
#
# python-socketio runs each handler on its own thread, so handlers only queue a
# command; a ROS timer drains it, keeping the subprocess, the publisher and
# _algorithm_process in one thread. Emitting needs no queue: it is thread safe.

import os
import queue
import signal
import subprocess
import threading
import time

from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Twist
from go2_controller.algorithms import ALGORITHMS, DEFAULT_ALGORITHM
from go2_msgs.msg import RobotState
import rclpy
from rclpy.node import Node
import rclpy.signals
import socketio

# go2_msgs says EXPLORING where the API contract says MOVING.
STATE_NAMES = {
    RobotState.IDLE: "IDLE",
    RobotState.EXPLORING: "MOVING",
    RobotState.RETURNING: "RETURNING",
    RobotState.ERROR: "ERROR",
    RobotState.IDENTIFYING: "IDENTIFYING",
}

# Retry delay. The simulation and the website start independently, so an
# unreachable backend is normal at boot, not an error.
RECONNECT_DELAY_SEC = 2.0

# Queue drain period. Fast enough that "end mission" feels immediate.
COMMAND_POLL_PERIOD_SEC = 0.05

# How often the controller manager is polled. Twice a second is plenty.
READY_POLL_PERIOD_SEC = 0.5


# Starts and stops mission algorithms on behalf of the web dashboard.
class NodeController(Node):

    def __init__(self):
        super().__init__("node_controller")

        self._backend_url = self.declare_parameter(
            "backend_url", "http://127.0.0.1:5050").value
        self._robot_id = self.declare_parameter("robot_id", "go2").value
        self._stop_grace_period = self.declare_parameter("stop_grace_period", 1.0).value

        # Controller that must be active before a mission starts; empty skips
        # the check. The wait is long because robot.launch.py holds that
        # spawner behind a TimerAction.
        self._required_controller = self.declare_parameter(
            "required_controller", "joint_group_effort_controller").value
        self._ready_timeout = self.declare_parameter("ready_timeout", 60.0).value

        # The one handover point between the two threads; everything else
        # here belongs to the ROS executor thread.
        self._commands = queue.Queue()
        self._algorithm_process = None
        self._last_state_sent = None

        # (algorithm_id, deadline) while waiting for the robot to be drivable.
        self._pending_start = None
        self._next_ready_check = 0.0
        self._ready_future = None

        # Relative names, so a namespaced launch moves them with the robot.
        self._cmd_vel_publisher = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(RobotState, "robot_state", self._forward_state, 10)
        self.create_timer(COMMAND_POLL_PERIOD_SEC, self._run_pending_commands)
        self._controllers_client = self.create_client(
            ListControllers, "controller_manager/list_controllers")

        self._sio = socketio.Client()
        self._sio.on("connect", self._on_connect)
        self._sio.on("disconnect", self._on_disconnect)
        self._sio.on("start_mission", self._on_start_mission)
        self._sio.on("stop_mission", self._on_stop_mission)

        # A background thread, so the node still comes up with no website yet.
        threading.Thread(target=self._connect_forever, daemon=True).start()

    # Called from main's finally block: stopping the controller must also stop
    # the robot, or Ctrl-C leaves an algorithm walking with nobody to stop it.
    def shutdown(self):
        self._cancel_pending_start()
        if self._algorithm_process is not None:
            self._stop_algorithm()
        if self._sio.connected:
            self._sio.disconnect()

    # Socket.IO thread. Nothing here may touch a ROS object.

    def _connect_forever(self):
        while rclpy.ok():
            try:
                self._sio.connect(self._backend_url)
                # connect() returns after the handshake; wait() blocks until
                # the client gives up, across its own reconnections.
                self._sio.wait()
            except socketio.exceptions.ConnectionError as error:
                self.get_logger().warning(
                    f"Backend unreachable at {self._backend_url} ({error}), "
                    f"retrying in {RECONNECT_DELAY_SEC:.0f}s")
                time.sleep(RECONNECT_DELAY_SEC)

    def _on_connect(self):
        self.get_logger().info(f"Connected to the website backend at {self._backend_url}")

    def _on_disconnect(self):
        self.get_logger().warning("Disconnected from the website backend")

    def _on_start_mission(self, data=None):
        algorithm_id = (data or {}).get("algorithmId") or DEFAULT_ALGORITHM
        self.get_logger().info(f"Received start_mission for algorithm '{algorithm_id}'")
        self._commands.put(("start", algorithm_id))

    def _on_stop_mission(self, data=None):
        self.get_logger().info("Received stop_mission")
        self._commands.put(("stop", None))

    # ROS executor thread.

    def _run_pending_commands(self):
        while True:
            try:
                command, argument = self._commands.get_nowait()
            except queue.Empty:
                break

            if command == "start":
                self._accept_start(argument)
            else:
                self._cancel_pending_start()
                self._stop_algorithm()

        self._serve_pending_start()

    # Take a start_mission and hold it until the robot can act on it. The
    # dashboard's button works long before required_controller is spawned, and
    # a gait nothing executes throws the robot over once it catches up.
    def _accept_start(self, algorithm_id):
        if self._algorithm_process is not None or self._pending_start is not None:
            self.get_logger().warning("A mission is already running, ignoring start_mission")
            return

        self._pending_start = (algorithm_id, time.monotonic() + self._ready_timeout)
        self._next_ready_check = 0.0
        self.get_logger().info(f"Mission '{algorithm_id}' accepted, waiting for the robot")

    def _cancel_pending_start(self):
        if self._pending_start is not None:
            self.get_logger().info("Mission cancelled before the robot was ready")
            self._pending_start = None
            self._ready_future = None

    def _serve_pending_start(self):
        if self._pending_start is None:
            return

        now = time.monotonic()
        if now < self._next_ready_check:
            return
        self._next_ready_check = now + READY_POLL_PERIOD_SEC

        algorithm_id, deadline = self._pending_start

        if self._robot_is_drivable():
            self._pending_start = None
            self._start_algorithm(algorithm_id)
        elif now >= deadline:
            self._pending_start = None
            self._ready_future = None
            self.get_logger().error(
                f"Robot still not drivable after {self._ready_timeout:.0f}s, "
                f"giving up on '{algorithm_id}'. Check that the simulation is up and that "
                f"'{self._required_controller}' is active: ros2 control list_controllers")
            self._emit_state("ERROR")

    # Whether the controller that moves the joints is active yet. Spread over
    # several calls rather than blocking: this runs in the executor's own timer,
    # and a future of that executor could never complete while we hold it.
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
        algorithm = ALGORITHMS.get(algorithm_id)
        if algorithm is None:
            self.get_logger().error(
                f"Unknown algorithm id '{algorithm_id}'. Known ids: {sorted(ALGORITHMS)}")
            return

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
\        self._publish_zero_velocity()

        process = self._algorithm_process
        self._algorithm_process = None

        if process is None:
            self.get_logger().warning("No mission running, nothing to stop")
            self._emit_state("IDLE")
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

        # Likewise: a killed algorithm never publishes its own IDLE.
        self._emit_state("IDLE")
        self.get_logger().info("Mission stopped")

    def _signal_process_group(self, process, signal_number):
        try:
            os.killpg(os.getpgid(process.pid), signal_number)
        except ProcessLookupError:
            # Already gone, which is the outcome we wanted anyway.
            pass

    def _publish_zero_velocity(self):
        # One message is enough: the publisher is reliable and long discovered.
        self._cmd_vel_publisher.publish(Twist())

    def _forward_state(self, message):
        self._emit_state(
            STATE_NAMES.get(message.state, "ERROR"),
            robot_id=message.robot_id or self._robot_id,
        )

    def _emit_state(self, state, robot_id=None):
        if not self._sio.connected:
            self.get_logger().warning(f"Backend not connected, dropping state '{state}'")
            return

        self._sio.emit("state_update", {"id": robot_id or self._robot_id, "state": state})

        # The state repeats once a second, so only transitions are worth a log.
        if state != self._last_state_sent:
            self.get_logger().info(f"Sent state_update '{state}'")
            self._last_state_sent = state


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
