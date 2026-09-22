"""Bridge between the website backend and the robot's ROS 2 graph.

This node runs inside the robot container, next to the simulation. It is two
things at once: a Socket.IO *client* of the website backend, and an ordinary
ROS 2 node. There is no HTTP server on this side, which is what
website/docs/api-contract.md means by "WebSocket only - no HTTP on this side".

    dashboard --POST /api/mission/start--> backend
                                             |
                                    emit "start_mission"
                                             v
                                       node_controller
                                             |
                             subprocess: ros2 launch <algorithm>
                                             |
                                       /robot_state
                                             v
    dashboard <--"state_update"-- backend <--+ emit "state_update"

The Socket.IO client and the ROS executor do not share a thread, and the
handover between them is the delicate part of this file.

python-socketio starts a *new* thread for every message it receives, and it
does not serialise them: two events arriving together run their handlers side
by side. So the handlers below do one thing and return, and that one thing is
the only operation guaranteed to be safe from any thread - putting a command on
a queue. A timer on the ROS executor thread drains it, which is what leaves
_algorithm_process, the publisher and the subprocess calls in one thread's
hands.

Doing the work in the handlers instead breaks three ways:

  * _start_algorithm checks whether a mission is running before starting one.
    Two handlers in parallel both pass that check, two `ros2 launch` processes
    start, one pid is remembered, and the robot walks on with nobody left able
    to stop the other.
  * rclpy's default executor is single threaded by design; publishing from a
    thread it does not own, while it is in its own wait set, is unsupported.
  * _stop_algorithm waits up to a second for a process to die. Spending that
    second inside the Socket.IO library stops it reading the socket, and the
    backend's ping timeout is what decides how long that stays harmless.

The other direction needs no queue: socketio.Client.emit is thread safe, so the
/robot_state subscription emits straight from the executor thread.
"""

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

# go2_msgs and the API contract disagree on one name: the message calls a
# running mission EXPLORING, the contract calls it MOVING. This table is the
# single place that difference lives, so neither side has to know about it.
STATE_NAMES = {
    RobotState.IDLE: "IDLE",
    RobotState.EXPLORING: "MOVING",
    RobotState.RETURNING: "RETURNING",
    RobotState.ERROR: "ERROR",
    RobotState.IDENTIFYING: "IDENTIFYING",
}

# How long to wait between two attempts at reaching a backend that is not up
# yet. The simulation and the website start independently, so this is the
# normal case at boot, not an error.
RECONNECT_DELAY_SEC = 2.0

# How often the queue filled by the Socket.IO thread is drained. Fast enough
# that "end mission" feels immediate, cheap enough to run forever on an empty
# queue.
COMMAND_POLL_PERIOD_SEC = 0.05

# How often the controller manager is asked whether the robot can move yet.
# Twice a second is plenty for something that takes tens of seconds to become
# true, and it keeps the service traffic negligible.
READY_POLL_PERIOD_SEC = 0.5


class NodeController(Node):
    """Starts and stops mission algorithms on behalf of the web dashboard."""

    def __init__(self):
        super().__init__("node_controller")

        self._backend_url = self.declare_parameter(
            "backend_url", "http://127.0.0.1:5050").value
        self._robot_id = self.declare_parameter("robot_id", "go2").value
        self._stop_grace_period = self.declare_parameter("stop_grace_period", 1.0).value

        # Which ros2_control controller has to be active before a mission may
        # start, and how long to wait for it. Empty skips the check, for a
        # robot not driven through ros2_control. The timeout is long on
        # purpose: robot.launch.py holds that controller's spawner behind a
        # TimerAction(period=30.0), so anything shorter would give up on a
        # robot that is merely still starting.
        self._required_controller = self.declare_parameter(
            "required_controller", "joint_group_effort_controller").value
        self._ready_timeout = self.declare_parameter("ready_timeout", 60.0).value

        # The one handover point between the two threads: the Socket.IO
        # handlers below put commands in, the timer takes them out. Everything
        # else in this class belongs to the ROS executor thread alone.
        self._commands = queue.Queue()
        self._algorithm_process = None
        self._last_state_sent = None

        # A start that is waiting for the robot to become drivable:
        # (algorithm_id, deadline). See _serve_pending_start.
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

        # Connecting from a background thread means the node still comes up
        # when the website is not running yet, and keeps retrying, instead of
        # dying at startup and taking the whole launch file with it.
        threading.Thread(target=self._connect_forever, daemon=True).start()

    def shutdown(self):
        """Leave nothing running behind us.

        Called from main's finally block, so that stopping the controller also
        stops the robot. Without it, Ctrl-C on the launch file would kill the
        controller and leave an algorithm walking with nobody left to stop it.
        """
        self._cancel_pending_start()
        if self._algorithm_process is not None:
            self._stop_algorithm()
        if self._sio.connected:
            self._sio.disconnect()

    # ------------------------------------------------------------------
    # Socket.IO thread. Nothing here may touch a ROS object.
    # ------------------------------------------------------------------

    def _connect_forever(self):
        while rclpy.ok():
            try:
                self._sio.connect(self._backend_url)
                # connect() returns as soon as the handshake is done. wait()
                # blocks for as long as the connection lives, including across
                # the client's own automatic reconnections, and only returns
                # once it has given up for good.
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

    # ------------------------------------------------------------------
    # ROS executor thread.
    # ------------------------------------------------------------------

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

    def _accept_start(self, algorithm_id):
        """Take a start_mission, and hold it until the robot can act on it.

        Not started outright, because the dashboard's button is reachable long
        before the robot can walk. CHAMP subscribes to cmd_vel within a couple
        of seconds, but what actually moves the legs is the controller named by
        required_controller, and robot.launch.py does not spawn it until 30 s
        in. An algorithm launched in between drives a gait that nothing
        executes, and when the controller does activate it is handed a stride
        already in full swing against joints that have not moved at all: the
        effort loops close that gap as fast as they can and throw the robot
        over. Measured on 22 September 2026: mission started at t+15 s,
        controller active at t+35 s, robot down.
        """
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

    def _robot_is_drivable(self):
        """Whether the controller that moves the joints is active yet.

        Spread over several calls rather than waiting for the answer, because
        this runs inside the executor's own timer: blocking here would freeze
        the node, and a future belonging to this executor could never complete
        while we hold it. So one call sends the request and a later one reads
        it.
        """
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

        # start_new_session puts ros2 launch and every node it spawns in their
        # own process group. That group is what gets signalled on stop, and
        # keeping it separate is what stops that signal from also reaching this
        # controller, which shares its group with whatever launched it.
        self._algorithm_process = subprocess.Popen(
            ["ros2", "launch", algorithm.package, algorithm.launch_file],
            start_new_session=True,
        )
        self.get_logger().info(
            f"Started '{algorithm_id}' as pid {self._algorithm_process.pid} "
            f"({algorithm.package} {algorithm.launch_file})")

    def _stop_algorithm(self):
        # The zero velocity goes out first, before any waiting at all. R.F.2
        # allows one second to bring the robot to a halt, and none of that
        # budget should be spent waiting for a process to notice a signal.
        self._publish_zero_velocity()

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

        # Again, now that nothing is left alive to publish a forward velocity
        # after ours. The algorithm sends its own zero Twist on the way out, but
        # only when it was given the chance to shut down cleanly.
        self._publish_zero_velocity()

        # Likewise for the state. The algorithm publishes IDLE as it exits and
        # that reaches the dashboard through _forward_state, but a killed one
        # never gets to, and the dashboard must not be left showing a mission
        # that is over. Saying it twice costs nothing.
        self._emit_state("IDLE")
        self.get_logger().info("Mission stopped")

    def _signal_process_group(self, process, signal_number):
        try:
            os.killpg(os.getpgid(process.pid), signal_number)
        except ProcessLookupError:
            # Already gone, which is the outcome we wanted anyway.
            pass

    def _publish_zero_velocity(self):
        # One message is enough: the publisher is reliable, and it was created
        # at startup, so discovery with the gait controller completed long
        # before any mission started.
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

        # The algorithm repeats its state once a second as a heartbeat, so only
        # the transitions are worth a line in the log.
        if state != self._last_state_sent:
            self.get_logger().info(f"Sent state_update '{state}'")
            self._last_state_sent = state


def _raise_keyboard_interrupt(signal_number, frame):
    raise KeyboardInterrupt


def main(args=None):
    # SignalHandlerOptions.NO, for the same reason the algorithm disables
    # rclpy's handler: the default one shuts the context down the moment the
    # signal arrives, and a dead context can neither publish the zero velocity
    # that stops the robot nor tell the backend the mission is over.
    rclpy.init(args=args, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)

    # ros2 launch sends SIGINT, but `docker stop` sends SIGTERM, whose default
    # action is to kill the process outright. Turning it into the same
    # KeyboardInterrupt gives both one shutdown path.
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
