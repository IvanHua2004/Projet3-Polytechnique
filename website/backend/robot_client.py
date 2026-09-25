# The backend's only link to the robot: its rosbridge server, through roslibpy

import logging

import roslibpy

from constants.robot_state import STATE_NAMES, RobotState
from constants.server import CONNECT_TIMEOUT_SEC, RECONNECT_MAX_DELAY_SEC, SERVICE_TIMEOUT_SEC

logger = logging.getLogger(__name__)


class RobotUnavailable(Exception):
    """The robot could not be reached, or did not answer in time."""


class RobotClient:

    def __init__(self, host, port):
        self._host = host
        self._port = port
        self._ros = roslibpy.Ros(host=host, port=port)
        self._ros.factory.maxDelay = RECONNECT_MAX_DELAY_SEC
        self._start = roslibpy.Service(self._ros, "/start_mission", "go2_msgs/srv/StartMission")
        self._stop = roslibpy.Service(self._ros, "/stop_mission", "go2_msgs/srv/StopMission")
        self._state = roslibpy.Topic(self._ros, "/robot_state", "go2_msgs/msg/RobotState")

    # Returns even if the robot is down; roslibpy keeps retrying in the background.
    def connect(self, on_state):
        self._state.subscribe(lambda message: self._forward_state(message, on_state))
        try:
            self._ros.run(timeout=CONNECT_TIMEOUT_SEC)
            logger.info("Connected to the robot's rosbridge at %s:%s", self._host, self._port)
        except Exception:  # roslibpy raises a bare Exception on timeout.
            logger.warning(
                "Robot's rosbridge not reachable at %s:%s yet, retrying in the background",
                self._host, self._port)

    def start_mission(self, robot_id, algorithm_id):
        return self._call(self._start, {"robot_id": robot_id, "algorithm_id": algorithm_id})

    def stop_mission(self, robot_id):
        return self._call(self._stop, {"robot_id": robot_id})

    # Returns the robot's (success, message).
    def _call(self, service, request):
        if not self._ros.is_connected:
            raise RobotUnavailable(f"Robot's rosbridge not reachable at {self._host}:{self._port}")
        try:
            response = service.call(roslibpy.ServiceRequest(request), timeout=SERVICE_TIMEOUT_SEC)
        except Exception as error:  # timeout, or the service does not exist
            raise RobotUnavailable(f"Robot did not answer {service.name}: {error}") from error
        return response["success"], response["message"]

    @staticmethod
    def _forward_state(message, on_state):
        state = STATE_NAMES.get(message.get("state"), RobotState.ERROR)
        on_state(message.get("robot_id", ""), state)
