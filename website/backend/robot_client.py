# The backend's only link to the robots: their rosbridge server, through roslibpy

import logging
import math
import threading
import time
from typing import NamedTuple

import roslibpy

from constants.map import MAP_MESSAGE_TYPE, MAP_THROTTLE_MS, MAP_TOPIC
from constants.robot_state import STATE_NAMES, RobotState
from constants.server import (
    CONNECT_TIMEOUT_SEC,
    OFFLINE_TIMEOUT_SEC,
    RECONNECT_MAX_DELAY_SEC,
    SERVICE_TIMEOUT_SEC,
    START_SERVICE_TIMEOUT_SEC,
)

logger = logging.getLogger(__name__)


class RobotUnavailable(Exception):
    """The robot could not be reached, or did not answer in time."""


class UnknownRobot(Exception):
    """The robot id is not in ROBOT_IDS."""


class _RobotInterface(NamedTuple):
    start: roslibpy.Service
    stop: roslibpy.Service
    identify: roslibpy.Service
    state: roslibpy.Topic


class RobotClient:

    def __init__(self, host, port, robot_ids):
        self._host = host
        self._port = port
        self._ros = roslibpy.Ros(host=host, port=port)
        self._ros.factory.maxDelay = RECONNECT_MAX_DELAY_SEC
        self._robots = {robot_id: self._interface(robot_id) for robot_id in robot_ids}
        # Last state and battery each robot reported. OFFLINE until its first message.
        self._status = {robot_id: {"state": RobotState.OFFLINE, "battery": None}
                        for robot_id in robot_ids}
        self._last_seen = {}
        self._positions = {}
        self._status_lock = threading.Lock()
        self._map_topic = roslibpy.Topic(self._ros, MAP_TOPIC, MAP_MESSAGE_TYPE,
                                         throttle_rate=MAP_THROTTLE_MS, queue_length=1)

    @property
    def robot_ids(self):
        return list(self._robots)

    def robots(self):
        with self._status_lock:
            return [{"id": robot_id, **status} for robot_id, status in self._status.items()]

    def positions(self):
        with self._status_lock:
            return [{"id": robot_id, **position} for robot_id, position in self._positions.items()]

    def record_state(self, robot_id, message):
        """Store a robot_state message; return its state name, or None if it did not change."""
        state = self._state_name(message)
        with self._status_lock:
            changed = self._status[robot_id]["state"] != state
            self._status[robot_id] = {"state": state, "battery": message.get("battery_percent")}
            self._last_seen[robot_id] = time.monotonic()
            if message.get("has_pose"):
                self._positions[robot_id] = self._position(message["pose"])
            else:
                self._positions.pop(robot_id, None)
        return state if changed else None

    def mark_silent_robots_offline(self):
        """Mark OFFLINE every robot silent for OFFLINE_TIMEOUT_SEC; return their ids."""
        now = time.monotonic()
        silenced = []
        with self._status_lock:
            for robot_id, last_seen in self._last_seen.items():
                status = self._status[robot_id]
                if status["state"] != RobotState.OFFLINE and now - last_seen > OFFLINE_TIMEOUT_SEC:
                    self._status[robot_id] = {"state": RobotState.OFFLINE, "battery": None}
                    self._positions.pop(robot_id, None)
                    silenced.append(robot_id)
        for robot_id in silenced:
            logger.warning("No robot_state from %s for %.0fs, marking it OFFLINE",
                           robot_id, OFFLINE_TIMEOUT_SEC)
        return silenced

    def connect(self, on_state, on_map):
        def on_message(robot_id, message):
            state = self.record_state(robot_id, message)
            if state is not None:
                on_state(robot_id, state)

        for robot_id, robot in self._robots.items():
            robot.state.subscribe(
                lambda message, robot_id=robot_id: on_message(robot_id, message))
        self._map_topic.subscribe(on_map)
        try:
            self._ros.run(timeout=CONNECT_TIMEOUT_SEC)
            logger.info("Connected to the robots' rosbridge at %s:%s", self._host, self._port)
        except Exception:
            logger.warning(
                "Robots' rosbridge not reachable at %s:%s yet, retrying in the background",
                self._host, self._port)

    def start_mission(self, robot_id, algorithm_id):
        return self._call(self._robot(robot_id).start,
                          {"robot_id": robot_id, "algorithm_id": algorithm_id},
                          START_SERVICE_TIMEOUT_SEC)

    def stop_mission(self, robot_id):
        return self._call(self._robot(robot_id).stop, {"robot_id": robot_id}, SERVICE_TIMEOUT_SEC)

    def identify(self, robot_id):
        return self._call(self._robot(robot_id).identify, {"robot_id": robot_id},
                          SERVICE_TIMEOUT_SEC)

    def _interface(self, robot_id):
        return _RobotInterface(
            start=roslibpy.Service(
                self._ros, f"/{robot_id}/start_mission", "go2_msgs/srv/StartMission"),
            stop=roslibpy.Service(
                self._ros, f"/{robot_id}/stop_mission", "go2_msgs/srv/StopMission"),
            identify=roslibpy.Service(
                self._ros, f"/{robot_id}/identify", "go2_msgs/srv/SelfIdentify"),
            state=roslibpy.Topic(
                self._ros, f"/{robot_id}/robot_state", "go2_msgs/msg/RobotState"),
        )

    def _robot(self, robot_id):
        if robot_id not in self._robots:
            raise UnknownRobot(f"Unknown robot '{robot_id}'. Known: {self.robot_ids}")
        return self._robots[robot_id]

    def _call(self, service, request, timeout):
        if not self._ros.is_connected:
            raise RobotUnavailable(f"Robots' rosbridge not reachable at {self._host}:{self._port}")
        try:
            response = service.call(roslibpy.ServiceRequest(request), timeout=timeout)
        except Exception as error:
            raise RobotUnavailable(f"Robot did not answer {service.name}: {error}") from error
        return response["success"], response["message"]

    @staticmethod
    def _position(pose):
        orientation = pose["orientation"]
        yaw = math.atan2(
            2.0 * (orientation["w"] * orientation["z"] + orientation["x"] * orientation["y"]),
            1.0 - 2.0 * (orientation["y"] ** 2 + orientation["z"] ** 2))
        return {"x": pose["position"]["x"], "y": pose["position"]["y"], "yaw": yaw}

    @staticmethod
    def _state_name(message):
        return STATE_NAMES.get(message.get("state"), RobotState.ERROR)
