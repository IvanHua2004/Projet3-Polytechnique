"""Rosbridge client linking the Flask backend to the ROS 2 robot fleet."""

import logging
import math
import threading
import time
from collections.abc import Callable
from typing import Any, NamedTuple

import roslibpy

from constants.geofence import SET_GEOFENCE_TYPE
from constants.map import MAP_MESSAGE_TYPE, MAP_THROTTLE_MS, MAP_TOPIC
from constants.obstacle import (
    OBSTACLE_SERVICE_TIMEOUT_SEC,
    REMOVE_OBSTACLE_SERVICE,
    REMOVE_OBSTACLE_TYPE,
    SPAWN_OBSTACLE_SERVICE,
    SPAWN_OBSTACLE_TYPE,
)
from constants.robot_state import STATE_NAMES, RobotState
from constants.robot_types import RobotId, RobotIds
from constants.semantic import (
    SEMANTIC_MERGE_RADIUS_M,
    SEMANTIC_OBJECTS_TOPIC_SUFFIX,
    SEMANTIC_OBJECTS_TYPE,
)
from constants.server import (
    CONNECT_TIMEOUT_SEC,
    DEFAULT_BATTERY_THRESHOLD,
    OFFLINE_TIMEOUT_SEC,
    RECONNECT_MAX_DELAY_SEC,
    SERVICE_TIMEOUT_SEC,
    START_SERVICE_TIMEOUT_SEC,
)
from constants.trajectory import (
    FOLLOW_TRAJECTORY_TYPE,
    TRAJECTORY_STATUS_NAMES,
    TRAJECTORY_STATUS_TYPE,
    TrajectoryStatus,
)
from constants.safety_alert import ALERT_MESSAGE_TYPE, ALERT_TOPIC, CAUSE_NAMES, SafetyCause

logger = logging.getLogger(__name__)

START_MISSION_TYPE = "go2_msgs/srv/StartMission"
STOP_MISSION_TYPE = "go2_msgs/srv/StopMission"
IDENTIFY_TYPE = "go2_msgs/srv/SelfIdentify"
RETURN_HOME_TYPE = "go2_msgs/srv/ReturnHome"
SET_PARAMETERS_TYPE = "rcl_interfaces/srv/SetParameters"
ROBOT_STATE_TYPE = "go2_msgs/msg/RobotState"
ROS_PARAM_DOUBLE_TYPE = 3


class RobotUnavailable(Exception):
    """The robot could not be reached, or did not answer in time."""


class UnknownRobot(Exception):
    """The robot id is not in ROBOT_IDS."""


class _RobotInterface(NamedTuple):
    start: roslibpy.Service
    stop: roslibpy.Service
    identify: roslibpy.Service
    return_home: roslibpy.Service
    follow_trajectory: roslibpy.Service
    set_battery_threshold: roslibpy.Service
    set_geofence: roslibpy.Service
    state: roslibpy.Topic
    trajectory: roslibpy.Topic
    semantic_objects: roslibpy.Topic
    alert: roslibpy.Topic


class RobotClient:
    """Thread-safe roslibpy client managing fleet telemetry and ROS 2 RPC calls."""

    def __init__(self, host: str, port: int, robot_ids: RobotIds) -> None:
        self._host = host
        self._port = port
        self._ros = roslibpy.Ros(host=host, port=port)
        self._ros.factory.maxDelay = RECONNECT_MAX_DELAY_SEC
        self._robots = {robot_id: self._interface(robot_id) for robot_id in robot_ids}
        self.battery_threshold: float = DEFAULT_BATTERY_THRESHOLD
        # Last state and battery each robot reported. OFFLINE until its first message.
        self._status: dict[RobotId, dict[str, Any]] = {
            robot_id: {"state": RobotState.OFFLINE, "battery": None, "distanceToHome": None}
            for robot_id in robot_ids
        }
        self._last_seen: dict[RobotId, float] = {}
        self._positions: dict[RobotId, dict[str, Any]] = {}
        self._mission_distances: dict[RobotId, float | None] = {}
        self._last_emitted_battery: dict[RobotId, float] = {}
        self._trajectories: dict[RobotId, dict[str, Any]] = {}
        self._semantic_by_robot: dict[RobotId, list[dict[str, Any]]] = {}
        self._semantic_objects: list[dict[str, Any]] = []
        self._status_lock = threading.Lock()
        self._map_topic = roslibpy.Topic(
            self._ros, MAP_TOPIC, MAP_MESSAGE_TYPE, throttle_rate=MAP_THROTTLE_MS, queue_length=1
        )
        self._spawn_obstacle = roslibpy.Service(self._ros, SPAWN_OBSTACLE_SERVICE, SPAWN_OBSTACLE_TYPE)
        self._remove_obstacle = roslibpy.Service(self._ros, REMOVE_OBSTACLE_SERVICE, REMOVE_OBSTACLE_TYPE)

    @property
    def robot_ids(self) -> RobotIds:
        """Return the ordered list of configured robot identifiers."""
        return list(self._robots)

    def robots(self) -> list[dict[str, Any]]:
        """Return a snapshot of every robot's latest state, battery, and home distance."""
        with self._status_lock:
            return [{"id": robot_id, **status} for robot_id, status in self._status.items()]

    def positions(self) -> list[dict[str, Any]]:
        """Return a snapshot of every robot's latest map pose."""
        with self._status_lock:
            return [{"id": robot_id, **position} for robot_id, position in self._positions.items()]

    def mission_distance(self, robot_id: RobotId) -> float | None:
        """Return the latest mission distance reported by `robot_id`, if any."""
        with self._status_lock:
            return self._mission_distances.get(robot_id)

    def trajectories(self) -> list[dict[str, Any]]:
        """Return all non-idle robot trajectory states."""
        with self._status_lock:
            return [
                trajectory
                for trajectory in self._trajectories.values()
                if trajectory["status"] != TrajectoryStatus.IDLE
            ]

    def semantic_objects(self) -> list[dict[str, Any]]:
        """Return a copy of the merged semantic object list."""
        with self._status_lock:
            return list(self._semantic_objects)

    def record_semantic_objects(
        self, robot_id: RobotId, message: dict[str, Any]
    ) -> list[dict[str, Any]] | None:
        """Merge semantic detections across robots; return list if changed, else None."""
        incoming = [
            {
                "category": str(obj.get("category", "")),
                "x": float(obj.get("x", 0.0)),
                "y": float(obj.get("y", 0.0)),
                "confidence": float(obj.get("confidence", 0.0)),
                "detectedBy": str(obj.get("detected_by") or robot_id),
            }
            for obj in (message.get("objects") or [])
            if obj.get("category")
        ]
        with self._status_lock:
            self._semantic_by_robot[robot_id] = incoming
            merged = self._merge_semantic_objects(self._semantic_by_robot)
            if merged == self._semantic_objects:
                return None
            self._semantic_objects = merged
        return list(merged)

    def record_trajectory(self, robot_id: RobotId, message: dict[str, Any]) -> dict[str, Any] | None:
        """Store a trajectory_status message; return it for the dashboard, or None if it did not change."""
        trajectory = {
            "id": robot_id,
            "status": TRAJECTORY_STATUS_NAMES.get(message.get("status"), TrajectoryStatus.IDLE),
            "waypointIndex": message.get("current_waypoint", 0),
            "waypointCount": message.get("waypoint_count", 0),
            "waypoints": [{"x": point["x"], "y": point["y"]} for point in message.get("waypoints") or []],
            "message": message.get("message", ""),
        }
        with self._status_lock:
            if self._trajectories.get(robot_id) == trajectory:
                return None
            self._trajectories[robot_id] = trajectory
        logger.info(
            "Robot '%s' trajectory: %s at waypoint %s/%s (%s)",
            robot_id,
            trajectory["status"],
            trajectory["waypointIndex"] + 1,
            trajectory["waypointCount"],
            trajectory["message"],
        )
        return trajectory

    def record_state(self, robot_id: RobotId, message: dict[str, Any]) -> str | None:
        """Store a robot_state message; return its state name, or None if it did not change."""
        state = self._state_name(message)
        raw_battery = message.get("battery_percent")
        with self._status_lock:
            previous_state = self._status[robot_id]["state"]
            changed = previous_state != state
            self._status[robot_id] = {
                "state": state,
                "battery": raw_battery,
                "distanceToHome": message.get("distance_to_home"),
                "reason": message.get("reason") or "",
            }
            self._last_seen[robot_id] = time.monotonic()
            self._mission_distances[robot_id] = message.get("mission_distance")
            if message.get("has_pose"):
                self._positions[robot_id] = {
                    **self._position(message["pose"]),
                    "distanceToHome": message.get("distance_to_home"),
                }
            else:
                self._positions.pop(robot_id, None)

        if changed:
            logger.info(
                "Robot '%s' state changed: %s -> %s (raw state: %s, battery: %s, position: %s)",
                robot_id,
                previous_state,
                state,
                message.get("state"),
                raw_battery,
                (message.get("pose") or {}).get("position"),
            )
            if state == RobotState.ERROR:
                logger.warning(
                    "Robot '%s' entered ERROR state (Erreur in dashboard)! Raw message: %s",
                    robot_id,
                    message,
                )
        else:
            logger.debug(
                "Robot '%s' state heartbeat: state=%s (raw: %s), battery=%s, pose=%s",
                robot_id,
                state,
                message.get("state"),
                raw_battery,
                message.get("pose"),
            )
        return state if changed else None

    def record_battery(self, robot_id: RobotId, message: dict[str, Any]) -> float | None:
        """Return the battery percentage if changed, or None."""
        raw_battery = message.get("battery_percent")
        if raw_battery is None:
            return None
        with self._status_lock:
            last = self._last_emitted_battery.get(robot_id)
            rounded = round(float(raw_battery), 1)
            if last is None or rounded != round(float(last), 1):
                self._last_emitted_battery[robot_id] = raw_battery
                return rounded
        return None

    def mark_silent_robots_offline(self) -> RobotIds:
        """Mark OFFLINE every robot silent for OFFLINE_TIMEOUT_SEC; return their ids."""
        now = time.monotonic()
        silenced: RobotIds = []
        with self._status_lock:
            for robot_id, last_seen in self._last_seen.items():
                status = self._status[robot_id]
                if status["state"] != RobotState.OFFLINE and now - last_seen > OFFLINE_TIMEOUT_SEC:
                    self._status[robot_id] = {
                        "state": RobotState.OFFLINE,
                        "battery": None,
                        "distanceToHome": None,
                    }
                    self._positions.pop(robot_id, None)
                    self._last_emitted_battery.pop(robot_id, None)
                    silenced.append(robot_id)
        for robot_id in silenced:
            logger.warning("No robot_state from %s for %.0fs, marking it OFFLINE", robot_id, OFFLINE_TIMEOUT_SEC)
        return silenced

    def _subscribe_robots(
        self,
        on_message: Callable[[RobotId, dict[str, Any]], None],
        on_trajectory: Callable[[dict[str, Any]], None] | None,
        on_semantic_objects: Callable[[list[dict[str, Any]]], None] | None,
        on_alert: Callable[[RobotId, str, float, dict[str, float] | None], None] | None,
    ) -> None:
        for robot_id, robot in self._robots.items():
            robot.state.subscribe(lambda message, robot_id=robot_id: on_message(robot_id, message))
            if on_trajectory is not None:
                robot.trajectory.subscribe(
                    lambda message, robot_id=robot_id: self._on_trajectory(robot_id, message, on_trajectory)
                )
            if on_semantic_objects is not None:
                robot.semantic_objects.subscribe(
                    lambda message, robot_id=robot_id: self._on_semantic_objects(
                        robot_id, message, on_semantic_objects
                    )
                )
            if on_alert is not None:
                robot.alert.subscribe(
                    lambda message, robot_id=robot_id: on_alert(robot_id, *self.alert(robot_id, message))
                )

    def connect(
        self,
        on_state: Callable[[RobotId, str], None],
        on_map: Callable[[dict[str, Any]], None] | None = None,
        on_battery: Callable[[RobotId, float | None], None] | None = None,
        on_telemetry: Callable[[RobotId, float | None, tuple[float, float] | None], None] | None = None,
        on_trajectory: Callable[[dict[str, Any]], None] | None = None,
        on_semantic_objects: Callable[[list[dict[str, Any]]], None] | None = None,
        on_alert: Callable[[RobotId, str, float, dict[str, float] | None], None] | None = None,
        on_online: Callable[[RobotId], None] | None = None,
    ) -> None:
        """Subscribe to robot topics and initiate the rosbridge connection."""
        def on_message(robot_id: RobotId, message: dict[str, Any]) -> None:
            # Before the state: the message that ends a mission still counts in it.
            if on_telemetry is not None:
                position = message["pose"]["position"] if message.get("has_pose") else None
                on_telemetry(
                    robot_id,
                    message.get("battery_percent"),
                    None if position is None else (position["x"], position["y"]),
                )
            was_offline = self.state(robot_id) == RobotState.OFFLINE
            state = self.record_state(robot_id, message)
            if state is not None:
                on_state(robot_id, state)
            if was_offline and on_online is not None:
                on_online(robot_id)
            if on_battery is not None:
                battery = self.record_battery(robot_id, message)
                if battery is not None:
                    on_battery(robot_id, battery)

        self._subscribe_robots(on_message, on_trajectory, on_semantic_objects, on_alert)
        if on_map is not None:
            self._map_topic.subscribe(on_map)
        try:
            self._ros.run(timeout=CONNECT_TIMEOUT_SEC)
            logger.info("Connected to the robots' rosbridge at %s:%s", self._host, self._port)
        except Exception:
            logger.warning(
                "Robots' rosbridge not reachable at %s:%s yet, retrying in the background",
                self._host,
                self._port,
            )

    def start_mission(self, robot_id: RobotId, algorithm_id: str) -> tuple[bool, str]:
        """Start an exploration mission on `robot_id`."""
        return self._call(
            self._robot(robot_id).start,
            {"robot_id": robot_id, "algorithm_id": algorithm_id},
            START_SERVICE_TIMEOUT_SEC,
        )

    def stop_mission(self, robot_id: RobotId) -> tuple[bool, str]:
        """Stop the active mission or trajectory on `robot_id`."""
        return self._call(self._robot(robot_id).stop, {"robot_id": robot_id}, SERVICE_TIMEOUT_SEC)

    def identify(self, robot_id: RobotId) -> tuple[bool, str]:
        """Trigger the identification gesture on `robot_id`."""
        return self._call(self._robot(robot_id).identify, {"robot_id": robot_id}, SERVICE_TIMEOUT_SEC)

    def return_home(self, robot_id: RobotId) -> tuple[bool, str]:
        """Command `robot_id` to return to its starting pose."""
        return self._call(self._robot(robot_id).return_home, {"robot_id": robot_id}, SERVICE_TIMEOUT_SEC)

    def follow_trajectory(self, robot_id: RobotId, waypoints: list[dict[str, float]]) -> tuple[bool, str]:
        """Send a sequence of 2D waypoints to `robot_id`."""
        return self._call(
            self._robot(robot_id).follow_trajectory,
            {
                "robot_id": robot_id,
                "waypoints": [{"x": point["x"], "y": point["y"], "z": 0.0} for point in waypoints],
            },
            SERVICE_TIMEOUT_SEC,
        )

    def set_battery_threshold(self, robot_id: RobotId, threshold: float) -> tuple[bool, str]:
        """Update low_battery_threshold on the robot's state_manager node."""
        response = self._request(
            self._robot(robot_id).set_battery_threshold,
            {
                "parameters": [
                    {
                        "name": "low_battery_threshold",
                        "value": {"type": ROS_PARAM_DOUBLE_TYPE, "double_value": float(threshold)},
                    }
                ]
            },
            SERVICE_TIMEOUT_SEC,
        )
        results = response.get("results") or []
        if results and results[0].get("successful"):
            return True, "Battery threshold updated"
        reason = results[0].get("reason", "Rejected") if results else "No response"
        return False, reason

    def set_geofence(self, robot_id: RobotId, zone: dict[str, Any] | None, validate_only: bool = False) -> tuple[bool, str]:
        """zone: {min, max} in the map frame, or None to remove it."""
        return self._call(
            self._robot(robot_id).set_geofence,
            {
                "robot_id": robot_id,
                "vertices": self.zone_vertices(zone),
                "validate_only": validate_only,
            },
            SERVICE_TIMEOUT_SEC,
        )

    @staticmethod
    def zone_vertices(zone: dict[str, Any] | None) -> list[dict[str, float]]:
        """The rectangle's corners, counter-clockwise, as geometry_msgs/Point."""
        if zone is None:
            return []
        low, high = zone["min"], zone["max"]
        corners = [(low["x"], low["y"]), (high["x"], low["y"]), (high["x"], high["y"]), (low["x"], high["y"])]
        return [{"x": float(x), "y": float(y), "z": 0.0} for x, y in corners]

    def state(self, robot_id: RobotId) -> str:
        with self._status_lock:
            return self._status[robot_id]["state"]

    def spawn_obstacle(
        self,
        shape: str,
        color: str,
        size: float,
        height: float,
        x: float,
        y: float,
        force: bool = False,
    ) -> dict[str, Any]:
        """Return the bridge's answer: success, message, and the obstacle's name, x, y."""
        return self._request(
            self._spawn_obstacle,
            {
                "at_position": True,
                "x": x,
                "y": y,
                "shape": shape,
                "color": color,
                "size": size,
                "height": height,
                "force": force,
            },
            OBSTACLE_SERVICE_TIMEOUT_SEC,
        )

    def remove_obstacle(self, name: str = "") -> tuple[bool, str]:
        """Remove a named obstacle or all bridge obstacles from Gazebo."""
        response = self._request(self._remove_obstacle, {"name": name}, OBSTACLE_SERVICE_TIMEOUT_SEC)
        return response["success"], response["message"]

    def _interface(self, robot_id: RobotId) -> _RobotInterface:
        return _RobotInterface(
            start=roslibpy.Service(self._ros, f"/{robot_id}/start_mission", START_MISSION_TYPE),
            stop=roslibpy.Service(self._ros, f"/{robot_id}/stop_mission", STOP_MISSION_TYPE),
            identify=roslibpy.Service(self._ros, f"/{robot_id}/identify", IDENTIFY_TYPE),
            return_home=roslibpy.Service(self._ros, f"/{robot_id}/return_home", RETURN_HOME_TYPE),
            follow_trajectory=roslibpy.Service(
                self._ros, f"/{robot_id}/follow_trajectory", FOLLOW_TRAJECTORY_TYPE
            ),
            set_battery_threshold=roslibpy.Service(
                self._ros, f"/{robot_id}/state_manager/set_parameters", SET_PARAMETERS_TYPE
            ),
            set_geofence=roslibpy.Service(
                self._ros, f"/{robot_id}/set_geofence", SET_GEOFENCE_TYPE
            ),
            state=roslibpy.Topic(self._ros, f"/{robot_id}/robot_state", ROBOT_STATE_TYPE),
            trajectory=roslibpy.Topic(self._ros, f"/{robot_id}/trajectory_status", TRAJECTORY_STATUS_TYPE),
            semantic_objects=roslibpy.Topic(
                self._ros, f"/{robot_id}/{SEMANTIC_OBJECTS_TOPIC_SUFFIX}", SEMANTIC_OBJECTS_TYPE
            ),
            alert=roslibpy.Topic(self._ros, f"/{robot_id}/{ALERT_TOPIC}", ALERT_MESSAGE_TYPE),
        )

    def _on_trajectory(
        self,
        robot_id: RobotId,
        message: dict[str, Any],
        on_trajectory: Callable[[dict[str, Any]], None],
    ) -> None:
        trajectory = self.record_trajectory(robot_id, message)
        if trajectory is not None:
            on_trajectory(trajectory)

    def _on_semantic_objects(
        self,
        robot_id: RobotId,
        message: dict[str, Any],
        on_semantic_objects: Callable[[list[dict[str, Any]]], None],
    ) -> None:
        objects = self.record_semantic_objects(robot_id, message)
        if objects is not None:
            on_semantic_objects(objects)

    @staticmethod
    def _find_matching_cluster(
        clusters: list[dict[str, Any]], obj: dict[str, Any]
    ) -> dict[str, Any] | None:
        for cluster in clusters:
            if (
                cluster["category"] == obj["category"]
                and math.hypot(cluster["x"] - obj["x"], cluster["y"] - obj["y"]) <= SEMANTIC_MERGE_RADIUS_M
            ):
                return cluster
        return None

    @staticmethod
    def _merge_semantic_objects(
        by_robot: dict[RobotId, list[dict[str, Any]]]
    ) -> list[dict[str, Any]]:
        clusters: list[dict[str, Any]] = []
        for robot_id in sorted(by_robot):
            for obj in by_robot[robot_id]:
                matched = RobotClient._find_matching_cluster(clusters, obj)
                if matched is not None:
                    count = matched["count"]
                    matched["x"] = (matched["x"] * count + obj["x"]) / (count + 1)
                    matched["y"] = (matched["y"] * count + obj["y"]) / (count + 1)
                    matched["confidence"] = max(matched["confidence"], obj["confidence"])
                    matched["count"] = count + 1
                    if obj["detectedBy"] not in matched["robots"]:
                        matched["robots"].append(obj["detectedBy"])
                else:
                    clusters.append(
                        {
                            "category": obj["category"],
                            "x": obj["x"],
                            "y": obj["y"],
                            "confidence": obj["confidence"],
                            "count": 1,
                            "robots": [obj["detectedBy"]],
                        }
                    )
        counts: dict[str, int] = {}
        result: list[dict[str, Any]] = []
        for cluster in clusters:
            category = cluster["category"]
            counts[category] = counts.get(category, 0) + 1
            result.append(
                {
                    "id": f"{category}-{counts[category]}",
                    "category": category,
                    "x": round(cluster["x"], 2),
                    "y": round(cluster["y"], 2),
                    "confidence": round(cluster["confidence"], 2),
                    "detectedBy": ", ".join(sorted(cluster["robots"])),
                }
            )
        return result

    def _robot(self, robot_id: RobotId) -> _RobotInterface:
        if robot_id not in self._robots:
            raise UnknownRobot(f"Robot inconnu : {robot_id} (connus : {', '.join(self.robot_ids)})")
        return self._robots[robot_id]

    def _call(
        self, service: roslibpy.Service, request: dict[str, Any], timeout: float
    ) -> tuple[bool, str]:
        response = self._request(service, request, timeout)
        return response["success"], response["message"]

    def _request(
        self, service: roslibpy.Service, request: dict[str, Any], timeout: float
    ) -> dict[str, Any]:
        if not self._ros.is_connected:
            raise RobotUnavailable(f"Robots injoignables : rosbridge ne répond pas sur {self._host}:{self._port}")
        try:
            return service.call(roslibpy.ServiceRequest(request), timeout=timeout)
        except Exception as error:
            logger.warning("Robot did not answer %s: %s", service.name, error)
            raise RobotUnavailable(f"Le robot n'a pas répondu à {service.name}") from error

    @staticmethod
    def _position(pose: dict[str, Any]) -> dict[str, float]:
        orientation = pose["orientation"]
        yaw = math.atan2(
            2.0 * (orientation["w"] * orientation["z"] + orientation["x"] * orientation["y"]),
            1.0 - 2.0 * (orientation["y"] ** 2 + orientation["z"] ** 2),
        )
        return {"x": pose["position"]["x"], "y": pose["position"]["y"], "yaw": yaw}

    def alert(self, robot_id, message):
        """Return the cause, the distance to the hazard in metres, and where it is in the map.

        The position is the robot's own last known one when the message gives none, as a fall's
        does, or None when there is neither.
        """
        cause = CAUSE_NAMES.get(message.get("cause"), SafetyCause.UNKNOWN)
        distance = round(float(message.get("distance") or 0.0), 2)
        if message.get("has_position"):
            position = {"x": round(float(message["x"]), 2), "y": round(float(message["y"]), 2)}
        else:
            with self._status_lock:
                known = self._positions.get(robot_id)
            position = {"x": round(known["x"], 2), "y": round(known["y"], 2)} if known else None
        return cause, distance, position

    def reason(self, robot_id):
        """Why the robot is in its state, as it last said: empty unless it is in ERROR."""
        with self._status_lock:
            return self._status.get(robot_id, {}).get("reason", "")

    @staticmethod
    def _state_name(message: dict[str, Any]) -> str:
        return STATE_NAMES.get(message.get("state"), RobotState.ERROR)
