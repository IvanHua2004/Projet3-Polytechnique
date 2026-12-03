# The backend's only link to the robots: their rosbridge server, through roslibpy

import logging
import math
import threading
import time
from typing import NamedTuple

import roslibpy

from constants.geofence import SET_GEOFENCE_TYPE
from constants.map import MAP_MESSAGE_TYPE, MAP_THROTTLE_MS, MAP_TOPIC
from constants.patrol import (
    PATROL_SNAPSHOT_TOPIC,
    PATROL_SNAPSHOT_TYPE,
    SNAPSHOT_QOS,
    SNAPSHOT_QUEUE_LENGTH,
    START_PATROL_TYPE,
)
from constants.obstacle import (
    OBSTACLE_SERVICE_TIMEOUT_SEC,
    REMOVE_OBSTACLE_SERVICE,
    REMOVE_OBSTACLE_TYPE,
    SPAWN_OBSTACLE_SERVICE,
    SPAWN_OBSTACLE_TYPE,
)
from constants.robot_state import STATE_NAMES, RobotState
from constants.semantic import (
    SEMANTIC_CATEGORIES,
    SEMANTIC_MERGE_RADIUS_M,
    SEMANTIC_OBJECTS_TOPIC_SUFFIX,
    SEMANTIC_OBJECTS_TYPE,
)
from constants.trajectory import (
    FOLLOW_TRAJECTORY_TYPE,
    TRAJECTORY_STATUS_NAMES,
    TRAJECTORY_STATUS_TYPE,
    TrajectoryMode,
    TrajectoryStatus,
)
from constants.simulation import RESET_SIMULATION_SERVICE, RESET_SIMULATION_TYPE, SimulationWorld
from constants.slope import SLOPE_NAMES, Slope
from constants.safety_alert import ALERT_MESSAGE_TYPE, ALERT_TOPIC, CAUSE_NAMES, SafetyCause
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


class _ReliableTopic(roslibpy.Topic):
    """A topic rosbridge subscribes to with the QoS given, which roslibpy has no argument for."""

    def __init__(self, ros, name, message_type, qos, **options):
        super().__init__(ros, name, message_type, **options)
        self._qos = qos

    # Every subscribe request, the first and those sent again after a reconnection, goes through here.
    def _connect_topic(self, message):
        if message["op"] == "subscribe":
            message["qos"] = self._qos
        super()._connect_topic(message)


class _RobotInterface(NamedTuple):
    start: roslibpy.Service
    stop: roslibpy.Service
    identify: roslibpy.Service
    return_home: roslibpy.Service
    set_battery_threshold: roslibpy.Service
    follow_trajectory: roslibpy.Service
    start_patrol: roslibpy.Service
    set_geofence: roslibpy.Service
    state: roslibpy.Topic
    trajectory: roslibpy.Topic
    heartbeat: roslibpy.Topic
    alert: roslibpy.Topic
    snapshot: roslibpy.Topic
    semantic_objects: roslibpy.Topic


def _semantic_report(robot_id, raw):
    """One robot's report of an object, or None unless it is of a known category at a finite place."""
    try:
        x, y, confidence = (float(raw.get(field, 0.0)) for field in ("x", "y", "confidence"))
    except (TypeError, ValueError):
        return None
    category = raw.get("category")
    if category not in SEMANTIC_CATEGORIES or not all(map(math.isfinite, (x, y, confidence))):
        return None
    # The robot names each object it tracks; one that does not is named after where it stands.
    name = raw.get("id") or f"{robot_id}:{category}:{x:.1f},{y:.1f}"
    return {"id": str(name), "category": category, "x": x, "y": y, "confidence": confidence}


def _distance(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def _rounded(value, digits):
    return None if value is None else round(float(value), digits)


class RobotClient:

    def __init__(self, host, port, robot_ids):
        self._host = host
        self._port = port
        self._ros = roslibpy.Ros(host=host, port=port)
        self._ros.factory.maxDelay = RECONNECT_MAX_DELAY_SEC
        self._robots = {robot_id: self._interface(robot_id) for robot_id in robot_ids}
        # Last state and battery each robot reported. OFFLINE until its first message.
        self._status = {
            robot_id: {"state": RobotState.OFFLINE, "battery": None, "distanceToHome": None}
            for robot_id in robot_ids}
        self._last_seen = {}
        self._positions = {}
        self._mission_distances = {}
        self._last_emitted_battery = {}
        self._slopes = {}
        self._trajectories = {}
        self._semantic_by_robot = {}
        self._semantic_objects = []
        self._trajectory_modes = {}
        self._status_lock = threading.Lock()
        self._map_topic = roslibpy.Topic(self._ros, MAP_TOPIC, MAP_MESSAGE_TYPE,
                                         throttle_rate=MAP_THROTTLE_MS, queue_length=1)
        self._spawn_obstacle = roslibpy.Service(self._ros, SPAWN_OBSTACLE_SERVICE, SPAWN_OBSTACLE_TYPE)
        self._remove_obstacle = roslibpy.Service(self._ros, REMOVE_OBSTACLE_SERVICE, REMOVE_OBSTACLE_TYPE)
        self._reset_simulation = roslibpy.Service(self._ros, RESET_SIMULATION_SERVICE, RESET_SIMULATION_TYPE)

    @property
    def robot_ids(self):
        return list(self._robots)

    def robots(self):
        with self._status_lock:
            return [{"id": robot_id, **status} for robot_id, status in self._status.items()]

    def positions(self):
        with self._status_lock:
            return [{"id": robot_id, **position} for robot_id, position in self._positions.items()]

    def position(self, robot_id: str) -> dict | None:
        self._robot(robot_id)
        with self._status_lock:
            return self._positions.get(robot_id)

    def mission_distance(self, robot_id):
        with self._status_lock:
            return self._mission_distances.get(robot_id)

    def trajectories(self):
        with self._status_lock:
            return [trajectory for trajectory in self._trajectories.values()
                    if trajectory["status"] != TrajectoryStatus.IDLE]

    def clear_trajectories(self) -> None:
        with self._status_lock:
            self._trajectories = {}
            self._trajectory_modes = {}

    def semantic_objects(self):
        with self._status_lock:
            return list(self._semantic_objects)

    def clear_semantic_objects(self):
        with self._status_lock:
            self._semantic_by_robot = {}
            self._semantic_objects = []

    def record_semantic_objects(self, robot_id, message):
        """Merge one robot's confirmed objects with the others'; return the list if it changed, else None.

        A robot that goes offline keeps its objects on the map: what it found is still there.
        """
        incoming = [found for found in (_semantic_report(robot_id, raw) for raw in message.get("objects") or [])
                    if found is not None]
        with self._status_lock:
            self._semantic_by_robot[robot_id] = incoming
            merged = self._merge_semantic_objects(self._semantic_by_robot)
            if merged == self._semantic_objects:
                return None
            self._semantic_objects = merged
        return list(merged)

    def is_following_trajectory(self, robot_id: str) -> bool:
        """Whether the robot follows a manual trajectory: a patrol is a mission, stopped like one."""
        with self._status_lock:
            trajectory = self._trajectories.get(robot_id, {})
            return trajectory.get("status") == TrajectoryStatus.RUNNING and not trajectory["patrol"]

    def record_trajectory(self, robot_id, message):
        """Store a trajectory_status message; return it for the dashboard, or None if it did not change."""
        trajectory = {
            "id": robot_id,
            "status": TRAJECTORY_STATUS_NAMES.get(message.get("status"), TrajectoryStatus.IDLE),
            "waypointIndex": message.get("current_waypoint", 0),
            "waypointCount": message.get("waypoint_count", 0),
            "waypoints": [{"x": point["x"], "y": point["y"]} for point in message.get("waypoints") or []],
            "message": message.get("message", ""),
            "patrol": bool(message.get("patrol", False)),
            "lap": message.get("lap", 0),
        }
        with self._status_lock:
            # The mode kept is the last manual trajectory's, not a patrol's.
            trajectory["mode"] = (TrajectoryMode.WAYPOINTS if trajectory["patrol"] else
                                  self._trajectory_modes.get(robot_id, TrajectoryMode.WAYPOINTS))
            if self._trajectories.get(robot_id) == trajectory:
                return None
            self._trajectories[robot_id] = trajectory
        logger.info("Robot '%s' trajectory: %s at waypoint %s/%s (%s)", robot_id, trajectory["status"],
                    trajectory["waypointIndex"] + 1, trajectory["waypointCount"], trajectory["message"])
        return trajectory

    def record_state(self, robot_id, message):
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
                    "slope": self._slope_name(message),
                }
            else:
                self._positions.pop(robot_id, None)

        if changed:
            logger.info(
                "Robot '%s' state changed: %s -> %s (raw state: %s, battery: %s, position: %s)",
                robot_id, previous_state, state, message.get("state"),
                raw_battery, (message.get("pose") or {}).get("position")
            )
            if state == RobotState.ERROR:
                logger.warning(
                    "Robot '%s' entered ERROR state (Erreur in dashboard)! Raw message: %s",
                    robot_id, message
                )
        else:
            logger.debug(
                "Robot '%s' state heartbeat: state=%s (raw: %s), battery=%s, pose=%s",
                robot_id, state, message.get("state"), raw_battery, message.get("pose")
            )
        return state if changed else None

    def record_battery(self, robot_id, message):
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

    def record_slope(self, robot_id: str, message: dict) -> Slope | None:
        slope = self._slope_name(message)
        with self._status_lock:
            if self._slopes.get(robot_id, Slope.FLAT) == slope:
                return None
            self._slopes[robot_id] = slope
        return slope

    def slopes(self) -> dict[str, Slope]:
        with self._status_lock:
            return {robot_id: self._slopes.get(robot_id, Slope.FLAT) for robot_id in self._robots}

    def status_reports(self) -> list[dict]:
        """What each robot last told, for the 1 Hz debug log (R.C.1); robots that never reported are left out.

        `silentFor` is how long ago, in seconds, its last robot_state arrived: it grows while a robot is offline.
        """
        now = time.monotonic()
        with self._status_lock:
            return [self._status_report(robot_id, now - last_seen)
                    for robot_id, last_seen in self._last_seen.items()]

    def _status_report(self, robot_id: str, silent_for: float) -> dict:
        status = self._status[robot_id]
        position = self._positions.get(robot_id)
        trajectory = self._trajectories.get(robot_id)
        if trajectory is None or trajectory["status"] == TrajectoryStatus.IDLE:
            following = None
        else:
            following = {"status": trajectory["status"], "patrol": trajectory["patrol"],
                         "waypoint": trajectory["waypointIndex"] + 1, "waypointCount": trajectory["waypointCount"]}
        return {
            "robot": robot_id,
            "state": status["state"],
            "battery": _rounded(status["battery"], 1),
            "position": None if position is None else {
                "x": round(position["x"], 2), "y": round(position["y"], 2), "yaw": round(position["yaw"], 2)},
            "missionDistance": _rounded(self._mission_distances.get(robot_id), 2),
            "distanceToHome": _rounded(status.get("distanceToHome"), 2),
            "slope": self._slopes.get(robot_id, Slope.FLAT),
            "trajectory": following,
            "reason": status.get("reason", ""),
            "silentFor": round(silent_for, 1),
        }

    def mark_silent_robots_offline(self):
        """Mark OFFLINE every robot silent for OFFLINE_TIMEOUT_SEC; return their ids."""
        now = time.monotonic()
        silenced = []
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
                    self._slopes.pop(robot_id, None)
                    silenced.append(robot_id)
        for robot_id in silenced:
            logger.warning("No robot_state from %s for %.0fs, marking it OFFLINE",
                           robot_id, OFFLINE_TIMEOUT_SEC)
        return silenced

    def robots_offline_for(self, duration):
        """The robots marked OFFLINE whose last robot_state is over `duration` seconds old."""
        now = time.monotonic()
        with self._status_lock:
            return [robot_id for robot_id, last_seen in self._last_seen.items()
                    if self._status[robot_id]["state"] == RobotState.OFFLINE and now - last_seen > duration]

    def _subscribe_robots(self, on_message, on_trajectory, on_alert, on_snapshot=None, on_semantic_objects=None):
        for robot_id, robot in self._robots.items():
            if on_snapshot is not None:
                robot.snapshot.subscribe(lambda message, robot_id=robot_id: on_snapshot(robot_id, message))
            robot.state.subscribe(
                lambda message, robot_id=robot_id: on_message(robot_id, message))
            if on_trajectory is not None:
                robot.trajectory.subscribe(
                    lambda message, robot_id=robot_id: self._on_trajectory(robot_id, message, on_trajectory))
            if on_alert is not None:
                robot.alert.subscribe(
                    lambda message, robot_id=robot_id: on_alert(robot_id, *self.alert(robot_id, message)))
            if on_semantic_objects is not None:
                robot.semantic_objects.subscribe(
                    lambda message, robot_id=robot_id: self._on_semantic_objects(
                        robot_id, message, on_semantic_objects))

    def _report_changes(self, robot_id, message, on_battery, on_slope):
        if on_slope is not None:
            slope = self.record_slope(robot_id, message)
            if slope is not None:
                on_slope(robot_id, slope)
        if on_battery is not None:
            battery = self.record_battery(robot_id, message)
            if battery is not None:
                on_battery(robot_id, battery)

    def connect(self, on_state, on_map=None, on_battery=None, on_telemetry=None, on_trajectory=None,
                on_alert=None, on_snapshot=None, on_online=None, on_slope=None, on_semantic_objects=None,
                on_disconnect=None):
        def on_message(robot_id, message):
            # Before the state: the message that ends a mission still counts in it.
            if on_telemetry is not None:
                position = message["pose"]["position"] if message.get("has_pose") else None
                on_telemetry(robot_id, message.get("battery_percent"),
                             None if position is None else (position["x"], position["y"]))
            was_offline = self.state(robot_id) == RobotState.OFFLINE
            state = self.record_state(robot_id, message)
            if state is not None:
                on_state(robot_id, state)
            if was_offline and on_online is not None:
                on_online(robot_id)
            self._report_changes(robot_id, message, on_battery, on_slope)

        self._subscribe_robots(on_message, on_trajectory, on_alert, on_snapshot, on_semantic_objects)
        if on_map is not None:
            self._map_topic.subscribe(on_map)
        if on_disconnect is not None:
            self._ros.on("close", lambda _: on_disconnect())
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

    def return_home(self, robot_id):
        return self._call(self._robot(robot_id).return_home, {"robot_id": robot_id},
                          SERVICE_TIMEOUT_SEC)

    def set_battery_threshold(self, robot_id, threshold):
        return self._call(
            self._robot(robot_id).set_battery_threshold,
            {"robot_id": robot_id, "threshold": float(threshold)},
            SERVICE_TIMEOUT_SEC,
        )

    def follow_trajectory(self, robot_id: str, waypoints: list[dict],
                          mode: TrajectoryMode = TrajectoryMode.WAYPOINTS) -> tuple[bool, str]:
        robot = self._robot(robot_id)
        with self._status_lock:
            previous = self._trajectory_modes.get(robot_id, TrajectoryMode.WAYPOINTS)
            self._trajectory_modes[robot_id] = mode
        accepted, message = False, ""
        try:
            accepted, message = self._call(
                robot.follow_trajectory,
                {"robot_id": robot_id,
                 "waypoints": [{"x": point["x"], "y": point["y"], "z": 0.0} for point in waypoints]},
                SERVICE_TIMEOUT_SEC)
            return accepted, message
        finally:
            if not accepted:
                with self._status_lock:
                    self._trajectory_modes[robot_id] = previous

    def start_patrol(self, robot_id, checkpoints):
        return self._call(self._robot(robot_id).start_patrol,
                          {"robot_id": robot_id,
                           "checkpoints": [{"x": point["x"], "y": point["y"], "z": 0.0} for point in checkpoints]},
                          SERVICE_TIMEOUT_SEC)

    def set_geofence(self, robot_id, zone, validate_only=False):
        """zone: {min, max} in the map frame, or None to remove it."""
        return self._call(self._robot(robot_id).set_geofence,
                          {"robot_id": robot_id, "vertices": self.zone_vertices(zone),
                           "validate_only": validate_only},
                          SERVICE_TIMEOUT_SEC)

    def send_heartbeat(self, robot_id):
        """Send a liveness heartbeat to the robot's autonomy layer."""
        if not self._ros.is_connected:
            return False
        try:
            self._robot(robot_id).heartbeat.publish(roslibpy.Message({}))
            return True
        except Exception as error:
            logger.debug("Failed to send heartbeat to %s: %s", robot_id, error)
            return False

    def send_heartbeats(self):
        """Send a liveness heartbeat to all configured robots."""
        if not self._ros.is_connected:
            return []
        sent = []
        for robot_id in self.robot_ids:
            if self.send_heartbeat(robot_id):
                sent.append(robot_id)
        return sent

    @staticmethod
    def zone_vertices(zone):
        """The rectangle's corners, counter-clockwise, as geometry_msgs/Point."""
        if zone is None:
            return []
        low, high = zone["min"], zone["max"]
        corners = [(low["x"], low["y"]), (high["x"], low["y"]), (high["x"], high["y"]), (low["x"], high["y"])]
        return [{"x": float(x), "y": float(y), "z": 0.0} for x, y in corners]

    def state(self, robot_id):
        with self._status_lock:
            return self._status[robot_id]["state"]

    def spawn_obstacle(self, shape, color, size, height, x, y, force=False, model=""):
        """Return the bridge's answer: success, message, and the obstacle's name, x, y.

        With a model (a go2_sim_world model name), the bridge places that model and ignores
        shape, color, size and height.
        """
        return self._request(
            self._spawn_obstacle,
            {"at_position": True, "x": x, "y": y, "shape": shape, "color": color,
             "size": size, "height": height, "force": force, "model": model},
            OBSTACLE_SERVICE_TIMEOUT_SEC)

    def remove_obstacle(self, name=""):
        response = self._request(self._remove_obstacle, {"name": name}, OBSTACLE_SERVICE_TIMEOUT_SEC)
        return response["success"], response["message"]

    def reset_simulation(self, world: SimulationWorld) -> tuple[bool, str]:
        return self._call(self._reset_simulation, {"world": str(world)}, SERVICE_TIMEOUT_SEC)

    def _interface(self, robot_id):
        return _RobotInterface(
            start=roslibpy.Service(
                self._ros, f"/{robot_id}/start_mission", "go2_msgs/srv/StartMission"),
            stop=roslibpy.Service(
                self._ros, f"/{robot_id}/stop_mission", "go2_msgs/srv/StopMission"),
            identify=roslibpy.Service(
                self._ros, f"/{robot_id}/identify", "go2_msgs/srv/SelfIdentify"),
            return_home=roslibpy.Service(
                self._ros, f"/{robot_id}/return_home", "go2_msgs/srv/ReturnHome"),
            set_battery_threshold=roslibpy.Service(
                self._ros, f"/{robot_id}/set_battery_threshold", "go2_msgs/srv/SetBatteryThreshold"),
            follow_trajectory=roslibpy.Service(
                self._ros, f"/{robot_id}/follow_trajectory", FOLLOW_TRAJECTORY_TYPE),
            set_geofence=roslibpy.Service(
                self._ros, f"/{robot_id}/set_geofence", SET_GEOFENCE_TYPE),
            start_patrol=roslibpy.Service(
                self._ros, f"/{robot_id}/start_patrol", START_PATROL_TYPE),
            state=roslibpy.Topic(
                self._ros, f"/{robot_id}/robot_state", "go2_msgs/msg/RobotState"),
            trajectory=roslibpy.Topic(
                self._ros, f"/{robot_id}/trajectory_status", TRAJECTORY_STATUS_TYPE),
            heartbeat=roslibpy.Topic(
                self._ros, f"/{robot_id}/heartbeat", "std_msgs/msg/Empty"),
            alert=roslibpy.Topic(
                self._ros, f"/{robot_id}/{ALERT_TOPIC}", ALERT_MESSAGE_TYPE),
            snapshot=_ReliableTopic(
                self._ros, f"/{robot_id}/{PATROL_SNAPSHOT_TOPIC}", PATROL_SNAPSHOT_TYPE, SNAPSHOT_QOS,
                queue_length=SNAPSHOT_QUEUE_LENGTH),
            semantic_objects=roslibpy.Topic(
                self._ros, f"/{robot_id}/{SEMANTIC_OBJECTS_TOPIC_SUFFIX}", SEMANTIC_OBJECTS_TYPE),
        )

    def _on_trajectory(self, robot_id, message, on_trajectory):
        trajectory = self.record_trajectory(robot_id, message)
        if trajectory is not None:
            on_trajectory(trajectory)

    def _on_semantic_objects(self, robot_id, message, on_semantic_objects):
        objects = self.record_semantic_objects(robot_id, message)
        if objects is not None:
            on_semantic_objects(objects)

    @staticmethod
    def _merge_semantic_objects(by_robot):
        """One marker per object: reports of one category within the merge radius, from different robots.

        Two objects one robot reports stay two: its tracker already merged what it saw twice. A marker
        keeps the id of its first report in robot order, so it does not change as other reports join.
        """
        clusters = []
        for robot_id in sorted(by_robot):
            for report in by_robot[robot_id]:
                joinable = [cluster for cluster in clusters
                            if cluster["category"] == report["category"] and robot_id not in cluster["robots"]
                            and _distance(cluster, report) <= SEMANTIC_MERGE_RADIUS_M]
                if not joinable:
                    clusters.append({**report, "robots": [robot_id]})
                    continue
                cluster = min(joinable, key=lambda candidate: _distance(candidate, report))
                count = len(cluster["robots"])
                cluster["x"] = (cluster["x"] * count + report["x"]) / (count + 1)
                cluster["y"] = (cluster["y"] * count + report["y"]) / (count + 1)
                cluster["confidence"] = max(cluster["confidence"], report["confidence"])
                cluster["robots"].append(robot_id)
        return [{"id": cluster["id"], "category": cluster["category"], "x": round(cluster["x"], 2),
                 "y": round(cluster["y"], 2), "confidence": round(cluster["confidence"], 2),
                 "detectedBy": ", ".join(sorted(cluster["robots"]))} for cluster in clusters]

    def _robot(self, robot_id):
        if robot_id not in self._robots:
            raise UnknownRobot(f"Robot inconnu : {robot_id} (connus : {', '.join(self.robot_ids)})")
        return self._robots[robot_id]

    def _call(self, service, request, timeout):
        response = self._request(service, request, timeout)
        return response["success"], response["message"]

    def _request(self, service, request, timeout):
        if not self._ros.is_connected:
            raise RobotUnavailable(f"Robots injoignables : rosbridge ne répond pas sur {self._host}:{self._port}")
        try:
            return service.call(roslibpy.ServiceRequest(request), timeout=timeout)
        except Exception as error:
            logger.warning("Robot did not answer %s: %s", service.name, error)
            raise RobotUnavailable(f"Le robot n'a pas répondu à {service.name}") from error

    @staticmethod
    def _position(pose):
        orientation = pose["orientation"]
        yaw = math.atan2(
            2.0 * (orientation["w"] * orientation["z"] + orientation["x"] * orientation["y"]),
            1.0 - 2.0 * (orientation["y"] ** 2 + orientation["z"] ** 2))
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
    def _slope_name(message: dict) -> Slope:
        return SLOPE_NAMES.get(message.get("slope"), Slope.FLAT)

    @staticmethod
    def _state_name(message):
        return STATE_NAMES.get(message.get("state"), RobotState.ERROR)
