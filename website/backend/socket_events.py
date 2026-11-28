"""Socket.IO events emitted by the backend to connected dashboards."""

import logging
import threading
from typing import Any

from flask_socketio import emit

from constants.geofence import RESEND_ATTEMPTS, RESEND_PERIOD_SEC
from constants.robot_state import RobotState
from constants.safety_alert import ALERT_EVENT_PREFIX
from constants.server import OFFLINE_CHECK_PERIOD_SEC, POSITIONS_PERIOD_SEC
from constants.socket_event import SocketEvent
from constants.trajectory import TrajectoryStatus
from extensions import alert_logger, geofence, mission_logger, obstacles, obstacles_lock, robot_client, socketio
from robot_client import RobotUnavailable
from map_image import map_update

logger = logging.getLogger(__name__)

latest_map: dict[str, Any] | None = None
_latest_map_lock = threading.Lock()


def emit_state_update(robot_id: str, state: str) -> None:
    """Broadcast a robot state transition and record it in the mission log.

    Args:
        robot_id: Identifier of the robot whose state changed.
        state: New contract state name.
    """
    logger.debug("State update from %s: %s", robot_id, state)
    reason = robot_client.reason(robot_id) if state == RobotState.ERROR else ""
    details = {"reason": reason} if reason else {}
    if reason:
        logger.warning("Robot %s in maintenance: %s", robot_id, reason)
    if mission_logger.log(robot_id, state, robot_client.mission_distance(robot_id), **details):
        emit_missions_update()
    socketio.emit(SocketEvent.STATE_UPDATE, {"id": robot_id, "state": state, **details})


def emit_missions_update() -> None:
    """Notify dashboards that the mission list or active mission log changed."""
    socketio.emit(SocketEvent.MISSIONS_UPDATE)


def emit_safety_alert(robot_id: str, cause: str, distance: float, position: dict[str, float] | None = None) -> None:
    """A robot stopped itself: keep the alert, put it in the running mission's log, tell the dashboard."""
    logger.warning("Safety alert from %s: %s, %.2f m away, at %s", robot_id, cause, distance, position)
    alert = alert_logger.log(robot_id, cause, distance, position)
    details = {} if position is None else {"position": position}
    if mission_logger.log(robot_id, ALERT_EVENT_PREFIX + cause, **details):
        emit_missions_update()
    socketio.emit(SocketEvent.SAFETY_ALERT, alert)


def emit_map_update(grid: dict[str, Any]) -> None:
    """Convert an occupancy grid, cache it, and broadcast it to dashboards.

    Args:
        grid: Deserialized ROS OccupancyGrid message.
    """
    global latest_map
    rendered = map_update(grid)
    with _latest_map_lock:
        latest_map = rendered
    mission_logger.update_map(rendered)
    socketio.emit(SocketEvent.MAP_UPDATE, rendered)


@socketio.on("connect")
def send_current_state() -> None:
    """Send current fleet state, map, obstacles, and trajectories to a new client."""
    for robot in robot_client.robots():
        emit(SocketEvent.STATE_UPDATE, {"id": robot["id"], "state": robot["state"]})
        emit(SocketEvent.BATTERY_UPDATE, {"id": robot["id"], "battery": robot["battery"]})
    with _latest_map_lock:
        current_map = latest_map
    if current_map is not None:
        emit(SocketEvent.MAP_UPDATE, current_map)
    with obstacles_lock:
        current_obstacles = list(obstacles.values())
    emit(SocketEvent.OBSTACLES_UPDATE, current_obstacles)
    emit(SocketEvent.SEMANTIC_OBJECTS_UPDATE, robot_client.semantic_objects())
    for trajectory in robot_client.trajectories():
        emit(SocketEvent.TRAJECTORY_UPDATE, trajectory)
    emit(SocketEvent.GEOFENCE_UPDATE, {"zone": geofence.zone})


def emit_geofence_update():
    socketio.emit(SocketEvent.GEOFENCE_UPDATE, {"zone": geofence.zone})


# Only a robot's newest resend keeps going.
_resends = {}


def resend_geofence(robot_id):
    """Out of the rosbridge callback, which would wait on its own answer."""
    _resends[robot_id] = _resends.get(robot_id, 0) + 1
    socketio.start_background_task(send_geofence, robot_id, _resends[robot_id])


def send_geofence(robot_id, resend=None):
    message = ""
    for attempt in range(RESEND_ATTEMPTS):
        if attempt:
            socketio.sleep(RESEND_PERIOD_SEC)
        if resend is not None and _resends.get(robot_id) != resend:
            return
        with geofence.lock:
            zone = geofence.zone
            try:
                accepted, message = robot_client.set_geofence(robot_id, zone)
            except RobotUnavailable as error:
                accepted, message = False, str(error)
        if accepted:
            logger.info("Safety zone %s sent again to %s: %s", zone, robot_id, message)
            return
    logger.warning("%s did not take the fleet's safety zone: %s", robot_id, message)


def emit_obstacles_update() -> None:
    """Broadcast the current list of placed simulation obstacles."""
    with obstacles_lock:
        current_obstacles = list(obstacles.values())
    socketio.emit(SocketEvent.OBSTACLES_UPDATE, current_obstacles)


def emit_semantic_objects_update(objects: list[dict[str, Any]]) -> None:
    """Broadcast the merged list of detected semantic objects.

    Args:
        objects: Merged semantic object dictionaries.
    """
    socketio.emit(SocketEvent.SEMANTIC_OBJECTS_UPDATE, objects)


def emit_trajectory_update(trajectory: dict[str, Any]) -> None:
    """Broadcast a trajectory progress update for a robot.

    Args:
        trajectory: Serialized trajectory status payload.
    """
    if trajectory["status"] == TrajectoryStatus.BLOCKED and mission_logger.log_blocked_trajectory(trajectory["id"]):
        emit_missions_update()
    socketio.emit(SocketEvent.TRAJECTORY_UPDATE, trajectory)


def emit_battery_update(robot_id: str, battery: float | None) -> None:
    """Broadcast a battery percentage update for a robot.

    Args:
        robot_id: Identifier of the robot.
        battery: Battery percentage (0-100) or None if offline.
    """
    logger.debug("Dashboard battery_update emitted for %s: %s", robot_id, battery)
    socketio.emit(SocketEvent.BATTERY_UPDATE, {"id": robot_id, "battery": battery})


def watch_for_offline_robots() -> None:
    """Background task: tell the dashboard when a robot stops sending robot_state."""
    while True:
        for robot_id in robot_client.mark_silent_robots_offline():
            emit_state_update(robot_id, RobotState.OFFLINE)
            emit_battery_update(robot_id, None)
        socketio.sleep(OFFLINE_CHECK_PERIOD_SEC)


def broadcast_robot_positions() -> None:
    """Background task: periodically broadcast robot map positions."""
    while True:
        socketio.emit(SocketEvent.ROBOT_POSITIONS, robot_client.positions())
        socketio.sleep(POSITIONS_PERIOD_SEC)
