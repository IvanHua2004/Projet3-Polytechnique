"""Socket.IO events emitted by the backend to connected dashboards."""

import logging
import threading
from typing import Any

from flask_socketio import emit

from constants.robot_state import RobotState
from constants.server import OFFLINE_CHECK_PERIOD_SEC, POSITIONS_PERIOD_SEC
from constants.socket_event import SocketEvent
from extensions import mission_logger, obstacles, obstacles_lock, robot_client, socketio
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
    if mission_logger.log(robot_id, state, robot_client.mission_distance(robot_id)):
        emit_missions_update()
    socketio.emit(SocketEvent.STATE_UPDATE, {"id": robot_id, "state": state})


def emit_missions_update() -> None:
    """Notify dashboards that the mission list or active mission log changed."""
    socketio.emit(SocketEvent.MISSIONS_UPDATE)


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
