#Socket.IO events the backend sends to the dashboard.

import logging

from flask_socketio import emit

from constants.robot_state import RobotState
from constants.server import HEARTBEAT_PERIOD_SEC, OFFLINE_CHECK_PERIOD_SEC, POSITIONS_PERIOD_SEC
from constants.socket_event import SocketEvent
from extensions import mission_logger, obstacles, socketio, robot_client

from map_image import map_update

logger = logging.getLogger(__name__)

latest_map = None


def emit_state_update(robot_id, state):
    logger.debug("State update from %s: %s", robot_id, state)
    if mission_logger.log(robot_id, state, robot_client.mission_distance(robot_id)):
        emit_missions_update()
    socketio.emit(SocketEvent.STATE_UPDATE, {"id": robot_id, "state": state})


def emit_missions_update():
    socketio.emit(SocketEvent.MISSIONS_UPDATE)


def emit_map_update(grid):
    global latest_map
    latest_map = map_update(grid)
    mission_logger.update_map(latest_map)
    socketio.emit(SocketEvent.MAP_UPDATE, latest_map)


@socketio.on("connect")
def send_current_state():
    """Updates are only sent on change, so a dashboard that (re)connects gets what is current."""
    for robot in robot_client.robots():
        emit(SocketEvent.STATE_UPDATE, {"id": robot["id"], "state": robot["state"]})
        emit(SocketEvent.BATTERY_UPDATE, {"id": robot["id"], "battery": robot["battery"]})
    if latest_map is not None:
        emit(SocketEvent.MAP_UPDATE, latest_map)
    emit(SocketEvent.OBSTACLES_UPDATE, list(obstacles.values()))
    for trajectory in robot_client.trajectories():
        emit(SocketEvent.TRAJECTORY_UPDATE, trajectory)


def emit_obstacles_update():
    socketio.emit(SocketEvent.OBSTACLES_UPDATE, list(obstacles.values()))


def emit_trajectory_update(trajectory):
    socketio.emit(SocketEvent.TRAJECTORY_UPDATE, trajectory)


def emit_battery_update(robot_id, battery):
    logger.debug("Dashboard battery_update emitted for %s: %s", robot_id, battery)
    socketio.emit(SocketEvent.BATTERY_UPDATE, {"id": robot_id, "battery": battery})


def watch_for_offline_robots():
    """Background task: tell the dashboard when a robot stops sending robot_state."""
    while True:
        for robot_id in robot_client.mark_silent_robots_offline():
            emit_state_update(robot_id, RobotState.OFFLINE)
            emit_battery_update(robot_id, None)
        socketio.sleep(OFFLINE_CHECK_PERIOD_SEC)


def broadcast_robot_positions():
    while True:
        socketio.emit(SocketEvent.ROBOT_POSITIONS, robot_client.positions())
        socketio.sleep(POSITIONS_PERIOD_SEC)


def broadcast_ground_station_heartbeats():
    """Background task: periodically send heartbeats to all robots while ground station is alive."""
    while True:
        try:
            robot_client.send_heartbeats()
        except Exception as error:
            logger.debug("Error broadcasting ground station heartbeats: %s", error)
        socketio.sleep(HEARTBEAT_PERIOD_SEC)
