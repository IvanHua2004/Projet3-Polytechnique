#Socket.IO events the backend sends to the dashboard.

import logging

from constants.robot_state import RobotState
from constants.server import OFFLINE_CHECK_PERIOD_SEC
from constants.socket_event import SocketEvent
from extensions import robot_client, socketio

logger = logging.getLogger(__name__)

def emit_state_update(robot_id, state):
    logger.debug("State update from %s: %s", robot_id, state)
    socketio.emit(SocketEvent.STATE_UPDATE, {"id": robot_id, "state": state})


def watch_for_offline_robots():
    """Background task: tell the dashboard when a robot stops sending robot_state."""
    while True:
        for robot_id in robot_client.mark_silent_robots_offline():
            emit_state_update(robot_id, RobotState.OFFLINE)
        socketio.sleep(OFFLINE_CHECK_PERIOD_SEC)
