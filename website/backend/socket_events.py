#Socket.IO events the backend sends to the dashboard.

import logging

from constants.socket_event import SocketEvent
from extensions import mission_logger, socketio

logger = logging.getLogger(__name__)

def emit_state_update(robot_id, state):
    logger.debug("State update from %s: %s", robot_id, state)
    mission_logger.log(robot_id, state)
    socketio.emit(SocketEvent.STATE_UPDATE, {"id": robot_id, "state": state})
