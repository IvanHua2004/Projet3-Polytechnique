"""Socket.IO events the backend sends to the dashboard.

Only one for now: every state the robot publishes on /robot_state, which
robot_client hears over rosbridge, goes out to every dashboard as a
state_update. The backend keeps no state of its own here, it forwards.
"""

import logging

from constants.socket_event import SocketEvent
from extensions import socketio

logger = logging.getLogger(__name__)


# Called on roslibpy's thread, once per /robot_state message. The robot repeats
# its state once a second as a heartbeat, so this logs at debug level only.
def emit_state_update(robot_id, state):
    logger.debug("State update from %s: %s", robot_id, state)
    socketio.emit(SocketEvent.STATE_UPDATE, {"id": robot_id, "state": state})
