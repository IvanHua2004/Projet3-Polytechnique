"""Socket.IO events the backend relays between the robot and the dashboard.

Only one for now: the robot's node_controller emits state_update, and every
dashboard gets it back. The backend keeps no state of its own here, it forwards.
"""

import logging

from flask_socketio import emit

from constants.socket_event import SocketEvent
from extensions import socketio

logger = logging.getLogger(__name__)


@socketio.on(SocketEvent.STATE_UPDATE)
def handle_state_update(data):
    logger.info("State update received: %s", data)
    emit(SocketEvent.STATE_UPDATE, data, broadcast=True, include_self=False)
