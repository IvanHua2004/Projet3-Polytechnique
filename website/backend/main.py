import os

# eventlet's own DNS resolver cannot read every resolv.conf (an IPv6 link-local server on
# macOS, for one), which leaves api.anthropic.com unresolved. The system resolver works.
os.environ.setdefault("EVENTLET_NO_GREENDNS", "yes")

import eventlet  # noqa: E402

eventlet.monkey_patch()

import logging  # noqa: E402

from flask import Flask  # noqa: E402
from flask_cors import CORS  # noqa: E402

from api_routes import api  # noqa: E402
from constants.server import (  # noqa: E402
    ASYNC_MODE,
    CORS_ALLOWED_ORIGINS,
    HOST,
    LOG_FORMAT,
    LOG_LEVEL,
    PORT,
)
from extensions import mission_logger, robot_client, socketio  # noqa: E402
from socket_events import (  # noqa: E402
    broadcast_robot_positions,
    emit_battery_update,
    emit_map_update,
    emit_safety_alert,
    emit_state_update,
    emit_trajectory_update,
    watch_for_offline_robots,
)

logging.basicConfig(level=LOG_LEVEL, format=LOG_FORMAT)
logger = logging.getLogger(__name__)

app = Flask(__name__)
CORS(app)

app.register_blueprint(api)
socketio.init_app(app, cors_allowed_origins=CORS_ALLOWED_ORIGINS, async_mode=ASYNC_MODE)


if __name__ == "__main__":
    robot_client.connect(on_state=emit_state_update, on_map=emit_map_update, on_battery=emit_battery_update,
                         on_telemetry=mission_logger.track, on_trajectory=emit_trajectory_update,
                         on_alert=emit_safety_alert)
    socketio.start_background_task(watch_for_offline_robots)
    socketio.start_background_task(broadcast_robot_positions)
    logger.info("Starting backend on %s:%s", HOST, PORT)
    socketio.run(app, host=HOST, port=PORT)
