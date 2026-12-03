import eventlet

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
from fleet import on_state  # noqa: E402
from simulation import on_disconnect  # noqa: E402
from socket_events import (  # noqa: E402
    broadcast_ground_station_heartbeats,
    broadcast_robot_positions,
    emit_battery_update,
    emit_map_update,
    emit_patrol_snapshot,
    emit_safety_alert,
    emit_slope_update,
    emit_semantic_objects_update,
    emit_trajectory_update,
    log_fleet_status,
    resend_geofence,
    watch_for_offline_robots,
)

logging.basicConfig(level=LOG_LEVEL, format=LOG_FORMAT)
logger = logging.getLogger(__name__)

app = Flask(__name__)
CORS(app)

app.register_blueprint(api)
socketio.init_app(app, cors_allowed_origins=CORS_ALLOWED_ORIGINS, async_mode=ASYNC_MODE)


if __name__ == "__main__":
    robot_client.connect(on_state=on_state, on_map=emit_map_update, on_battery=emit_battery_update,
                         on_telemetry=mission_logger.track, on_trajectory=emit_trajectory_update,
                         on_alert=emit_safety_alert, on_snapshot=emit_patrol_snapshot,
                         on_online=resend_geofence,
                         on_slope=emit_slope_update,
                         on_semantic_objects=emit_semantic_objects_update,
                         # Out of the rosbridge callback: an error in it would stop the reconnection.
                         on_disconnect=lambda: socketio.start_background_task(on_disconnect))
    socketio.start_background_task(watch_for_offline_robots)
    socketio.start_background_task(broadcast_robot_positions)
    socketio.start_background_task(broadcast_ground_station_heartbeats)
    socketio.start_background_task(log_fleet_status)
    logger.info("Starting backend on %s:%s", HOST, PORT)
    socketio.run(app, host=HOST, port=PORT)
