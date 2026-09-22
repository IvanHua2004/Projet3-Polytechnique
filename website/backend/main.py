import eventlet

eventlet.monkey_patch()

import logging  # noqa: E402

from flask import Flask, jsonify, request  # noqa: E402
from api_routes import api  # noqa: E402
from flask_cors import CORS  # noqa: E402
from flask_socketio import SocketIO, emit  # noqa: E402

from constants.mission import DEFAULT_ALGORITHM_ID  # noqa: E402
from constants.mission_status import MissionStatus  # noqa: E402
from constants.server import (  # noqa: E402
    ASYNC_MODE,
    CORS_ALLOWED_ORIGINS,
    HOST,
    LOG_FORMAT,
    LOG_LEVEL,
    PORT,
)
from constants.socket_event import SocketEvent  # noqa: E402

logging.basicConfig(level=LOG_LEVEL, format=LOG_FORMAT)
logger = logging.getLogger(__name__)

app = Flask(__name__)
CORS(app)

app.register_blueprint(api)
socketio = SocketIO(app, cors_allowed_origins=CORS_ALLOWED_ORIGINS, async_mode=ASYNC_MODE)


@app.route("/api/mission/start", methods=["POST"])
def start_mission():
    robot_ids = (request.get_json(silent=True) or {}).get("robots", [])
    logger.info("Mission start requested for robots: %s", robot_ids)
    socketio.emit(SocketEvent.START_MISSION, {"ids": robot_ids, "algorithmId": DEFAULT_ALGORITHM_ID})
    return jsonify(status=MissionStatus.MOVING, robots=robot_ids, algorithmId=DEFAULT_ALGORITHM_ID)


@app.route("/api/mission/stop", methods=["POST"])
def stop_mission():
    robot_ids = (request.get_json(silent=True) or {}).get("robots", [])
    logger.info("Mission stop requested for robots: %s", robot_ids)
    socketio.emit(SocketEvent.STOP_MISSION, {"ids": robot_ids})
    return jsonify(status=MissionStatus.STOPPED, robots=robot_ids)


@socketio.on(SocketEvent.STATE_UPDATE)
def handle_state_update(data):
    logger.info("State update received: %s", data)
    emit(SocketEvent.STATE_UPDATE, data, broadcast=True, include_self=False)


if __name__ == "__main__":
    logger.info("Starting backend on %s:%s", HOST, PORT)
    socketio.run(app, host=HOST, port=PORT)
