import eventlet

eventlet.monkey_patch()

import logging  # noqa: E402

from flask import Flask, jsonify, request  # noqa: E402
from api_routes import api  # noqa: E402
from flask_cors import CORS  # noqa: E402
from flask_socketio import SocketIO, emit  # noqa: E402

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
logger = logging.getLogger(__name__)

app = Flask(__name__)
CORS(app)

app.register_blueprint(api)
socketio = SocketIO(app, cors_allowed_origins="*", async_mode="eventlet")

DEFAULT_ALGORITHM_ID = "straight_line"


@app.route("/api/mission/start", methods=["POST"])
def start_mission():
    robot_ids = (request.get_json(silent=True) or {}).get("robots", [])
    logger.info("Mission start requested for robots: %s", robot_ids)
    socketio.emit("start_mission", {"ids": robot_ids, "algorithmId": DEFAULT_ALGORITHM_ID})
    return jsonify(status="moving", robots=robot_ids, algorithmId=DEFAULT_ALGORITHM_ID)


@app.route("/api/mission/stop", methods=["POST"])
def stop_mission():
    robot_ids = (request.get_json(silent=True) or {}).get("robots", [])
    logger.info("Mission stop requested for robots: %s", robot_ids)
    socketio.emit("stop_mission", {"ids": robot_ids})
    return jsonify(status="stopped", robots=robot_ids)


@socketio.on("state_update")
def handle_state_update(data):
    logger.info("State update received: %s", data)
    emit("state_update", data, broadcast=True, include_self=False)


if __name__ == "__main__":
    logger.info("Starting backend on 0.0.0.0:5050")
    socketio.run(app, host="0.0.0.0", port=5050)
