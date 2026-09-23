import logging

from flask import Blueprint, jsonify, request

from constants.http_status import NOT_IMPLEMENTED_CODE, NOT_IMPLEMENTED_MESSAGE
from constants.mission import DEFAULT_ALGORITHM_ID
from constants.mission_status import MissionStatus
from constants.socket_event import SocketEvent
from extensions import socketio

# Routes defined in docs/api-contract.md. Most are placeholders that return 418;
# the mission control pair at the bottom is the part that actually works.
api = Blueprint("api", __name__)

logger = logging.getLogger(__name__)


def _not_implemented():
    return jsonify(status=MissionStatus.ERROR, message=NOT_IMPLEMENTED_MESSAGE), NOT_IMPLEMENTED_CODE


# --- Robots ---


@api.route("/api/robots", methods=["GET"])
def list_robots():
    return _not_implemented()


@api.route("/api/robots/<robot_id>/identify", methods=["POST"])
def identify_robot(robot_id):
    return _not_implemented()


@api.route("/api/robots/<robot_id>/goto", methods=["POST"])
def goto_robot(robot_id):
    return _not_implemented()


@api.route("/api/robots/<robot_id>/paths", methods=["GET"])
def get_robot_paths(robot_id):
    return _not_implemented()


@api.route("/api/robots/<robot_id>/geofence", methods=["POST"])
def set_robot_geofence(robot_id):
    return _not_implemented()


# --- Missions ---


@api.route("/api/missions/start", methods=["POST"])
def start_mission_contract():
    return _not_implemented()


@api.route("/api/missions/end", methods=["POST"])
def end_mission():
    return _not_implemented()


@api.route("/api/missions/return-to-base", methods=["POST"])
def return_to_base():
    return _not_implemented()


@api.route("/api/missions/save", methods=["POST"])
def save_mission():
    return _not_implemented()


@api.route("/api/missions", methods=["GET"])
def list_missions():
    return _not_implemented()


@api.route("/api/missions/analysis", methods=["GET"])
def missions_analysis():
    return _not_implemented()


@api.route("/api/missions/<mission_id>", methods=["GET"])
def get_mission(mission_id):
    return _not_implemented()


@api.route("/api/missions/<mission_id>/logs", methods=["GET"])
def get_mission_logs(mission_id):
    return _not_implemented()


@api.route("/api/missions/<mission_id>/map", methods=["GET"])
def get_mission_map(mission_id):
    return _not_implemented()


# --- Config ---


@api.route("/api/config/battery-threshold", methods=["GET", "PUT"])
def battery_threshold():
    return _not_implemented()


# --- Mission control ---
#
# Singular "mission", unlike the contract's plural routes above, and the only
# ones wired to anything: the dashboard posts here and the robot's
# node_controller picks the matching event up over Socket.IO.


@api.route("/api/mission/start", methods=["POST"])
def start_mission():
    robot_ids = (request.get_json(silent=True) or {}).get("robots", [])
    logger.info("Mission start requested for robots: %s", robot_ids)
    socketio.emit(SocketEvent.START_MISSION, {"ids": robot_ids, "algorithmId": DEFAULT_ALGORITHM_ID})
    return jsonify(status=MissionStatus.MOVING, robots=robot_ids, algorithmId=DEFAULT_ALGORITHM_ID)


@api.route("/api/mission/stop", methods=["POST"])
def stop_mission():
    robot_ids = (request.get_json(silent=True) or {}).get("robots", [])
    logger.info("Mission stop requested for robots: %s", robot_ids)
    socketio.emit(SocketEvent.STOP_MISSION, {"ids": robot_ids})
    return jsonify(status=MissionStatus.STOPPED, robots=robot_ids)
