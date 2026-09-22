from flask import Blueprint, jsonify

from constants.http_status import NOT_IMPLEMENTED_CODE, NOT_IMPLEMENTED_MESSAGE
from constants.mission_status import MissionStatus

# Routes defined in docs/api-contract.md. Not implemented yet: every one returns 418.
api = Blueprint("api", __name__)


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
