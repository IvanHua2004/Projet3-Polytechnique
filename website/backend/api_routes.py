import logging

from flask import Blueprint, jsonify, request

from constants.http_status import (
    MISSION_REFUSED_CODE,
    NOT_IMPLEMENTED_CODE,
    NOT_IMPLEMENTED_MESSAGE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import DEFAULT_ALGORITHM_ID
from constants.mission_status import MissionStatus
from extensions import robot_client
from robot_client import RobotUnavailable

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
# ones wired to anything: the dashboard posts here, and each route calls the
# matching service on the robot through rosbridge and passes its answer on.
#
# One robot per rosbridge for now, so the robot id sent is empty, which the
# robot's node_controller reads as "whichever robot you are". The ids the
# dashboard posts are logged but not used to pick a robot yet.


@api.route("/api/mission/start", methods=["POST"])
def start_mission():
    robot_ids = (request.get_json(silent=True) or {}).get("robots", [])
    logger.info("Mission start requested for robots: %s", robot_ids)

    try:
        accepted, message = robot_client.start_mission("", DEFAULT_ALGORITHM_ID)
    except RobotUnavailable as error:
        logger.warning("Mission start failed: %s", error)
        return jsonify(status=MissionStatus.ERROR, message=str(error)), ROBOT_UNAVAILABLE_CODE

    if not accepted:
        logger.warning("Mission start refused by the robot: %s", message)
        return jsonify(status=MissionStatus.ERROR, message=message), MISSION_REFUSED_CODE

    # Accepted is not moving yet: the robot may still be waiting for its joint
    # controller. The dashboard learns it has started from state_update.
    return jsonify(status=MissionStatus.MOVING, robots=robot_ids,
                   algorithmId=DEFAULT_ALGORITHM_ID, message=message)


@api.route("/api/mission/stop", methods=["POST"])
def stop_mission():
    robot_ids = (request.get_json(silent=True) or {}).get("robots", [])
    logger.info("Mission stop requested for robots: %s", robot_ids)

    try:
        _, message = robot_client.stop_mission("")
    except RobotUnavailable as error:
        logger.warning("Mission stop failed: %s", error)
        return jsonify(status=MissionStatus.ERROR, message=str(error)), ROBOT_UNAVAILABLE_CODE

    return jsonify(status=MissionStatus.STOPPED, robots=robot_ids, message=message)
