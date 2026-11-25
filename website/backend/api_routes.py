import logging
import time
from concurrent.futures import ThreadPoolExecutor

from flask import Blueprint, jsonify, request

from constants.http_status import (
    BAD_REQUEST_CODE,
    MISSION_REFUSED_CODE,
    NOT_FOUND_CODE,
    NOT_IMPLEMENTED_CODE,
    NOT_IMPLEMENTED_MESSAGE,
    OK_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import DEFAULT_ALGORITHM_ID, DEFAULT_BATTERY_THRESHOLD
from constants.mission_status import MissionStatus
from extensions import mission_logger, robot_client
from robot_client import RobotUnavailable, UnknownRobot

api = Blueprint("api", __name__)

logger = logging.getLogger(__name__)


def _not_implemented():
    return jsonify(status=MissionStatus.ERROR, message=NOT_IMPLEMENTED_MESSAGE), NOT_IMPLEMENTED_CODE


# --- Robots ---


@api.route("/api/robots", methods=["GET"])
def list_robots():
    return jsonify(robots=robot_client.robots())


@api.route("/api/robots/<robot_id>/identify", methods=["POST"])
def identify_robot(robot_id):
    try:
        accepted, message = robot_client.identify(robot_id)
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
    except UnknownRobot as error:
        accepted, message, status_code = False, str(error), MISSION_REFUSED_CODE
    except RobotUnavailable as error:
        accepted, message, status_code = False, str(error), ROBOT_UNAVAILABLE_CODE
    logger.info("Identify %s: %s", robot_id, message)
    return jsonify(id=robot_id, accepted=accepted, message=message), status_code


@api.route("/api/robots/<robot_id>/return_home", methods=["POST"])
@api.route("/api/robots/<robot_id>/return-to-base", methods=["POST"])
def return_home_robot(robot_id):
    try:
        accepted, message = robot_client.return_home(robot_id)
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
    except UnknownRobot as error:
        accepted, message, status_code = False, str(error), MISSION_REFUSED_CODE
    except RobotUnavailable as error:
        accepted, message, status_code = False, str(error), ROBOT_UNAVAILABLE_CODE
    logger.info("Return-to-base %s: %s", robot_id, message)
    return jsonify(id=robot_id, accepted=accepted, message=message), status_code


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
@api.route("/api/mission/return-to-base", methods=["POST"])
@api.route("/api/mission/return_home", methods=["POST"])
def return_to_base():
    robot_ids, results, status_code = _send_to_robots(robot_client.return_home)
    logger.info("Return to base: %s", results)
    status = MissionStatus.RETURNING if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=results), status_code


@api.route("/api/missions/save", methods=["POST"])
def save_mission():
    return _not_implemented()


@api.route("/api/missions", methods=["GET"])
def list_missions():
    limit = request.args.get("limit", type=int)
    if "limit" in request.args and (limit is None or limit < 1):
        return jsonify(status=MissionStatus.ERROR, message="limit must be a positive integer"), BAD_REQUEST_CODE
    return jsonify(missions=mission_logger.missions(limit), total=mission_logger.count())


@api.route("/api/missions/analysis", methods=["GET"])
def missions_analysis():
    return _not_implemented()


@api.route("/api/missions/<mission_id>", methods=["GET"])
def get_mission(mission_id):
    return _not_implemented()


@api.route("/api/missions/<int:mission_id>/logs", methods=["GET"])
def get_mission_logs(mission_id):
    mission = mission_logger.mission(mission_id)
    if mission is None:
        return jsonify(status=MissionStatus.ERROR, message=f"Unknown mission '{mission_id}'"), NOT_FOUND_CODE
    return jsonify(mission)


@api.route("/api/missions/<int:mission_id>/map", methods=["GET"])
def get_mission_map(mission_id):
    mission_map = mission_logger.mission_map(mission_id)
    if mission_map is None:
        return jsonify(status=MissionStatus.ERROR, message=f"No map saved for mission '{mission_id}'"), NOT_FOUND_CODE
    return jsonify(mission_map)


# --- Config ---

_battery_threshold = DEFAULT_BATTERY_THRESHOLD


@api.route("/api/config/battery-threshold", methods=["GET", "PUT"])
def battery_threshold():
    global _battery_threshold
    if request.method == "GET":
        return jsonify(threshold=_battery_threshold)

    body = request.get_json(silent=True) or {}
    raw_value = body.get("threshold")
    if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float)):
        return jsonify(status=MissionStatus.ERROR, message="threshold must be a number between 0 and 100"), BAD_REQUEST_CODE

    threshold = float(raw_value)
    if not (0.0 <= threshold <= 100.0):
        return jsonify(status=MissionStatus.ERROR, message="threshold must be between 0 and 100"), BAD_REQUEST_CODE

    _battery_threshold = threshold
    robot_ids, results, status_code = _send_to_robots(
        lambda robot_id: robot_client.set_battery_threshold(robot_id, threshold))
    logger.info("Battery threshold set to %.1f%%: %s", threshold, results)
    status = MissionStatus.ERROR if status_code != OK_CODE else "ok"
    return jsonify(status=status, threshold=_battery_threshold, robots=robot_ids, results=results), status_code


def _send_to_robots(command):
    robot_ids = (request.get_json(silent=True) or {}).get("robots") or robot_client.robot_ids

    def send(robot_id):
        try:
            return (*command(robot_id), False)
        except UnknownRobot as error:
            return False, str(error), False
        except RobotUnavailable as error:
            return False, str(error), True

    # In parallel: each start can block up to a minute while its robot gets ready.
    with ThreadPoolExecutor(max_workers=len(robot_ids)) as executor:
        answers = dict(zip(robot_ids, executor.map(send, robot_ids)))

    results = {robot_id: {"accepted": accepted, "message": message}
               for robot_id, (accepted, message, _) in answers.items()}
    unavailable = sum(1 for _, _, was_unavailable in answers.values() if was_unavailable)

    if any(result["accepted"] for result in results.values()):
        status_code = OK_CODE
    elif unavailable == len(results):
        status_code = ROBOT_UNAVAILABLE_CODE
    else:
        status_code = MISSION_REFUSED_CODE
    return robot_ids, results, status_code


@api.route("/api/mission/start", methods=["POST"])
def start_mission():
    requested_at = time.monotonic()
    robot_ids, results, status_code = _send_to_robots(
        lambda robot_id: robot_client.start_mission(robot_id, DEFAULT_ALGORITHM_ID))
    logger.info("Mission start: %s", results)
    if status_code == OK_CODE:
        mission_logger.start([robot_id for robot_id, result in results.items() if result["accepted"]], requested_at)

    status = MissionStatus.MOVING if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, algorithmId=DEFAULT_ALGORITHM_ID,
                   results=results), status_code


@api.route("/api/mission/stop", methods=["POST"])
def stop_mission():
    robot_ids, results, status_code = _send_to_robots(robot_client.stop_mission)
    logger.info("Mission stop: %s", results)

    status = MissionStatus.STOPPED if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=results), status_code
