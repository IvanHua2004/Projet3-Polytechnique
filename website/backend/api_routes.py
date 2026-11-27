import logging
import math
import re
import time
from concurrent.futures import ThreadPoolExecutor

from flask import Blueprint, Response, jsonify, request
from pydantic import ValidationError

from constants.http_status import (
    BAD_REQUEST_CODE,
    MISSION_REFUSED_CODE,
    NOT_FOUND_CODE,
    NOT_IMPLEMENTED_CODE,
    NOT_IMPLEMENTED_MESSAGE,
    OK_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import (
    DEFAULT_ALGORITHM_ID,
    DEFAULT_BATTERY_THRESHOLD,
    DEFAULT_MISSION_SORT,
    DESCENDING_ORDER,
    MISSION_SORT_ATTRIBUTES,
    MISSION_SORT_ORDERS,
    MissionKind,
)
from constants.mission_status import MissionStatus
from constants.obstacle import (
    DEFAULT_COLOR,
    DEFAULT_HEIGHT_M,
    DEFAULT_SHAPE,
    DEFAULT_SIZE_M,
    HEIGHT_RANGE_M,
    SHAPES,
    SIZE_RANGE_M,
)
from extensions import alert_logger, mission_logger, obstacles, robot_client
from map_image import saved_map_to_pgm, saved_map_to_yaml
from mission_analysis import analyse
from robot_client import RobotUnavailable, UnknownRobot
from socket_events import emit_missions_update, emit_obstacles_update
from schemas import TrajectorySchema, validation_message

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


@api.route("/api/robots/<robot_id>/trajectory", methods=["POST"])
def follow_trajectory(robot_id):
    requested_at = time.monotonic()
    try:
        waypoints = _waypoints_from(request.get_json(silent=True))
    except ValidationError as error:
        return jsonify(id=robot_id, accepted=False, message=validation_message(error)), BAD_REQUEST_CODE
    try:
        accepted, message = robot_client.follow_trajectory(robot_id, waypoints)
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
        if accepted:
            mission_logger.start([robot_id], requested_at, MissionKind.TRAJECTORY)
            emit_missions_update()
    except UnknownRobot as error:
        accepted, message, status_code = False, str(error), MISSION_REFUSED_CODE
    except RobotUnavailable as error:
        accepted, message, status_code = False, str(error), ROBOT_UNAVAILABLE_CODE
    logger.info("Trajectory of %d waypoint(s) for %s: %s", len(waypoints), robot_id, message)
    return jsonify(id=robot_id, accepted=accepted, message=message), status_code


@api.route("/api/robots/<robot_id>/trajectory", methods=["DELETE"])
def cancel_trajectory(robot_id):
    try:
        accepted, message = robot_client.stop_mission(robot_id)
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
    except UnknownRobot as error:
        accepted, message, status_code = False, str(error), MISSION_REFUSED_CODE
    except RobotUnavailable as error:
        accepted, message, status_code = False, str(error), ROBOT_UNAVAILABLE_CODE
    logger.info("Cancel trajectory of %s: %s", robot_id, message)
    return jsonify(id=robot_id, accepted=accepted, message=message), status_code


def _waypoints_from(body):
    return TrajectorySchema.model_validate(body).model_dump()["waypoints"]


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
    page = request.args.get("page", type=int)
    if "page" in request.args and (page is None or page < 1):
        return jsonify(status=MissionStatus.ERROR, message="page must be a positive integer"), BAD_REQUEST_CODE
    sort = request.args.get("sort", DEFAULT_MISSION_SORT)
    if sort not in MISSION_SORT_ATTRIBUTES:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"sort must be one of {', '.join(MISSION_SORT_ATTRIBUTES)}"), BAD_REQUEST_CODE
    order = request.args.get("order", DESCENDING_ORDER)
    if order not in MISSION_SORT_ORDERS:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"order must be one of {', '.join(MISSION_SORT_ORDERS)}"), BAD_REQUEST_CODE
    offset = ((page or 1) - 1) * limit if limit is not None else 0
    return jsonify(missions=mission_logger.missions(limit, sort, order == DESCENDING_ORDER, offset=offset),
                   total=mission_logger.count())


@api.route("/api/missions/analysis", methods=["GET"])
def missions_analysis():
    return jsonify(missions=analyse(mission_logger.documents()))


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


@api.route("/api/missions/<int:mission_id>/map/pgm", methods=["GET"])
def get_mission_map_pgm(mission_id):
    mission_map = mission_logger.mission_map(mission_id)
    if mission_map is None:
        return jsonify(status=MissionStatus.ERROR, message=f"No map saved for mission '{mission_id}'"), NOT_FOUND_CODE
    return Response(
        saved_map_to_pgm(mission_map),
        mimetype="image/x-portable-graymap",
        headers={"Content-Disposition": f'attachment; filename="mission_{mission_id}.pgm"'},
    )


@api.route("/api/missions/<int:mission_id>/map/yaml", methods=["GET"])
def get_mission_map_yaml(mission_id):
    mission_map = mission_logger.mission_map(mission_id)
    if mission_map is None:
        return jsonify(status=MissionStatus.ERROR, message=f"No map saved for mission '{mission_id}'"), NOT_FOUND_CODE
    return Response(
        saved_map_to_yaml(mission_map, f"mission_{mission_id}.pgm"),
        mimetype="application/yaml",
        headers={"Content-Disposition": f'attachment; filename="mission_{mission_id}.yaml"'},
    )


# --- Safety alerts ---


@api.route("/api/alerts", methods=["GET"])
def list_alerts():
    limit = request.args.get("limit", type=int)
    if "limit" in request.args and (limit is None or limit < 1):
        return jsonify(status=MissionStatus.ERROR, message="limit must be a positive integer"), BAD_REQUEST_CODE
    return jsonify(alerts=alert_logger.alerts(limit), total=alert_logger.count())


# --- Obstacles ---


@api.route("/api/obstacles", methods=["GET"])
def list_obstacles():
    return jsonify(obstacles=list(obstacles.values()))


@api.route("/api/obstacles", methods=["POST"])
def add_obstacle():
    body = request.get_json(silent=True) or {}
    obstacle, invalid = _obstacle_from(body)
    if invalid:
        return jsonify(status=MissionStatus.ERROR, message=invalid), BAD_REQUEST_CODE
    try:
        answer = robot_client.spawn_obstacle(**obstacle, force=bool(body.get("force", False)))
    except RobotUnavailable as error:
        return jsonify(status=MissionStatus.ERROR, message=str(error)), ROBOT_UNAVAILABLE_CODE
    logger.info("Obstacle at (%.2f, %.2f): %s", obstacle["x"], obstacle["y"], answer["message"])
    if not answer["success"]:
        return jsonify(status=MissionStatus.ERROR, message=answer["message"]), MISSION_REFUSED_CODE
    placed = {**obstacle, "name": answer["name"], "x": answer["x"], "y": answer["y"]}
    obstacles[placed["name"]] = placed
    emit_obstacles_update()
    return jsonify(obstacle=placed, message=answer["message"]), OK_CODE


@api.route("/api/obstacles", methods=["DELETE"])
@api.route("/api/obstacles/<name>", methods=["DELETE"])
def remove_obstacles(name=""):
    """Without a name, removes every obstacle the bridge added, not only the dashboard's."""
    try:
        removed, message = robot_client.remove_obstacle(name)
    except RobotUnavailable as error:
        return jsonify(status=MissionStatus.ERROR, message=str(error)), ROBOT_UNAVAILABLE_CODE
    logger.info("Remove obstacle %s: %s", name or "(all)", message)
    if not removed:
        return jsonify(status=MissionStatus.ERROR, message=message), MISSION_REFUSED_CODE
    if name:
        obstacles.pop(name, None)
    else:
        obstacles.clear()
    emit_obstacles_update()
    return jsonify(message=message), OK_CODE


def _number(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def _obstacle_from(body):
    """Return the requested obstacle and None, or None and why it is refused."""
    shape = body.get("shape", DEFAULT_SHAPE)
    color = body.get("color", DEFAULT_COLOR)
    size = body.get("size", DEFAULT_SIZE_M)
    height = body.get("height", DEFAULT_HEIGHT_M)
    x, y = body.get("x"), body.get("y")
    if shape not in SHAPES:
        return None, f"shape must be one of {', '.join(SHAPES)}"
    if not isinstance(color, str) or not re.fullmatch(r"#[0-9a-fA-F]{6}", color):
        return None, "color must be #rrggbb"
    for field, value, (low, high) in (("size", size, SIZE_RANGE_M), ("height", height, HEIGHT_RANGE_M)):
        if not _number(value) or not low <= value <= high:
            return None, f"{field} must be a number from {low} to {high} m"
    if not _number(x) or not _number(y):
        return None, "x and y must be numbers"
    return {"shape": shape, "color": color, "size": float(size), "height": float(height),
            "x": float(x), "y": float(y)}, None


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
        return (
            jsonify(
                status=MissionStatus.ERROR,
                message="threshold must be a number between 0 and 100",
            ),
            BAD_REQUEST_CODE,
        )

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
    mission_id = None
    if status_code == OK_CODE:
        mission_id = mission_logger.start(
            [robot_id for robot_id, result in results.items() if result["accepted"]], requested_at)
        emit_missions_update()

    status = MissionStatus.MOVING if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, algorithmId=DEFAULT_ALGORITHM_ID,
                   results=results, missionId=mission_id), status_code


@api.route("/api/mission/stop", methods=["POST"])
def stop_mission():
    robot_ids, results, status_code = _send_to_robots(robot_client.stop_mission)
    logger.info("Mission stop: %s", results)

    status = MissionStatus.STOPPED if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=results), status_code
