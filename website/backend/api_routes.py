import logging
import math
import re
import time
from concurrent.futures import ThreadPoolExecutor

from flask import Blueprint, jsonify, request
from pydantic import ValidationError

import command_executor
import nl_translator
from constants.command import MAX_INSTRUCTION_LENGTH, CommandAction, CommandStatus
from constants.http_status import (
    ACCEPTED_CODE,
    BAD_REQUEST_CODE,
    COMMAND_UNAVAILABLE_CODE,
    MISSION_REFUSED_CODE,
    NOT_FOUND_CODE,
    NOT_IMPLEMENTED_CODE,
    NOT_IMPLEMENTED_MESSAGE,
    OK_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import (
    DEFAULT_ALGORITHM_ID,
    DEFAULT_MISSION_SORT,
    DESCENDING_ORDER,
    MISSION_ALREADY_RUNNING,
    MISSION_SORT_ATTRIBUTES,
    MISSION_SORT_ORDERS,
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
from mission_analysis import analyse
from robot_client import RobotUnavailable, UnknownRobot
from schemas import CommandPlanSchema, TrajectorySchema, validation_message
from socket_events import emit_missions_update, emit_obstacles_update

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
    try:
        waypoints = _waypoints_from(request.get_json(silent=True))
    except ValidationError as error:
        return jsonify(id=robot_id, accepted=False, message=validation_message(error)), BAD_REQUEST_CODE
    try:
        accepted, message = robot_client.follow_trajectory(robot_id, waypoints)
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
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
    robot_ids, results, status_code = _send_to_robots(robot_client.return_home, _requested_robots())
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
    sort = request.args.get("sort", DEFAULT_MISSION_SORT)
    if sort not in MISSION_SORT_ATTRIBUTES:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"sort must be one of {', '.join(MISSION_SORT_ATTRIBUTES)}"), BAD_REQUEST_CODE
    order = request.args.get("order", DESCENDING_ORDER)
    if order not in MISSION_SORT_ORDERS:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"order must be one of {', '.join(MISSION_SORT_ORDERS)}"), BAD_REQUEST_CODE
    return jsonify(missions=mission_logger.missions(limit, sort, order == DESCENDING_ORDER),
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


@api.route("/api/config/battery-threshold", methods=["GET", "PUT"])
def battery_threshold():
    return _not_implemented()


def _requested_robots():
    return (request.get_json(silent=True) or {}).get("robots")


def _send_to_robots(command, robot_ids=None):
    """Send the command to each robot, every robot if robot_ids is empty."""
    robot_ids = robot_ids or robot_client.robot_ids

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


def _start_robots(robot_ids):
    """Start a mission on the robots and record it, whether the dashboard or a plan asked."""
    running = mission_logger.running_robots()
    if running:
        message = MISSION_ALREADY_RUNNING.format(robots=", ".join(sorted(running)))
        robot_ids = robot_ids or robot_client.robot_ids
        return robot_ids, {robot_id: {"accepted": False, "message": message} for robot_id in robot_ids}, \
            MISSION_REFUSED_CODE, None
    requested_at = time.monotonic()
    robot_ids, results, status_code = _send_to_robots(
        lambda robot_id: robot_client.start_mission(robot_id, DEFAULT_ALGORITHM_ID), robot_ids)
    logger.info("Mission start: %s", results)
    mission_id = None
    if status_code == OK_CODE:
        mission_id = mission_logger.start(
            [robot_id for robot_id, result in results.items() if result["accepted"]], requested_at)
        emit_missions_update()
    return robot_ids, results, status_code, mission_id


@api.route("/api/mission/start", methods=["POST"])
def start_mission():
    robot_ids, results, status_code, mission_id = _start_robots(_requested_robots())
    status = MissionStatus.MOVING if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, algorithmId=DEFAULT_ALGORITHM_ID,
                   results=results, missionId=mission_id), status_code


@api.route("/api/mission/stop", methods=["POST"])
def stop_mission():
    # The operator's stop wins over a natural-language plan's next steps.
    command_executor.cancel()
    robot_ids, results, status_code = _send_to_robots(robot_client.stop_mission, _requested_robots())
    logger.info("Mission stop: %s", results)

    status = MissionStatus.STOPPED if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=results), status_code


# --- Natural-language commands (R.F.21) ---


# The robot actions a plan can hold; command_executor runs wait and open_page itself.
_COMMAND_ACTIONS = {
    CommandAction.START_MISSION: lambda robot_ids: _start_robots(robot_ids)[:3],
    CommandAction.STOP_MISSION: lambda robot_ids: _send_to_robots(robot_client.stop_mission, robot_ids),
    CommandAction.RETURN_TO_BASE: lambda robot_ids: _send_to_robots(robot_client.return_home, robot_ids),
    CommandAction.IDENTIFY: lambda robot_ids: _send_to_robots(robot_client.identify, robot_ids),
}


@api.route("/api/command/interpret", methods=["POST"])
def interpret_command():
    body = request.get_json(silent=True)
    text = body.get("text") if isinstance(body, dict) else None
    if not isinstance(text, str) or not text.strip() or len(text) > MAX_INSTRUCTION_LENGTH:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"text must be 1 to {MAX_INSTRUCTION_LENGTH} characters"), BAD_REQUEST_CODE
    in_mission = mission_logger.running_robots()
    robots = [{**robot, "in_mission": robot["id"] in in_mission} for robot in robot_client.robots()]
    try:
        plan = nl_translator.interpret(text.strip(), robots)
    except nl_translator.TranslationUnavailable as error:
        logger.warning("Instruction %r not translated: %s", text, error)
        return jsonify(status=MissionStatus.ERROR, message=str(error)), COMMAND_UNAVAILABLE_CODE
    return jsonify(plan), OK_CODE


@api.route("/api/command/execute", methods=["POST"])
def execute_command():
    # Checked again: the steps come back from the browser, not straight from the model.
    try:
        steps = CommandPlanSchema.model_validate(request.get_json(silent=True)).model_dump(mode="json")["steps"]
    except ValidationError as error:
        return jsonify(status=MissionStatus.ERROR, message=validation_message(error)), BAD_REQUEST_CODE
    if not command_executor.start(steps, _COMMAND_ACTIONS):
        return jsonify(status=MissionStatus.ERROR, message="Another plan is still running"), MISSION_REFUSED_CODE
    logger.info("Natural-language plan started: %s", [step["action"] for step in steps])
    return jsonify(status=CommandStatus.RUNNING, steps=len(steps)), ACCEPTED_CODE
