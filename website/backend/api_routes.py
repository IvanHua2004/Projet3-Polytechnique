"""HTTP REST API routes for fleet control, missions, obstacles, and configuration."""

import logging
import math
import re
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from typing import Any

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
    DEFAULT_MISSION_SORT,
    DESCENDING_ORDER,
    MISSION_SORT_ATTRIBUTES,
    MISSION_SORT_ORDERS,
    MissionDeletion,
    MissionKind,
)
from constants.mission_status import MissionStatus
from constants.robot_state import RobotState
from constants.obstacle import (
    DEFAULT_COLOR,
    DEFAULT_HEIGHT_M,
    DEFAULT_SHAPE,
    DEFAULT_SIZE_M,
    HEIGHT_RANGE_M,
    SHAPES,
    SIZE_RANGE_M,
)
from constants.robot_types import RobotId, RobotIds
from constants.server import MAX_BATTERY_THRESHOLD, MIN_BATTERY_THRESHOLD
from extensions import alert_logger, geofence, mission_logger, obstacles, obstacles_lock, robot_client
from mission_analysis import analyse
from robot_client import RobotUnavailable, UnknownRobot
from schemas import GeofenceSchema, TrajectorySchema, validation_message
from socket_events import emit_geofence_update, emit_missions_update, emit_obstacles_update, resend_geofence

api = Blueprint("api", __name__)

logger = logging.getLogger(__name__)

HEX_COLOR_PATTERN = re.compile(r"#[0-9a-fA-F]{6}")
ApiResponse = Response | tuple[Response, int]


def _not_implemented() -> tuple[Response, int]:
    return jsonify(status=MissionStatus.ERROR, message=NOT_IMPLEMENTED_MESSAGE), NOT_IMPLEMENTED_CODE


def _run_robot_command(
    robot_id: RobotId,
    action: Callable[[], tuple[bool, str]],
    log_label: str,
) -> tuple[Response, int]:
    """Execute a single-robot RPC action and map exceptions to HTTP responses."""
    try:
        accepted, message = action()
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
    except UnknownRobot as error:
        accepted, message, status_code = False, str(error), MISSION_REFUSED_CODE
    except RobotUnavailable as error:
        accepted, message, status_code = False, str(error), ROBOT_UNAVAILABLE_CODE
    logger.info("%s %s: %s", log_label, robot_id, message)
    return jsonify(id=robot_id, accepted=accepted, message=message), status_code


# --- Robots ---


@api.route("/api/robots", methods=["GET"])
def list_robots() -> Response:
    """Return the latest known state and telemetry of every configured robot."""
    return jsonify(robots=robot_client.robots())


@api.route("/api/robots/<robot_id>/identify", methods=["POST"])
def identify_robot(robot_id: RobotId) -> tuple[Response, int]:
    """Trigger the physical identification gesture on a single robot."""
    return _run_robot_command(robot_id, lambda: robot_client.identify(robot_id), "Identify")


@api.route("/api/robots/<robot_id>/return_home", methods=["POST"])
@api.route("/api/robots/<robot_id>/return-to-base", methods=["POST"])
def return_home_robot(robot_id: RobotId) -> tuple[Response, int]:
    """Command a single robot to return to its home position."""
    return _run_robot_command(robot_id, lambda: robot_client.return_home(robot_id), "Return-to-base")


@api.route("/api/robots/<robot_id>/trajectory", methods=["POST"])
def follow_trajectory(robot_id: RobotId) -> tuple[Response, int]:
    """Validate and send a manual waypoint trajectory to a single robot."""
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
def cancel_trajectory(robot_id: RobotId) -> tuple[Response, int]:
    """Cancel the active manual trajectory on a single robot."""
    return _run_robot_command(
        robot_id, lambda: robot_client.stop_mission(robot_id), "Cancel trajectory of"
    )


def _waypoints_from(body: Any) -> list[dict[str, float]]:
    return TrajectorySchema.model_validate(body).model_dump()["waypoints"]


@api.route("/api/robots/<robot_id>/goto", methods=["POST"])
def goto_robot(robot_id: RobotId) -> tuple[Response, int]:
    """Placeholder endpoint for direct single-point navigation."""
    return _not_implemented()


@api.route("/api/robots/<robot_id>/paths", methods=["GET"])
def get_robot_paths(robot_id: RobotId) -> tuple[Response, int]:
    """Placeholder endpoint for querying robot path history."""
    return _not_implemented()


@api.route("/api/robots/<robot_id>/geofence", methods=["POST"])
def set_robot_geofence(robot_id: RobotId) -> tuple[Response, int]:
    """Placeholder endpoint for per-robot geofence configuration."""
    return _not_implemented()


# --- Safety zone (R.F.19) ---


@api.route("/api/geofence", methods=["GET"])
def get_geofence() -> Response:
    return jsonify(zone=geofence.zone)


@api.route("/api/geofence", methods=["PUT"])
def set_geofence() -> tuple[Response, int]:
    """One zone for the whole fleet: set on every robot, or on none if one of them refuses it."""
    try:
        zone = GeofenceSchema.model_validate(request.get_json(silent=True)).model_dump()
    except ValidationError as error:
        return jsonify(zone=geofence.zone, message=validation_message(error)), BAD_REQUEST_CODE

    with geofence.lock:
        checks = _ask_robots(lambda robot_id: robot_client.set_geofence(robot_id, zone, validate_only=True),
                             robot_client.robot_ids)
        problem = _geofence_problem(checks)
        if problem is not None:
            status_code, message = problem
            logger.info("Safety zone %s refused: %s", zone, message)
            return jsonify(zone=geofence.zone, message=message, results=_results(checks)), status_code
        geofence.store(zone)
        ready = [robot_id for robot_id, (accepted, _, _) in checks.items() if accepted]
        answers = {**checks, **_ask_robots(lambda robot_id: robot_client.set_geofence(robot_id, zone), ready)}
    return _geofence_changed(answers, "Zone de sécurité appliquée")


@api.route("/api/geofence", methods=["DELETE"])
def remove_geofence() -> tuple[Response, int]:
    with geofence.lock:
        geofence.store(None)
        answers = _ask_robots(lambda robot_id: robot_client.set_geofence(robot_id, None), robot_client.robot_ids)
    return _geofence_changed(answers, "Zone de sécurité retirée")


def _geofence_problem(checks):
    """(status, message) if the fleet cannot take the zone. An OFFLINE robot gets it once back online."""
    refusals = [f"{robot_id} : {message}" for robot_id, (accepted, message, unavailable) in checks.items()
                if not accepted and not unavailable]
    if refusals:
        return MISSION_REFUSED_CODE, "; ".join(refusals)
    silent = [f"{robot_id} : {message}" for robot_id, (_, message, unavailable) in checks.items()
              if unavailable and robot_client.state(robot_id) != RobotState.OFFLINE]
    if silent or not any(accepted for accepted, _, _ in checks.values()):
        return ROBOT_UNAVAILABLE_CODE, "; ".join(silent) or "Aucun robot n'a pu être joint"
    return None


def _geofence_changed(answers, message):
    # An online robot that missed the change will not come back online to get it.
    for robot_id, (accepted, _, _) in answers.items():
        if not accepted and robot_client.state(robot_id) != RobotState.OFFLINE:
            resend_geofence(robot_id)
    emit_geofence_update()
    results = _results(answers)
    logger.info("%s (%s): %s", message, geofence.zone, results)
    return jsonify(zone=geofence.zone, message=message, results=results), OK_CODE


# --- Missions ---


@api.route("/api/missions/start", methods=["POST"])
def start_mission_contract() -> tuple[Response, int]:
    """Placeholder endpoint for contract-versioned mission start."""
    return _not_implemented()


@api.route("/api/missions/end", methods=["POST"])
def end_mission() -> tuple[Response, int]:
    """Placeholder endpoint for contract-versioned mission end."""
    return _not_implemented()


@api.route("/api/missions/return-to-base", methods=["POST"])
@api.route("/api/mission/return-to-base", methods=["POST"])
@api.route("/api/mission/return_home", methods=["POST"])
def return_to_base() -> tuple[Response, int]:
    """Command the selected robots (or entire fleet) to return to base."""
    robot_ids, results, status_code = _send_to_robots(robot_client.return_home)
    logger.info("Return to base: %s", results)
    status = MissionStatus.RETURNING if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=results), status_code


@api.route("/api/missions/save", methods=["POST"])
def save_mission() -> tuple[Response, int]:
    """Placeholder endpoint for manual mission persistence."""
    return _not_implemented()


@api.route("/api/missions", methods=["GET"])
def list_missions() -> ApiResponse:
    """List persisted missions with optional limit, sort field, and order."""
    limit = request.args.get("limit", type=int)
    if "limit" in request.args and (limit is None or limit < 1):
        return jsonify(status=MissionStatus.ERROR, message="limit doit être un entier positif"), BAD_REQUEST_CODE
    sort = request.args.get("sort", DEFAULT_MISSION_SORT)
    if sort not in MISSION_SORT_ATTRIBUTES:
        return (
            jsonify(status=MissionStatus.ERROR, message=f"sort must be one of {', '.join(MISSION_SORT_ATTRIBUTES)}"),
            BAD_REQUEST_CODE,
        )
    order = request.args.get("order", DESCENDING_ORDER)
    if order not in MISSION_SORT_ORDERS:
        return (
            jsonify(status=MissionStatus.ERROR, message=f"order must be one of {', '.join(MISSION_SORT_ORDERS)}"),
            BAD_REQUEST_CODE,
        )
    return jsonify(
        missions=mission_logger.missions(limit, sort, order == DESCENDING_ORDER),
        total=mission_logger.count(),
    )


@api.route("/api/missions/analysis", methods=["GET"])
def missions_analysis() -> Response:
    """Return aggregated analytics for all completed missions."""
    return jsonify(missions=analyse(mission_logger.documents()))


@api.route("/api/missions/<mission_id>", methods=["GET"])
def get_mission(mission_id: str) -> tuple[Response, int]:
    """Placeholder endpoint for mission summary lookup."""
    return _not_implemented()


@api.route("/api/missions/<int:mission_id>", methods=["DELETE"])
def delete_mission(mission_id):
    deletion = mission_logger.delete(mission_id)
    if deletion == MissionDeletion.MISSING:
        return jsonify(status=MissionStatus.ERROR, message=f"Mission inconnue : {mission_id}"), NOT_FOUND_CODE
    if deletion == MissionDeletion.RUNNING:
        message = f"La mission {mission_id} est en cours : terminez-la avant de la supprimer"
        return jsonify(status=MissionStatus.ERROR, message=message), MISSION_REFUSED_CODE
    logger.info("Mission %s deleted", mission_id)
    emit_missions_update()
    return jsonify(id=mission_id, message=f"Mission {mission_id} supprimée"), OK_CODE


@api.route("/api/missions", methods=["DELETE"])
def delete_finished_missions():
    """Every mission that is over, or those of ?ids=1,2,3; the ones running stay."""
    ids = request.args.get("ids")
    try:
        chosen = None if ids is None else [int(mission_id) for mission_id in ids.split(",")]
    except ValueError:
        message = f"Identifiants de mission invalides : {ids}"
        return jsonify(status=MissionStatus.ERROR, message=message), BAD_REQUEST_CODE
    deleted = mission_logger.delete_finished(chosen)
    logger.info("%d finished mission(s) deleted", deleted)
    emit_missions_update()
    return jsonify(deleted=deleted, message=f"{deleted} mission(s) supprimée(s)"), OK_CODE


@api.route("/api/missions/<int:mission_id>/logs", methods=["GET"])
def get_mission_logs(mission_id: int) -> ApiResponse:
    """Return the full event log for a recorded mission."""
    mission = mission_logger.mission(mission_id)
    if mission is None:
        return jsonify(status=MissionStatus.ERROR, message=f"Mission inconnue : {mission_id}"), NOT_FOUND_CODE
    return jsonify(mission)


@api.route("/api/missions/<int:mission_id>/map", methods=["GET"])
def get_mission_map(mission_id: int) -> ApiResponse:
    """Return the saved occupancy map image for a recorded mission."""
    mission_map = mission_logger.mission_map(mission_id)
    if mission_map is None:
        message = f"Aucune carte enregistrée pour la mission {mission_id}"
        return jsonify(status=MissionStatus.ERROR, message=message), NOT_FOUND_CODE
    return jsonify(mission_map)


# --- Safety alerts ---


@api.route("/api/alerts", methods=["GET"])
def list_alerts():
    limit = request.args.get("limit", type=int)
    if "limit" in request.args and (limit is None or limit < 1):
        return jsonify(status=MissionStatus.ERROR, message="limit doit être un entier positif"), BAD_REQUEST_CODE
    return jsonify(alerts=alert_logger.alerts(limit), total=alert_logger.count())


# --- Obstacles ---


@api.route("/api/obstacles", methods=["GET"])
def list_obstacles() -> Response:
    """List all simulation obstacles currently tracked by the backend."""
    with obstacles_lock:
        current = list(obstacles.values())
    return jsonify(obstacles=current)


@api.route("/api/obstacles", methods=["POST"])
def add_obstacle() -> tuple[Response, int]:
    """Validate and spawn a new obstacle in Gazebo via the obstacle bridge."""
    body = request.get_json(silent=True) or {}
    obstacle, invalid = _obstacle_from(body)
    if invalid or obstacle is None:
        return jsonify(status=MissionStatus.ERROR, message=invalid), BAD_REQUEST_CODE
    try:
        answer = robot_client.spawn_obstacle(**obstacle, force=bool(body.get("force", False)))
    except RobotUnavailable as error:
        return jsonify(status=MissionStatus.ERROR, message=str(error)), ROBOT_UNAVAILABLE_CODE
    logger.info("Obstacle at (%.2f, %.2f): %s", obstacle["x"], obstacle["y"], answer["message"])
    if not answer["success"]:
        return jsonify(status=MissionStatus.ERROR, message=answer["message"]), MISSION_REFUSED_CODE
    placed = {**obstacle, "name": answer["name"], "x": answer["x"], "y": answer["y"]}
    with obstacles_lock:
        obstacles[placed["name"]] = placed
    emit_obstacles_update()
    return jsonify(obstacle=placed, message=answer["message"]), OK_CODE


@api.route("/api/obstacles", methods=["DELETE"])
@api.route("/api/obstacles/<name>", methods=["DELETE"])
def remove_obstacles(name: str = "") -> tuple[Response, int]:
    """Remove one obstacle by name, or all bridge-spawned obstacles if empty."""
    try:
        removed, message = robot_client.remove_obstacle(name)
    except RobotUnavailable as error:
        return jsonify(status=MissionStatus.ERROR, message=str(error)), ROBOT_UNAVAILABLE_CODE
    logger.info("Remove obstacle %s: %s", name or "(all)", message)
    if not removed:
        return jsonify(status=MissionStatus.ERROR, message=message), MISSION_REFUSED_CODE
    with obstacles_lock:
        if name:
            obstacles.pop(name, None)
        else:
            obstacles.clear()
    emit_obstacles_update()
    return jsonify(message=message), OK_CODE


def _number(value: Any) -> bool:
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


FIELD_NAMES = {"size": "la taille", "height": "la hauteur"}


def _obstacle_from(body: dict[str, Any]) -> tuple[dict[str, Any] | None, str | None]:
    """Validate an obstacle payload.

    Args:
        body: Parsed JSON request body.

    Returns:
        Tuple of ``(obstacle_dict, None)`` when valid, or ``(None, error_message)``.
    """
    shape = body.get("shape", DEFAULT_SHAPE)
    color = body.get("color", DEFAULT_COLOR)
    size = body.get("size", DEFAULT_SIZE_M)
    height = body.get("height", DEFAULT_HEIGHT_M)
    x, y = body.get("x"), body.get("y")
    if shape not in SHAPES:
        return None, f"shape must be one of {', '.join(SHAPES)}"
    if not isinstance(color, str) or not HEX_COLOR_PATTERN.fullmatch(color):
        return None, "color must be #rrggbb"
    for field, value, (low, high) in (("size", size, SIZE_RANGE_M), ("height", height, HEIGHT_RANGE_M)):
        if not _number(value) or not low <= value <= high:
            low_text, high_text = (f"{bound:g}".replace(".", ",") for bound in (low, high))
            return None, f"{FIELD_NAMES[field]} doit être un nombre de {low_text} à {high_text} m"
    if not _number(x) or not _number(y):
        return None, "x and y must be numbers"
    return {
        "shape": shape,
        "color": color,
        "size": float(size),
        "height": float(height),
        "x": float(x),
        "y": float(y),
    }, None


# --- Config ---


@api.route("/api/config/battery-threshold", methods=["GET", "PUT"])
def battery_threshold() -> ApiResponse:
    """Get or update the automatic return-to-home battery threshold."""
    if request.method == "GET":
        return jsonify(threshold=robot_client.battery_threshold)
    body = request.get_json(silent=True) or {}
    threshold = body.get("threshold")
    if not _number(threshold) or not MIN_BATTERY_THRESHOLD <= threshold <= MAX_BATTERY_THRESHOLD:
        return (
            jsonify(
                status=MissionStatus.ERROR,
                message=f"threshold must be a number from {int(MIN_BATTERY_THRESHOLD)} to {int(MAX_BATTERY_THRESHOLD)}",
            ),
            BAD_REQUEST_CODE,
        )
    value = float(threshold)
    robot_client.battery_threshold = value
    results: dict[str, dict[str, Any]] = {}
    for robot_id in robot_client.robot_ids:
        try:
            accepted, message = robot_client.set_battery_threshold(robot_id, value)
            results[robot_id] = {"accepted": accepted, "message": message}
        except RobotUnavailable as error:
            results[robot_id] = {"accepted": False, "message": str(error)}
    logger.info("Battery threshold set to %.1f%%: %s", value, results)
    return jsonify(threshold=value, results=results), OK_CODE


def _ask_robots(
    command: Callable[[RobotId], tuple[bool, str]],
    robot_ids: RobotIds,
) -> dict[RobotId, tuple[bool, str, bool]]:
    """Send command to each robot at once; return {robot_id: (accepted, message, unavailable)}."""
    def send(robot_id: RobotId) -> tuple[bool, str, bool]:
        try:
            return (*command(robot_id), False)
        except UnknownRobot as error:
            return False, str(error), False
        except RobotUnavailable as error:
            return False, str(error), True

    if not robot_ids:
        return {}
    # In parallel: a robot that does not answer holds the others up to its timeout.
    with ThreadPoolExecutor(max_workers=len(robot_ids)) as executor:
        return dict(zip(robot_ids, executor.map(send, robot_ids)))


def _results(answers: dict[RobotId, tuple[bool, str, bool]]) -> dict[RobotId, dict[str, Any]]:
    return {
        robot_id: {"accepted": accepted, "message": message}
        for robot_id, (accepted, message, _) in answers.items()
    }


def _send_to_robots(
    command: Callable[[RobotId], tuple[bool, str]],
) -> tuple[RobotIds, dict[RobotId, dict[str, Any]], int]:
    """Dispatch a robot command concurrently across the requested robots."""
    robot_ids: RobotIds = (request.get_json(silent=True) or {}).get("robots") or robot_client.robot_ids
    answers = _ask_robots(command, robot_ids)

    results = _results(answers)
    unavailable = sum(1 for _, _, was_unavailable in answers.values() if was_unavailable)

    if any(result["accepted"] for result in results.values()):
        status_code = OK_CODE
    elif unavailable == len(results):
        status_code = ROBOT_UNAVAILABLE_CODE
    else:
        status_code = MISSION_REFUSED_CODE
    return robot_ids, results, status_code


@api.route("/api/mission/start", methods=["POST"])
def start_mission() -> tuple[Response, int]:
    """Start an autonomous exploration mission on the selected robots."""
    requested_at = time.monotonic()
    robot_ids, results, status_code = _send_to_robots(
        lambda robot_id: robot_client.start_mission(robot_id, DEFAULT_ALGORITHM_ID)
    )
    logger.info("Mission start: %s", results)
    mission_id = None
    if status_code == OK_CODE:
        mission_id = mission_logger.start(
            [robot_id for robot_id, result in results.items() if result["accepted"]],
            requested_at,
        )
        emit_missions_update()

    status = MissionStatus.MOVING if status_code == OK_CODE else MissionStatus.ERROR
    return (
        jsonify(
            status=status,
            robots=robot_ids,
            algorithmId=DEFAULT_ALGORITHM_ID,
            results=results,
            missionId=mission_id,
        ),
        status_code,
    )


@api.route("/api/mission/stop", methods=["POST"])
def stop_mission() -> tuple[Response, int]:
    """Stop the active mission on the selected robots."""
    robot_ids, results, status_code = _send_to_robots(robot_client.stop_mission)
    logger.info("Mission stop: %s", results)

    status = MissionStatus.STOPPED if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=results), status_code


@api.route("/api/semantic-objects", methods=["GET"])
def list_semantic_objects() -> Response:
    """Return all merged semantic objects detected by the fleet."""
    return jsonify(objects=robot_client.semantic_objects())
