"""HTTP REST routes (/api/*) for the ground station backend."""

from collections.abc import Callable
import logging
import math
import re
import time
from typing import Any

from flask import Blueprint, Response, jsonify, request, send_file
from pydantic import ValidationError

import command_executor
import nl_translator
import socket_events
from constants.command import MAX_INSTRUCTION_LENGTH, CommandAction, CommandStatus
from constants.geofence import GEOFENCE_LOCKED_MESSAGE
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
    SERVER_ERROR_CODE,
)
from constants.mission import (
    DEFAULT_ALGORITHM_ID,
    DEFAULT_BATTERY_THRESHOLD,
    DEFAULT_MISSION_SORT,
    DESCENDING_ORDER,
    MISSION_ALREADY_RUNNING,
    MISSION_SORT_ATTRIBUTES,
    MISSION_SORT_ORDERS,
    MissionDeletion,
    MissionKind,
)
from constants.mission_status import MissionStatus
from constants.obstacle import (
    CYLINDER_SHAPE,
    DEFAULT_COLOR,
    DEFAULT_HEIGHT_M,
    DEFAULT_SHAPE,
    DEFAULT_SIZE_M,
    HEIGHT_RANGE_M,
    MODEL_FOOTPRINTS_M,
    SHAPES,
    SIZE_RANGE_M,
)
from constants.patrol import PATROL_CONFIG_PATH, SNAPSHOT_MIMETYPE
from constants.robot_state import RobotState
from constants.trajectory import TrajectoryMode
from extensions import (
    alert_logger,
    geofence,
    mission_logger,
    obstacles,
    path_planner,
    robot_client,
    snapshot_store,
)
from fleet import ask_robots, remove_geofence, results, return_home, share_geofence
from map_image import (
    saved_map_to_jpg,
    saved_map_to_pgm,
    saved_map_to_png,
    saved_map_to_yaml,
    unexplored_points,
)
from mission_analysis import analyse
from path_planner import PlanningError, robot_obstacles
from patrol_snapshots import snapshot_view
from robot_client import RobotUnavailable, UnknownRobot
from schemas import (
    CommandPlanSchema,
    GeofenceSchema,
    PatrolSchema,
    TrajectorySchema,
    parse_mission_ids,
    validation_message,
)
from socket_events import emit_missions_update, emit_obstacles_update, emit_semantic_objects_update

ApiResponse = Response | tuple[Response, int]

api = Blueprint("api", __name__)

logger = logging.getLogger(__name__)


def _not_implemented() -> tuple[Response, int]:
    return jsonify(status=MissionStatus.ERROR, message=NOT_IMPLEMENTED_MESSAGE), NOT_IMPLEMENTED_CODE


# --- Robots ---


@api.route("/api/robots", methods=["GET"])
def list_robots() -> Response:
    return jsonify(robots=robot_client.robots())


@api.route("/api/robots/<robot_id>/identify", methods=["POST"])
def identify_robot(robot_id: str) -> tuple[Response, int]:
    try:
        accepted, message = robot_client.identify(robot_id)
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
    except UnknownRobot as error:
        accepted, message, status_code = False, str(error), MISSION_REFUSED_CODE
    except RobotUnavailable as error:
        accepted, message, status_code = False, str(error), ROBOT_UNAVAILABLE_CODE
    logger.info("Identify %s: %s", robot_id, message)
    return jsonify(id=robot_id, accepted=accepted, message=message), status_code


@api.route("/api/robots/<robot_id>/trajectory", methods=["POST"])
def follow_trajectory(robot_id: str) -> tuple[Response, int]:
    try:
        trajectory = TrajectorySchema.model_validate(request.get_json(silent=True)).model_dump()
    except ValidationError as error:
        return jsonify(id=robot_id, accepted=False, message=validation_message(error)), BAD_REQUEST_CODE
    waypoints, mode = trajectory["waypoints"], TrajectoryMode(trajectory["mode"])
    try:
        accepted, message = robot_client.follow_trajectory(robot_id, waypoints, mode)
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
    except UnknownRobot as error:
        accepted, message, status_code = False, str(error), MISSION_REFUSED_CODE
    except RobotUnavailable as error:
        accepted, message, status_code = False, str(error), ROBOT_UNAVAILABLE_CODE
    logger.info("Trajectory of %d waypoint(s) for %s: %s", len(waypoints), robot_id, message)
    return jsonify(id=robot_id, accepted=accepted, message=message), status_code


@api.route("/api/robots/<robot_id>/trajectory", methods=["DELETE"])
def cancel_trajectory(robot_id: str) -> tuple[Response, int]:
    try:
        accepted, message = robot_client.stop_mission(robot_id)
        status_code = OK_CODE if accepted else MISSION_REFUSED_CODE
    except UnknownRobot as error:
        accepted, message, status_code = False, str(error), MISSION_REFUSED_CODE
    except RobotUnavailable as error:
        accepted, message, status_code = False, str(error), ROBOT_UNAVAILABLE_CODE
    logger.info("Cancel trajectory of %s: %s", robot_id, message)
    return jsonify(id=robot_id, accepted=accepted, message=message), status_code


@api.route("/api/robots/<robot_id>/goto", methods=["POST"])
def goto_robot(robot_id: str) -> tuple[Response, int]:
    return _not_implemented()


@api.route("/api/robots/<robot_id>/paths", methods=["GET"])
def get_robot_paths(robot_id: str) -> tuple[Response, int]:
    destination = {"x": request.args.get("x", type=float), "y": request.args.get("y", type=float)}
    if not all(_number(value) for value in destination.values()):
        return jsonify(id=robot_id, message="x et y doivent être des nombres"), BAD_REQUEST_CODE
    try:
        position = robot_client.position(robot_id)
    except UnknownRobot as error:
        return jsonify(id=robot_id, message=str(error)), MISSION_REFUSED_CODE
    if position is None:
        return jsonify(id=robot_id, message="La position du robot est inconnue"), MISSION_REFUSED_CODE
    try:
        paths = path_planner.candidates((position["x"], position["y"]), (destination["x"], destination["y"]),
                                        list(obstacles.values()) + robot_obstacles(robot_client.positions(), robot_id),
                                        geofence.zone)
    except PlanningError as error:
        return jsonify(id=robot_id, message=str(error)), MISSION_REFUSED_CODE
    logger.info("%d candidate path(s) for %s to (%.2f, %.2f)", len(paths), robot_id,
                destination["x"], destination["y"])
    return jsonify(id=robot_id, destination=destination, paths=paths), OK_CODE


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
    if _returning_home():
        return _geofence_locked()

    with geofence.lock:
        checks = ask_robots(lambda robot_id: robot_client.set_geofence(robot_id, zone, validate_only=True),
                             robot_client.robot_ids)
        problem = _geofence_problem(checks)
        if problem is not None:
            status_code, message = problem
            logger.info("Safety zone %s refused: %s", zone, message)
            return jsonify(zone=geofence.zone, message=message, results=results(checks)), status_code
        geofence.store(zone)
        ready = [robot_id for robot_id, (accepted, _, _) in checks.items() if accepted]
        answers = {**checks, **ask_robots(lambda robot_id: robot_client.set_geofence(robot_id, zone), ready)}
    share_geofence(answers)
    return _geofence_changed(answers, "Zone de sécurité appliquée")


@api.route("/api/geofence", methods=["DELETE"])
def delete_geofence() -> tuple[Response, int]:
    return _geofence_changed(remove_geofence(), "Zone de sécurité retirée")


def _returning_home() -> bool:
    return any(robot_client.state(robot_id) == RobotState.RETURNING for robot_id in robot_client.robot_ids)


def _geofence_locked() -> tuple[Response, int]:
    return jsonify(zone=geofence.zone, message=GEOFENCE_LOCKED_MESSAGE), MISSION_REFUSED_CODE


def _geofence_problem(checks: dict[str, tuple[bool, str, bool]]) -> tuple[int, str] | None:
    """Return (status, message) if the fleet cannot take the zone; OFFLINE robots get it on reconnect."""
    refusals = [f"{robot_id} : {message}" for robot_id, (accepted, message, unavailable) in checks.items()
                if not accepted and not unavailable]
    if refusals:
        return MISSION_REFUSED_CODE, "; ".join(refusals)
    silent = [f"{robot_id} : {message}" for robot_id, (_, message, unavailable) in checks.items()
              if unavailable and robot_client.state(robot_id) != RobotState.OFFLINE]
    if silent or not any(accepted for accepted, _, _ in checks.values()):
        return ROBOT_UNAVAILABLE_CODE, "; ".join(silent) or "Aucun robot n'a pu être joint"
    return None


def _geofence_changed(answers: dict[str, tuple[bool, str, bool]], message: str) -> tuple[Response, int]:
    robot_results = results(answers)
    logger.info("%s (%s): %s", message, geofence.zone, robot_results)
    return jsonify(zone=geofence.zone, message=message, results=robot_results), OK_CODE


# --- Missions ---


@api.route("/api/missions/start", methods=["POST"])
def start_mission_contract() -> tuple[Response, int]:
    return _not_implemented()


@api.route("/api/missions/end", methods=["POST"])
def end_mission() -> tuple[Response, int]:
    return _not_implemented()


@api.route("/api/missions/return-to-base", methods=["POST"])
@api.route("/api/mission/return-to-base", methods=["POST"])
@api.route("/api/mission/return_home", methods=["POST"])
def return_to_base() -> tuple[Response, int]:
    robot_ids, answers = return_home()
    robot_results = results(answers)
    logger.info("Return to base: %s", robot_results)
    status_code = _fleet_status_code(answers)
    status = MissionStatus.RETURNING if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=robot_results), status_code


@api.route("/api/missions/save", methods=["POST"])
def save_mission() -> tuple[Response, int]:
    return _not_implemented()


@api.route("/api/missions", methods=["GET"])
def list_missions() -> ApiResponse:
    limit = request.args.get("limit", type=int)
    if "limit" in request.args and (limit is None or limit < 1):
        return jsonify(status=MissionStatus.ERROR, message="limit doit être un entier positif"), BAD_REQUEST_CODE
    page = request.args.get("page", type=int)
    if "page" in request.args and (page is None or page < 1):
        return jsonify(status=MissionStatus.ERROR, message="page doit être un entier positif"), BAD_REQUEST_CODE
    sort = request.args.get("sort", DEFAULT_MISSION_SORT)
    if sort not in MISSION_SORT_ATTRIBUTES:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"sort doit valoir {', '.join(MISSION_SORT_ATTRIBUTES)}"), BAD_REQUEST_CODE
    order = request.args.get("order", DESCENDING_ORDER)
    if order not in MISSION_SORT_ORDERS:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"order doit valoir {', '.join(MISSION_SORT_ORDERS)}"), BAD_REQUEST_CODE
    offset = ((page or 1) - 1) * limit if limit is not None else 0
    return jsonify(missions=mission_logger.missions(limit, sort, order == DESCENDING_ORDER, offset=offset),
                   total=mission_logger.count())


@api.route("/api/missions/analysis", methods=["GET"])
def missions_analysis() -> Response:
    return jsonify(missions=analyse(mission_logger.documents()))


@api.route("/api/missions/<mission_id>", methods=["GET"])
def get_mission(mission_id: str) -> tuple[Response, int]:
    return _not_implemented()


@api.route("/api/missions/<int:mission_id>", methods=["DELETE"])
def delete_mission(mission_id: int) -> tuple[Response, int]:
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
def delete_finished_missions() -> tuple[Response, int]:
    """Every mission that is over, or those of ?ids=1,2,3; the ones running stay."""
    try:
        chosen = parse_mission_ids(request.args.get("ids"))
    except ValueError as error:
        return jsonify(status=MissionStatus.ERROR, message=str(error)), BAD_REQUEST_CODE
    deleted = mission_logger.delete_finished(chosen)
    logger.info("%d finished mission(s) deleted", deleted)
    emit_missions_update()
    return jsonify(deleted=deleted, message=f"{deleted} mission(s) supprimée(s)"), OK_CODE


@api.route("/api/missions/<int:mission_id>/logs", methods=["GET"])
def get_mission_logs(mission_id: int) -> ApiResponse:
    mission = mission_logger.mission(mission_id)
    if mission is None:
        return jsonify(status=MissionStatus.ERROR, message=f"Mission inconnue : {mission_id}"), NOT_FOUND_CODE
    return jsonify(mission)


@api.route("/api/missions/<int:mission_id>/snapshots", methods=["GET"])
def get_mission_snapshots(mission_id: int) -> ApiResponse:
    snapshots = mission_logger.snapshots(mission_id)
    if snapshots is None:
        return jsonify(status=MissionStatus.ERROR, message=f"Mission inconnue : {mission_id}"), NOT_FOUND_CODE
    return jsonify(snapshots=[snapshot_view(mission_id, snapshot) for snapshot in snapshots])


@api.route("/api/missions/<int:mission_id>/snapshots/<int:snapshot_id>/image", methods=["GET"])
def get_snapshot_image(mission_id: int, snapshot_id: int) -> ApiResponse:
    path = snapshot_store.path(mission_id, snapshot_id)
    if path is None:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"Pas de photo {snapshot_id} pour la mission {mission_id}"), NOT_FOUND_CODE
    return send_file(path, mimetype=SNAPSHOT_MIMETYPE)


@api.route("/api/missions/<int:mission_id>/map", methods=["GET"])
def get_mission_map(mission_id: int) -> ApiResponse:
    mission_map = mission_logger.mission_map(mission_id)
    if mission_map is None:
        message = f"Aucune carte enregistrée pour la mission {mission_id}"
        return jsonify(status=MissionStatus.ERROR, message=message), NOT_FOUND_CODE
    return jsonify(mission_map)


def _mission_map_export(
    mission_id: int,
    payload_builder: Callable[[dict[str, Any], list[dict[str, Any]], list[dict[str, Any]]], bytes | str],
    mimetype: str,
    extension: str,
) -> ApiResponse:
    bundle = mission_logger.mission_map_bundle(mission_id)
    if bundle is None:
        message = f"Aucune carte enregistrée pour la mission {mission_id}"
        return jsonify(status=MissionStatus.ERROR, message=message), NOT_FOUND_CODE
    mission_map, semantic_objects, placed_obstacles = bundle
    return Response(
        payload_builder(mission_map, semantic_objects, placed_obstacles),
        mimetype=mimetype,
        headers={"Content-Disposition": f'attachment; filename="mission_{mission_id}.{extension}"'},
    )


@api.route("/api/missions/<int:mission_id>/map/pgm", methods=["GET"])
def get_mission_map_pgm(mission_id: int) -> Response | tuple[Response, int]:
    return _mission_map_export(
        mission_id,
        lambda mission_map, _semantic, _obstacles: saved_map_to_pgm(mission_map),
        "image/x-portable-graymap",
        "pgm",
    )


@api.route("/api/missions/<int:mission_id>/map/yaml", methods=["GET"])
def get_mission_map_yaml(mission_id: int) -> Response | tuple[Response, int]:
    return _mission_map_export(
        mission_id,
        lambda mission_map, _semantic, _obstacles: saved_map_to_yaml(mission_map, f"mission_{mission_id}.pgm"),
        "application/yaml",
        "yaml",
    )


@api.route("/api/missions/<int:mission_id>/map/png", methods=["GET"])
def get_mission_map_png(mission_id: int) -> Response | tuple[Response, int]:
    return _mission_map_export(mission_id, saved_map_to_png, "image/png", "png")


@api.route("/api/missions/<int:mission_id>/map/jpg", methods=["GET"])
def get_mission_map_jpg(mission_id: int) -> Response | tuple[Response, int]:
    return _mission_map_export(mission_id, saved_map_to_jpg, "image/jpeg", "jpg")


# --- Safety alerts ---


@api.route("/api/alerts", methods=["GET"])
def list_alerts() -> ApiResponse:
    limit = request.args.get("limit", type=int)
    if "limit" in request.args and (limit is None or limit < 1):
        return jsonify(status=MissionStatus.ERROR, message="limit doit être un entier positif"), BAD_REQUEST_CODE
    return jsonify(alerts=alert_logger.alerts(limit), total=alert_logger.count())


# --- Obstacles ---


@api.route("/api/obstacles", methods=["GET"])
def list_obstacles() -> Response:
    return jsonify(obstacles=list(obstacles.values()))


@api.route("/api/obstacles", methods=["POST"])
def add_obstacle() -> tuple[Response, int]:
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
def remove_obstacles(name: str = "") -> tuple[Response, int]:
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


def _number(value: Any) -> bool:
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


FIELD_NAMES = {"size": "la taille", "height": "la hauteur"}


def _obstacle_from(body: dict[str, Any]) -> tuple[dict[str, Any] | None, str | None]:
    """Return the requested obstacle and None, or None and why it is refused."""
    if "model" in body:
        return _model_from(body)
    shape = body.get("shape", DEFAULT_SHAPE)
    color = body.get("color", DEFAULT_COLOR)
    size = body.get("size", DEFAULT_SIZE_M)
    height = body.get("height", DEFAULT_HEIGHT_M)
    x, y = body.get("x"), body.get("y")
    if shape not in SHAPES:
        return None, f"la forme doit être {' ou '.join(SHAPES)}"
    if not isinstance(color, str) or not re.fullmatch(r"#[0-9a-fA-F]{6}", color):
        return None, "la couleur doit être au format #rrggbb"
    for field, value, (low, high) in (("size", size, SIZE_RANGE_M), ("height", height, HEIGHT_RANGE_M)):
        if not _number(value) or not low <= value <= high:
            low_text, high_text = (f"{bound:g}".replace(".", ",") for bound in (low, high))
            return None, f"{FIELD_NAMES[field]} doit être un nombre de {low_text} à {high_text} m"
    if not _number(x) or not _number(y):
        return None, "x et y doivent être des nombres"
    return {"shape": shape, "color": color, "size": float(size), "height": float(height),
            "x": float(x), "y": float(y)}, None


def _model_from(body: dict[str, Any]) -> tuple[dict[str, Any] | None, str | None]:
    """Validate a go2_sim_world model placement request."""
    model, x, y = body.get("model"), body.get("x"), body.get("y")
    if not isinstance(model, str) or model not in MODEL_FOOTPRINTS_M:
        return None, f"le modèle doit être l'un de : {', '.join(MODEL_FOOTPRINTS_M)}"
    if not _number(x) or not _number(y):
        return None, "x et y doivent être des nombres"
    return {"model": model, "shape": CYLINDER_SHAPE, "color": DEFAULT_COLOR,
            "size": MODEL_FOOTPRINTS_M[model], "height": DEFAULT_HEIGHT_M, "x": float(x), "y": float(y)}, None


# --- Patrol (R.F.29) ---


@api.route("/api/patrol", methods=["GET"])
def current_patrol() -> Response:
    patrol = mission_logger.latest_patrol()
    if patrol is not None:
        patrol["snapshots"] = [snapshot_view(patrol["id"], snapshot) for snapshot in patrol["snapshots"]]
    return jsonify(patrol=patrol)


@api.route("/api/patrol/checkpoints", methods=["GET"])
def patrol_checkpoints() -> ApiResponse:
    """Return the configured patrol checkpoints for known robots."""
    try:
        with open(PATROL_CONFIG_PATH, encoding="utf-8") as file:
            config = PatrolSchema.model_validate_json(file.read()).model_dump()
    except FileNotFoundError:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"Aucune configuration de patrouille à {PATROL_CONFIG_PATH}"), NOT_FOUND_CODE
    except ValidationError as error:
        return jsonify(status=MissionStatus.ERROR,
                       message=f"{PATROL_CONFIG_PATH}: {validation_message(error)}"), SERVER_ERROR_CODE
    unknown = sorted(set(config["robots"]) - set(robot_client.robot_ids))
    if unknown:
        logger.warning("Patrol configuration names robots that are not in ROBOT_IDS: %s", unknown)
    return jsonify(robots={robot_id: checkpoints for robot_id, checkpoints in config["robots"].items()
                           if robot_id not in unknown})


@api.route("/api/patrol/start", methods=["POST"])
def start_patrol() -> tuple[Response, int]:
    requested_at = time.monotonic()
    try:
        robots = PatrolSchema.model_validate(request.get_json(silent=True)).model_dump()["robots"]
    except ValidationError as error:
        return jsonify(status=MissionStatus.ERROR, message=validation_message(error)), BAD_REQUEST_CODE
    refusal = _unexplored_checkpoints(robots)
    if refusal:
        return jsonify(status=MissionStatus.ERROR, message=refusal), BAD_REQUEST_CODE
    running = mission_logger.running_robots()
    if running:
        message = MISSION_ALREADY_RUNNING.format(robots=", ".join(sorted(running)))
        return jsonify(status=MissionStatus.ERROR, message=message), MISSION_REFUSED_CODE
    robot_ids, robot_results, status_code = _send_to_robots(
        lambda robot_id: robot_client.start_patrol(robot_id, robots[robot_id]), list(robots))
    logger.info("Patrol start: %s", robot_results)
    mission_id = None
    if status_code == OK_CODE:
        accepted = [robot_id for robot_id, result in robot_results.items() if result["accepted"]]
        mission_id = mission_logger.start(accepted, requested_at, MissionKind.PATROL,
                                          {robot_id: robots[robot_id] for robot_id in accepted})
        emit_missions_update()
    status = MissionStatus.MOVING if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=robot_results, missionId=mission_id), status_code


def _unexplored_checkpoints(robots: dict[str, list[dict[str, float]]]) -> str | None:
    """Say why the checkpoints cannot be patrolled, if one of them is where no robot has been (R.F.29).

    Nav2 cannot plan into unknown space, so such a checkpoint would only block the patrol once under way.
    """
    if socket_events.latest_map is None:
        return "Pas encore de carte : les points de contrôle doivent être dans une zone explorée"
    for robot_id, checkpoints in robots.items():
        unexplored = unexplored_points(socket_events.latest_map, checkpoints)
        if unexplored:
            numbers = ", ".join(str(index + 1) for index in unexplored)
            return f"{robot_id} : point(s) de contrôle {numbers} dans une zone non explorée de la carte"
    return None


@api.route("/api/patrol/stop", methods=["POST"])
def stop_patrol() -> tuple[Response, int]:
    """Stop the robots given, or else every robot of the running patrol."""
    robot_ids = (request.get_json(silent=True) or {}).get("robots")
    if not robot_ids:
        patrol = mission_logger.latest_patrol()
        if patrol is None or not patrol["running"]:
            return jsonify(status=MissionStatus.ERROR, message="Aucune patrouille en cours"), MISSION_REFUSED_CODE
        robot_ids = patrol["robots"]
    robot_ids, robot_results, status_code = _send_to_robots(robot_client.stop_mission, robot_ids)
    logger.info("Patrol stop: %s", robot_results)
    status = MissionStatus.STOPPED if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=robot_results), status_code


# --- Config ---

_battery_threshold: float = DEFAULT_BATTERY_THRESHOLD


@api.route("/api/config/battery-threshold", methods=["GET", "PUT"])
def battery_threshold() -> ApiResponse:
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
    robot_ids, robot_results, status_code = _send_to_robots(
        lambda robot_id: robot_client.set_battery_threshold(robot_id, threshold), _requested_robots())
    logger.info("Battery threshold set to %.1f%%: %s", threshold, robot_results)
    status = MissionStatus.ERROR if status_code != OK_CODE else "ok"
    return jsonify(status=status, threshold=_battery_threshold, robots=robot_ids, results=robot_results), status_code


def _requested_robots() -> list[str] | None:
    return (request.get_json(silent=True) or {}).get("robots")


def _send_to_robots(
    command: Callable[[str], tuple[bool, str]],
    robot_ids: list[str] | None = None,
    skip: Callable[[str], bool] = lambda robot_id: False,
) -> tuple[list[str], dict[str, dict[str, Any]], int]:
    """Send the command to robot_ids (every robot if empty), except those skip() excludes."""
    target_ids = [robot_id for robot_id in (robot_ids or robot_client.robot_ids) if not skip(robot_id)]
    answers = ask_robots(command, target_ids)
    return target_ids, results(answers), _fleet_status_code(answers)


def _fleet_status_code(answers: dict[str, tuple[bool, str, bool]]) -> int:
    if not answers:
        return MISSION_REFUSED_CODE
    if any(accepted for accepted, _, _ in answers.values()):
        return OK_CODE
    if all(unavailable for _, _, unavailable in answers.values()):
        return ROBOT_UNAVAILABLE_CODE
    return MISSION_REFUSED_CODE


def _start_robots(
    robot_ids: list[str] | None,
) -> tuple[list[str], dict[str, dict[str, Any]], int, int | None]:
    """Start a mission on the robots and record it, whether the dashboard or a plan asked."""
    running = mission_logger.running_robots()
    if running:
        message = MISSION_ALREADY_RUNNING.format(robots=", ".join(sorted(running)))
        resolved_ids = robot_ids or robot_client.robot_ids
        return resolved_ids, {robot_id: {"accepted": False, "message": message} for robot_id in resolved_ids}, \
            MISSION_REFUSED_CODE, None
    requested_at = time.monotonic()
    resolved_ids, robot_results, status_code = _send_to_robots(
        lambda robot_id: robot_client.start_mission(robot_id, DEFAULT_ALGORITHM_ID), robot_ids)
    logger.info("Mission start: %s", robot_results)
    mission_id = None
    if status_code == OK_CODE:
        robot_client.clear_semantic_objects()
        emit_semantic_objects_update([])
        mission_id = mission_logger.start(
            [robot_id for robot_id, result in robot_results.items() if result["accepted"]], requested_at)
        emit_missions_update()
    return resolved_ids, robot_results, status_code, mission_id


@api.route("/api/mission/start", methods=["POST"])
def start_mission() -> tuple[Response, int]:
    robot_ids, robot_results, status_code, mission_id = _start_robots(_requested_robots())
    status = MissionStatus.MOVING if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, algorithmId=DEFAULT_ALGORITHM_ID,
                   results=robot_results, missionId=mission_id), status_code


@api.route("/api/mission/stop", methods=["POST"])
def stop_mission() -> tuple[Response, int]:
    # The operator's stop wins over a natural-language plan's next steps.
    command_executor.cancel()
    robot_ids, robot_results, status_code = _send_to_robots(
        robot_client.stop_mission, _requested_robots(), skip=robot_client.is_following_trajectory)

    logger.info("Mission stop: %s", robot_results)

    status = MissionStatus.STOPPED if status_code == OK_CODE else MissionStatus.ERROR
    return jsonify(status=status, robots=robot_ids, results=robot_results), status_code


# --- Natural-language commands (R.F.21) ---


# The robot actions a plan can hold; command_executor runs wait and open_page itself.
_COMMAND_ACTIONS = {
    CommandAction.START_MISSION: lambda robot_ids: _start_robots(robot_ids)[:3],
    CommandAction.STOP_MISSION: lambda robot_ids: _send_to_robots(robot_client.stop_mission, robot_ids),
    CommandAction.RETURN_TO_BASE: lambda robot_ids: _send_to_robots(robot_client.return_home, robot_ids),
    CommandAction.IDENTIFY: lambda robot_ids: _send_to_robots(robot_client.identify, robot_ids),
}


@api.route("/api/command/interpret", methods=["POST"])
def interpret_command() -> tuple[Response, int]:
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
def execute_command() -> tuple[Response, int]:
    # Checked again: the steps come back from the browser, not straight from the model.
    try:
        steps = CommandPlanSchema.model_validate(request.get_json(silent=True)).model_dump(mode="json")["steps"]
    except ValidationError as error:
        return jsonify(status=MissionStatus.ERROR, message=validation_message(error)), BAD_REQUEST_CODE
    if not command_executor.start(steps, _COMMAND_ACTIONS):
        return jsonify(status=MissionStatus.ERROR, message="Another plan is still running"), MISSION_REFUSED_CODE
    logger.info("Natural-language plan started: %s", [step["action"] for step in steps])
    return jsonify(status=CommandStatus.RUNNING, steps=len(steps)), ACCEPTED_CODE


@api.route("/api/semantic-objects", methods=["GET"])
def list_semantic_objects() -> Response:
    return jsonify(objects=robot_client.semantic_objects())
