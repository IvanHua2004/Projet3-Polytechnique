#Socket.IO events the backend sends to the dashboard.

import logging

from flask_socketio import emit

from constants.geofence import RESEND_ATTEMPTS, RESEND_PERIOD_SEC
from constants.mission import DEBUG_LOG_PERIOD_SEC, DEBUG_LOGGER_NAME
from constants.robot_state import RobotState
from constants.safety_alert import ALERT_EVENT_PREFIX
from constants.server import (
    HEARTBEAT_PERIOD_SEC,
    MISSION_OFFLINE_TIMEOUT_SEC,
    OFFLINE_CHECK_PERIOD_SEC,
    POSITIONS_PERIOD_SEC,
)
from constants.slope import Slope
from constants.socket_event import SocketEvent
from constants.trajectory import TrajectoryStatus
from extensions import (
    alert_logger,
    geofence,
    mission_logger,
    obstacles,
    path_planner,
    robot_client,
    snapshot_store,
    socketio,
)
from robot_client import RobotUnavailable

from debug_log import describe
from map_image import map_update
from patrol_snapshots import snapshot_view, to_jpeg

logger = logging.getLogger(__name__)
# A logger of its own, so its line a second per robot can be silenced or filtered apart from the rest.
debug_logger = logging.getLogger(DEBUG_LOGGER_NAME)

latest_map = None


def emit_state_update(robot_id: str, state: RobotState) -> None:
    logger.debug("State update from %s: %s", robot_id, state)
    reason = robot_client.reason(robot_id) if state == RobotState.ERROR else ""
    details = {"reason": reason} if reason else {}
    if reason:
        logger.warning("Robot %s in maintenance: %s", robot_id, reason)
    if mission_logger.log(robot_id, state, robot_client.mission_distance(robot_id), **details):
        emit_missions_update()
    socketio.emit(SocketEvent.STATE_UPDATE, {"id": robot_id, "state": state, **details})


def emit_missions_update():
    socketio.emit(SocketEvent.MISSIONS_UPDATE)


def emit_safety_alert(robot_id, cause, distance, position=None):
    """A robot stopped itself: keep the alert, put it in the running mission's log, tell the dashboard."""
    logger.warning("Safety alert from %s: %s, %.2f m away, at %s", robot_id, cause, distance, position)
    alert = alert_logger.log(robot_id, cause, distance, position)
    details = {} if position is None else {"position": position}
    if mission_logger.log(robot_id, ALERT_EVENT_PREFIX + cause, **details):
        emit_missions_update()
    socketio.emit(SocketEvent.SAFETY_ALERT, alert)


def emit_map_update(grid):
    global latest_map
    path_planner.update_map(grid)
    latest_map = map_update(grid)
    mission_logger.update_map(latest_map)
    socketio.emit(SocketEvent.MAP_UPDATE, latest_map)


def forget_map() -> None:
    global latest_map
    latest_map = None
    path_planner.update_map(None)
    mission_logger.update_map(None)


@socketio.on("connect")
def send_current_state():
    """Updates are only sent on change, so a dashboard that (re)connects gets what is current."""
    for robot in robot_client.robots():
        emit(SocketEvent.STATE_UPDATE, {"id": robot["id"], "state": robot["state"]})
        emit(SocketEvent.BATTERY_UPDATE, {"id": robot["id"], "battery": robot["battery"]})
    if latest_map is not None:
        emit(SocketEvent.MAP_UPDATE, latest_map)
    emit(SocketEvent.OBSTACLES_UPDATE, list(obstacles.values()))
    emit(SocketEvent.SEMANTIC_OBJECTS_UPDATE, robot_client.semantic_objects())
    for trajectory in robot_client.trajectories():
        emit(SocketEvent.TRAJECTORY_UPDATE, trajectory)
    emit(SocketEvent.GEOFENCE_UPDATE, {"zone": geofence.zone})
    for robot_id, slope in robot_client.slopes().items():
        emit(SocketEvent.SLOPE_UPDATE, {"id": robot_id, "slope": slope})


def emit_geofence_update():
    socketio.emit(SocketEvent.GEOFENCE_UPDATE, {"zone": geofence.zone})


# Only a robot's newest resend keeps going.
_resends = {}


def resend_geofence(robot_id):
    """Out of the rosbridge callback, which would wait on its own answer."""
    _resends[robot_id] = _resends.get(robot_id, 0) + 1
    socketio.start_background_task(send_geofence, robot_id, _resends[robot_id])


def send_geofence(robot_id, resend=None):
    message = ""
    for attempt in range(RESEND_ATTEMPTS):
        if attempt:
            socketio.sleep(RESEND_PERIOD_SEC)
        if resend is not None and _resends.get(robot_id) != resend:
            return
        with geofence.lock:
            zone = geofence.zone
            try:
                accepted, message = robot_client.set_geofence(robot_id, zone)
            except RobotUnavailable as error:
                accepted, message = False, str(error)
        if accepted:
            logger.info("Safety zone %s sent again to %s: %s", zone, robot_id, message)
            return
    logger.warning("%s did not take the fleet's safety zone: %s", robot_id, message)


def emit_obstacles_update():
    placed = list(obstacles.values())
    mission_logger.update_obstacles(placed)
    socketio.emit(SocketEvent.OBSTACLES_UPDATE, placed)


def emit_semantic_objects_update(objects):
    mission_logger.update_semantic_objects(objects)
    socketio.emit(SocketEvent.SEMANTIC_OBJECTS_UPDATE, objects)


def emit_trajectory_update(trajectory):
    if (trajectory["status"] == TrajectoryStatus.BLOCKED and trajectory["patrol"]
            and mission_logger.log_blocked_patrol(trajectory["id"])):
        emit_missions_update()
    socketio.emit(SocketEvent.TRAJECTORY_UPDATE, trajectory)


def emit_patrol_snapshot(robot_id, message):
    """A patrolling robot photographed a checkpoint (R.F.29): keep the photo in its mission, show it."""
    jpeg = to_jpeg(message["image"]) if message.get("has_image") else None
    position = message.get("position") or {}
    stored = mission_logger.add_snapshot(
        robot_id, message.get("checkpoint", 0), message.get("checkpoint_count", 0), message.get("lap", 0),
        {"x": round(float(position.get("x", 0.0)), 2), "y": round(float(position.get("y", 0.0)), 2)},
        jpeg is not None)
    if stored is None:
        logger.warning("Snapshot from %s outside any patrol, dropped", robot_id)
        return
    mission_id, snapshot = stored
    if jpeg is not None:
        snapshot_store.save(mission_id, snapshot["id"], jpeg)
    else:
        logger.warning("Snapshot from %s at checkpoint %s without a picture", robot_id, snapshot["checkpoint"] + 1)
    socketio.emit(SocketEvent.PATROL_SNAPSHOT, snapshot_view(mission_id, snapshot))


def emit_slope_update(robot_id: str, slope: Slope) -> None:
    logger.info("Slope of %s: %s", robot_id, slope)
    socketio.emit(SocketEvent.SLOPE_UPDATE, {"id": robot_id, "slope": slope})


def emit_battery_update(robot_id, battery):
    logger.debug("Dashboard battery_update emitted for %s: %s", robot_id, battery)
    socketio.emit(SocketEvent.BATTERY_UPDATE, {"id": robot_id, "battery": battery})


def watch_for_offline_robots():
    """Background task: tell the dashboard when a robot stops sending robot_state."""
    while True:
        check_offline_robots()
        socketio.sleep(OFFLINE_CHECK_PERIOD_SEC)


def check_offline_robots():
    for robot_id in robot_client.mark_silent_robots_offline():
        emit_state_update(robot_id, RobotState.OFFLINE)
        emit_battery_update(robot_id, None)
    for robot_id in robot_client.robots_offline_for(MISSION_OFFLINE_TIMEOUT_SEC):
        if mission_logger.drop(robot_id, robot_client.mission_distance(robot_id)):
            logger.warning("%s has been offline for %.0fs, it leaves its mission", robot_id,
                           MISSION_OFFLINE_TIMEOUT_SEC)
            emit_missions_update()


def broadcast_robot_positions():
    while True:
        socketio.emit(SocketEvent.ROBOT_POSITIONS, robot_client.positions())
        socketio.sleep(POSITIONS_PERIOD_SEC)


def broadcast_ground_station_heartbeats():
    """Background task: periodically send heartbeats to all robots while ground station is alive."""
    while True:
        try:
            robot_client.send_heartbeats()
        except Exception as error:
            logger.debug("Error broadcasting ground station heartbeats: %s", error)
        socketio.sleep(HEARTBEAT_PERIOD_SEC)


def log_fleet_status():
    """Background task: the 1 Hz debug log (R.C.1), in the backend's output, its missions and live on the pages."""
    while True:
        try:
            reports = robot_client.status_reports()
            for report in reports:
                debug_logger.info(describe(report))
            saved = mission_logger.record_status(reports)
            if saved:
                socketio.emit(SocketEvent.DEBUG_LOG_UPDATE,
                              [{"missionId": mission_id, "samples": samples} for mission_id, samples in saved.items()])
        except Exception:
            # One bad round must not end the log for the rest of the backend's life.
            logger.exception("Debug log round failed")
        socketio.sleep(DEBUG_LOG_PERIOD_SEC)
