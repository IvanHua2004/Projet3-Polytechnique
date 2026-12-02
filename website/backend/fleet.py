import logging
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor

from constants.http_status import MISSION_REFUSED_CODE, OK_CODE, ROBOT_UNAVAILABLE_CODE
from constants.mission import DEFAULT_ALGORITHM_ID, MISSION_ALREADY_RUNNING
from constants.robot_state import RobotState
from extensions import geofence, mission_logger, robot_client, socketio
from robot_client import RobotUnavailable, UnknownRobot
from socket_events import (
    emit_geofence_update,
    emit_missions_update,
    emit_semantic_objects_update,
    emit_state_update,
    resend_geofence,
)

logger = logging.getLogger(__name__)


def ask_robots(command: Callable[[str], tuple[bool, str]], robot_ids: list[str]) -> dict:
    """Send command to each robot at once; return {robot_id: (accepted, message, unavailable)}."""
    def send(robot_id: str) -> tuple[bool, str, bool]:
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


def results(answers: dict) -> dict:
    return {robot_id: {"accepted": accepted, "message": message}
            for robot_id, (accepted, message, _) in answers.items()}


def status_code(answers: dict) -> int:
    if not answers:
        return MISSION_REFUSED_CODE
    if any(accepted for accepted, _, _ in answers.values()):
        return OK_CODE
    if all(unavailable for _, _, unavailable in answers.values()):
        return ROBOT_UNAVAILABLE_CODE
    return MISSION_REFUSED_CODE


def send_to_robots(
    command: Callable[[str], tuple[bool, str]],
    robot_ids: list[str] | None = None,
    skip: Callable[[str], bool] = lambda robot_id: False,
) -> tuple[list[str], dict, int]:
    """Send the command to robot_ids (every robot if empty), except those skip() excludes."""
    robot_ids = [robot_id for robot_id in (robot_ids or robot_client.robot_ids) if not skip(robot_id)]
    answers = ask_robots(command, robot_ids)
    return robot_ids, results(answers), status_code(answers)


def start_mission(robot_ids: list[str] | None) -> tuple[list[str], dict, int, int | None]:
    """Start a mission on the robots and record it, whether the dashboard or a plan asked."""
    running = mission_logger.running_robots()
    if running:
        message = MISSION_ALREADY_RUNNING.format(robots=", ".join(sorted(running)))
        robot_ids = robot_ids or robot_client.robot_ids
        refused = {robot_id: {"accepted": False, "message": message} for robot_id in robot_ids}
        return robot_ids, refused, MISSION_REFUSED_CODE, None
    requested_at = time.monotonic()
    robot_ids, robot_results, code = send_to_robots(
        lambda robot_id: robot_client.start_mission(robot_id, DEFAULT_ALGORITHM_ID), robot_ids)
    logger.info("Mission start: %s", robot_results)
    mission_id = None
    if code == OK_CODE:
        robot_client.clear_semantic_objects()
        emit_semantic_objects_update([])
        mission_id = mission_logger.start(
            [robot_id for robot_id, result in robot_results.items() if result["accepted"]], requested_at)
        emit_missions_update()
    return robot_ids, robot_results, code, mission_id


def share_geofence(answers: dict) -> None:
    # An online robot that missed the change will not come back online to get it.
    for robot_id, (accepted, _, _) in answers.items():
        if not accepted and robot_client.state(robot_id) != RobotState.OFFLINE:
            resend_geofence(robot_id)
    emit_geofence_update()


def remove_geofence() -> dict:
    with geofence.lock:
        geofence.store(None)
        answers = ask_robots(lambda robot_id: robot_client.set_geofence(robot_id, None), robot_client.robot_ids)
    share_geofence(answers)
    return answers


def return_home() -> tuple[list[str], dict]:
    if geofence.zone is not None:
        logger.info("Return to base: safety zone removed (%s)", results(remove_geofence()))
    robot_ids = [robot_id for robot_id in robot_client.robot_ids
                 if robot_client.state(robot_id) != RobotState.RETURNING]
    return robot_ids, ask_robots(robot_client.return_home, robot_ids)


def on_state(robot_id: str, state: RobotState) -> None:
    emit_state_update(robot_id, state)
    if state == RobotState.RETURNING:
        socketio.start_background_task(_follow_returning_robot, robot_id)


def _follow_returning_robot(robot_id: str) -> None:
    robot_ids, answers = return_home()
    if robot_ids:
        logger.info("%s returns to base, so does the fleet: %s", robot_id, results(answers))
