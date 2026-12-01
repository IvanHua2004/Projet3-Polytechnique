import logging
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor

from constants.robot_state import RobotState
from extensions import geofence, robot_client, socketio
from robot_client import RobotUnavailable, UnknownRobot
from socket_events import emit_geofence_update, emit_state_update, resend_geofence

logger = logging.getLogger(__name__)


def ask_robots(command: Callable[[str], tuple[bool, str]], robot_ids: list[str]) -> dict:
    """Send command to each robot at once; return {robot_id: (accepted, message, unavailable)}."""
    def send(robot_id):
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
