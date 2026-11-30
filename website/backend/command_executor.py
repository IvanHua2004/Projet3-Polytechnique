"""Runs a confirmed natural-language plan, one step after the other (R.F.21).

One plan at a time. Each step is reported on command_progress with its index,
then the plan's outcome with step None. Stopping the mission cancels whatever
the plan had left to do.
"""

import logging
import threading

from constants.command import CommandAction, CommandStatus
from constants.http_status import OK_CODE
from constants.socket_event import SocketEvent
from extensions import socketio

logger = logging.getLogger(__name__)

_running = threading.Lock()
_cancelled = threading.Event()


def start(steps, actions):
    """Run the plan in the background; False if another plan is still running.

    actions maps each robot action to a function of the robot ids (None for every
    robot) that answers like api_routes._send_to_robots.
    """
    if not _running.acquire(blocking=False):
        return False
    _cancelled.clear()
    socketio.start_background_task(_run_then_release, steps, actions)
    return True


def cancel():
    _cancelled.set()


def run(steps, actions):
    """Run each step in order, until one fails or the plan is cancelled. Return the plan's outcome."""
    for index, step in enumerate(steps):
        if _cancelled.is_set():
            return _finish(CommandStatus.CANCELLED)
        _emit(index, CommandStatus.RUNNING)
        accepted, message = _run_step(step, actions)
        if _cancelled.is_set():
            _emit(index, CommandStatus.CANCELLED)
            return _finish(CommandStatus.CANCELLED)
        if not accepted:
            _emit(index, CommandStatus.FAILED, message)
            return _finish(CommandStatus.FAILED, message)
        _emit(index, CommandStatus.DONE, message)
    return _finish(CommandStatus.FINISHED)


def _run_then_release(steps, actions):
    try:
        run(steps, actions)
    finally:
        _running.release()


def _run_step(step, actions):
    if step["action"] == CommandAction.WAIT:
        # One second at a time, so that a cancel does not have to wait for the end.
        for _ in range(step["seconds"]):
            if _cancelled.is_set():
                break
            socketio.sleep(1)
        return True, ""
    if step["action"] == CommandAction.OPEN_PAGE:
        return True, ""  # The dashboard opens the page itself.
    _, results, status_code = actions[step["action"]](step["robots"] or None)
    return status_code == OK_CODE, "; ".join(f"{robot_id}: {result['message']}" for robot_id, result in results.items())


def _emit(index, status, message=""):
    socketio.emit(SocketEvent.COMMAND_PROGRESS, {"step": index, "status": status, "message": message})


def _finish(status, message=""):
    logger.info("Natural-language plan %s %s", status, message)
    _emit(None, status, message)
    return status
