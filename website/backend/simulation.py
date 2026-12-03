import logging

import command_executor
from constants.simulation import SimulationWorld
from constants.socket_event import SocketEvent
from extensions import geofence, mission_logger, obstacles, robot_client, socketio
from socket_events import (
    emit_geofence_update,
    emit_missions_update,
    emit_obstacles_update,
    emit_semantic_objects_update,
    forget_map,
)

logger = logging.getLogger(__name__)

# A reset was accepted, and the old simulation's rosbridge has not closed yet.
_pending = False


def reset(world: SimulationWorld) -> tuple[bool, str]:
    """Ask for a new simulation on the world given."""
    global _pending
    # Before the call: the connection can drop as soon as the simulation has answered.
    first, _pending = not _pending, True
    accepted = False
    try:
        accepted, message = robot_client.reset_simulation(world)
    finally:
        # A second click, refused, leaves the first one's reset pending.
        if first and not accepted:
            _pending = False
    if accepted:
        command_executor.cancel()
        mission_logger.interrupt()
        emit_missions_update()
    return accepted, message


def on_disconnect() -> None:
    """Forget the old world, only now: until its rosbridge closes, it can still send its map and objects."""
    global _pending
    if not _pending:
        return
    _pending = False
    logger.info("Simulation reset: forgetting the old world")
    with geofence.lock:
        geofence.store(None)
    obstacles.clear()
    robot_client.clear_semantic_objects()
    robot_client.clear_trajectories()
    forget_map()
    emit_geofence_update()
    emit_obstacles_update()
    emit_semantic_objects_update([])
    socketio.emit(SocketEvent.SIMULATION_RESET)
