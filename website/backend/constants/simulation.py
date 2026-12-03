from enum import StrEnum

RESET_SIMULATION_SERVICE = "/reset_simulation"
RESET_SIMULATION_TYPE = "go2_msgs/srv/ResetSimulation"


class SimulationWorld(StrEnum):
    """The worlds a reset can relaunch on: a new random one (R.C.3), or the course's hills and drop."""

    RANDOM = "random"
    TUNNELS = "tunnels"
