#!/usr/bin/env python3
"""Serve /reset_simulation, the dashboard's reset button."""

import os
import subprocess
import sys

from go2_msgs.srv import ResetSimulation
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

RESET_SCRIPT = "/sim_reset.sh"
# Each world the dashboard offers: the flag sim_reset.sh takes, and its name in
# the answer. An empty request keeps the reset a new random world, as it was.
WORLDS = {
    "": ("--random", "une nouvelle carte aléatoire"),
    "random": ("--random", "une nouvelle carte aléatoire"),
    "tunnels": ("--tunnels", "la carte des collines et du dénivelé"),
}
# For the answer to reach the dashboard before rosbridge is killed.
ANSWER_DELAY_SEC = 1


class ResetSimulationNode(Node):
    """Runs sim_reset.sh, which kills this node along with the rest of the launch."""

    def __init__(self):
        """Create the service."""
        super().__init__("reset_simulation_node")
        self._started = False
        self.create_service(ResetSimulation, "/reset_simulation", self._on_reset)

    def _on_reset(self, request, response):
        response.success, response.message = self._reset(request.world)
        self.get_logger().info(response.message)
        return response

    def _reset(self, world):
        if world not in WORLDS:
            return False, f"Carte inconnue : {world}"
        flag, name = WORLDS[world]
        if self._started:
            return False, "Une réinitialisation est déjà en cours"
        if not os.environ.get("SIM_SUPERVISED") or not os.path.exists(RESET_SCRIPT):
            return False, ("Conteneur de développement : relancez la simulation à la main, "
                           "ou démarrez le système complet avec docker compose up")
        # Its own session and a log file: it outlives this node and its output pipe.
        log_dir = os.environ.get("ROS_LOG_DIR", "/tmp")
        os.makedirs(log_dir, exist_ok=True)
        with open(os.path.join(log_dir, "sim_reset.log"), "w", encoding="utf-8") as log:
            subprocess.Popen(
                ["bash", "-c", f"sleep {ANSWER_DELAY_SEC}; exec bash {RESET_SCRIPT} {flag}"],
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)
        self._started = True
        return True, f"Réinitialisation lancée sur {name}"


def main():
    """Spin until the reset, or the end of the launch."""
    rclpy.init(args=sys.argv)
    try:
        rclpy.spin(ResetSimulationNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
