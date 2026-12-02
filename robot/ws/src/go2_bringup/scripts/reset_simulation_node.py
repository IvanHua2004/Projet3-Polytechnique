#!/usr/bin/env python3
"""Serve /reset_simulation, the dashboard's reset button."""

import os
import subprocess
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

RESET_SCRIPT = "/sim_reset.sh"
# For the answer to reach the dashboard before rosbridge is killed.
ANSWER_DELAY_SEC = 1


class ResetSimulationNode(Node):
    """Runs sim_reset.sh, which kills this node along with the rest of the launch."""

    def __init__(self):
        """Create the service."""
        super().__init__("reset_simulation_node")
        self._started = False
        self.create_service(Trigger, "/reset_simulation", self._on_reset)

    def _on_reset(self, _request, response):
        response.success, response.message = self._reset()
        self.get_logger().info(response.message)
        return response

    def _reset(self):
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
                ["bash", "-c", f"sleep {ANSWER_DELAY_SEC}; exec bash {RESET_SCRIPT} --random"],
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)
        self._started = True
        return True, "Réinitialisation lancée sur une nouvelle carte aléatoire"


def main():
    """Spin until the reset, or the end of the launch."""
    rclpy.init(args=sys.argv)
    try:
        rclpy.spin(ResetSimulationNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
