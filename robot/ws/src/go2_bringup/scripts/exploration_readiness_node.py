#!/usr/bin/env python3
"""Monitor multi-robot exploration setup and announce when all robots are ready."""

import sys

from controller_manager_msgs.srv import ListControllers
from go2_msgs.srv import StartExploration
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


class ExplorationReadinessNode(Node):
    """Monitors controllers, Nav2, and exploration services for all robots."""

    def __init__(self):
        """Initialise node and register per-robot readiness monitors."""
        super().__init__("exploration_readiness_node")
        self.declare_parameter("robot_ids", ["go2_1"])
        param_value = self.get_parameter("robot_ids").value
        if isinstance(param_value, (list, tuple)):
            self.robot_ids = list(param_value)
        elif isinstance(param_value, str):
            self.robot_ids = [r.strip() for r in param_value.split(",") if r.strip()]
        else:
            self.robot_ids = ["go2_1"]

        self._all_ready_announced = False
        self._robot_status = {}
        self._list_controllers_clients = {}
        self._nav_clients = {}
        self._exp_clients = {}
        self._odom_subs = {}
        self._pending_controller_requests = {}

        for robot_id in self.robot_ids:
            self._robot_status[robot_id] = {
                "odom": False,
                "controller": False,
                "nav2": False,
                "exploration": False,
                "ready": False,
            }

            list_cm_service = f"/{robot_id}/controller_manager/list_controllers"
            self._list_controllers_clients[robot_id] = self.create_client(
                ListControllers, list_cm_service
            )

            self._nav_clients[robot_id] = ActionClient(
                self, NavigateToPose, f"/{robot_id}/navigate_to_pose"
            )

            self._exp_clients[robot_id] = self.create_client(
                StartExploration, f"{robot_id}/exploration/start"
            )

            def _create_odom_cb(rid):
                def _cb(msg):
                    self._on_odom(rid, msg)
                return _cb

            self._odom_subs[robot_id] = self.create_subscription(
                Odometry, f"{robot_id}/odom", _create_odom_cb(robot_id), 10
            )

        self.get_logger().info(
            f"Waiting for exploration setup: {', '.join(self.robot_ids)}"
        )
        self._check_timer = self.create_wall_timer(1.0, self._check_readiness)

    def _on_odom(self, robot_id, _msg):
        status = self._robot_status.get(robot_id)
        if status and not status["odom"]:
            status["odom"] = True
            self.get_logger().info(f"[{robot_id}] Odometry active.")

    def _check_readiness(self):
        if self._all_ready_announced:
            return

        for robot_id in self.robot_ids:
            status = self._robot_status[robot_id]
            if status["ready"]:
                continue

            if not status["exploration"] and self._exp_clients[robot_id].service_is_ready():
                status["exploration"] = True
                self.get_logger().info(f"[{robot_id}] Exploration service ready.")

            nav_ready = self._nav_clients[robot_id].wait_for_server(timeout_sec=0.0)
            if not status["nav2"] and nav_ready:
                status["nav2"] = True
                self.get_logger().info(f"[{robot_id}] Nav2 navigate_to_pose ready.")

            if not status["controller"]:
                client = self._list_controllers_clients[robot_id]
                if client.service_is_ready() and not self._pending_controller_requests.get(
                    robot_id, False
                ):
                    self._pending_controller_requests[robot_id] = True
                    request = ListControllers.Request()
                    future = client.call_async(request)

                    def _make_cm_cb(rid):
                        def _cm_cb(f):
                            self._on_list_controllers(rid, f)
                        return _cm_cb

                    future.add_done_callback(_make_cm_cb(robot_id))

            if (
                status["odom"]
                and status["controller"]
                and status["nav2"]
                and status["exploration"]
            ):
                status["ready"] = True
                self.get_logger().info(f"[{robot_id}] Setup complete and ready to explore.")

        if all(self._robot_status[rid]["ready"] for rid in self.robot_ids):
            self._announce_all_ready()

    def _on_list_controllers(self, robot_id, future):
        self._pending_controller_requests[robot_id] = False
        try:
            response = future.result()
            active_controllers = [
                c.name for c in response.controller if c.state == "active"
            ]
            if "joint_group_effort_controller" in active_controllers:
                self._robot_status[robot_id]["controller"] = True
                self.get_logger().info(
                    f"[{robot_id}] joint_group_effort_controller is active."
                )
        except Exception as error:
            self.get_logger().debug(
                f"[{robot_id}] Error listing controllers: {error}"
            )

    def _announce_all_ready(self):
        self._all_ready_announced = True
        if self._check_timer is not None:
            self._check_timer.cancel()

        use_color = sys.stdout.isatty()
        green = "\033[1;32m" if use_color else ""
        reset = "\033[0m" if use_color else ""

        banner = (
            f"\n{green}"
            "================================================================================\n"
            "                         ALL SET: READY TO EXPLORE!                             \n"
            "================================================================================"
            f"{reset}\n"
        )
        print(banner, flush=True)
        self.get_logger().info("All robots are ready. All set, ready to explore!")


def main(args=None):
    """Run exploration readiness node."""
    rclpy.init(args=args)
    node = ExplorationReadinessNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
