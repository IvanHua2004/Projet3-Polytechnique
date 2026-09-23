"""Send Nav2 goals and watch that the robot stays upright while it drives.

Shared by go_to.py and map_world.py. The goal loop is the fiddly part -- cancel
on a fall, cancel on a timeout, decode a status code that means nothing on its
own -- so it lives in one place.
"""

import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


class Navigator(Node):
    """A Nav2 action client that gives up when the robot goes down."""

    def __init__(self, name="go2_navigator"):
        super().__init__(name)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.odom = None
        self.create_subscription(Odometry, "/odom/ground_truth", self._odom, 10)

    def _odom(self, msg):
        self.odom = msg

    def position(self):
        """Return the robot's (x, y), or None if no odometry has arrived."""
        if self.odom is None:
            return None
        point = self.odom.pose.pose.position
        return point.x, point.y

    def upright(self):
        """Report whether the robot is standing, or None if nothing is known."""
        if self.odom is None:
            return None
        return self.odom.pose.pose.position.z > 0.18

    def wait_until_settled(self, timeout=120.0):
        """CHAMP needs a moment after the controllers activate."""
        deadline = time.time() + timeout
        stable_since = None
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.upright():
                stable_since = stable_since or time.time()
                if time.time() - stable_since > 8.0:
                    return True
            else:
                stable_since = None
        return False

    def go(self, x, y, timeout):
        """Send one goal and report how it ended."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0
        self.client.wait_for_server()
        sent = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent)
        handle = sent.result()
        if not handle.accepted:
            return "rejected"
        result = handle.get_result_async()
        deadline = time.time() + timeout
        while rclpy.ok() and not result.done():
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.upright() is False:
                handle.cancel_goal_async()
                return "fell"
            if time.time() > deadline:
                handle.cancel_goal_async()
                return "timeout"
        return ("reached" if result.result().status == GoalStatus.STATUS_SUCCEEDED
                else f"failed ({result.result().result.error_code})")
