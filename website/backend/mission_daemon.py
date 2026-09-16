# NOTE: mission_daemon is no longer used. Replaced by the socket.io bridge.
#
# import os
# import time
#
# import rclpy
# from geometry_msgs.msg import Twist
# from rclpy.node import Node
#
# MOVE_TRIGGER_FILE = "/tmp/mission_move_trigger"
# STOP_TRIGGER_FILE = "/tmp/mission_stop_trigger"
#
# POLL_INTERVAL_SEC = 0.02
# PUBLISH_INTERVAL_SEC = 0.1
# FORWARD_SPEED = 0.15
#
# STOP_BURST_COUNT = 5
# STOP_BURST_INTERVAL_SEC = 0.02
#
#
# class MissionDaemon(Node):
#     def __init__(self):
#         super().__init__("web_mission_daemon")
#         self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
#         self._move_seen = 0.0
#         self._stop_seen = 0.0
#         self._moving = False
#         self.create_timer(POLL_INTERVAL_SEC, self._poll_triggers)
#         self.create_timer(PUBLISH_INTERVAL_SEC, self._publish_tick)
#
#     def _poll_triggers(self):
#         move_mtime = self._mtime(MOVE_TRIGGER_FILE)
#         if move_mtime is not None and move_mtime > self._move_seen:
#             self._move_seen = move_mtime
#             self._moving = True
#
#         stop_mtime = self._mtime(STOP_TRIGGER_FILE)
#         if stop_mtime is not None and stop_mtime > self._stop_seen:
#             self._stop_seen = stop_mtime
#             self._moving = False
#             self._fire_stop_burst()
#
#     @staticmethod
#     def _mtime(path):
#         try:
#             return os.path.getmtime(path)
#         except OSError:
#             return None
#
#     def _publish_tick(self):
#         # Silent while no mission is active, so this never competes with
#         # teleop or anything else on /cmd_vel outside of a mission.
#         if not self._moving:
#             return
#         msg = Twist()
#         msg.linear.x = FORWARD_SPEED
#         self.publisher.publish(msg)
#
#     def _fire_stop_burst(self):
#         msg = Twist()
#         for _ in range(STOP_BURST_COUNT):
#             self.publisher.publish(msg)
#             time.sleep(STOP_BURST_INTERVAL_SEC)
#
#
# def main():
#     rclpy.init()
#     node = MissionDaemon()
#     try:
#         rclpy.spin(node)
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()
#
#
# if __name__ == "__main__":
#     main()
