import os

from constants.trajectory import MAX_WAYPOINTS

START_PATROL_TYPE = "go2_msgs/srv/StartPatrol"
PATROL_SNAPSHOT_TOPIC = "patrol_snapshot"
PATROL_SNAPSHOT_TYPE = "go2_msgs/msg/PatrolSnapshot"
# A raw camera frame is about 1 MB: never queue more than one per robot in rosbridge.
SNAPSHOT_QUEUE_LENGTH = 1
# rosbridge subscribes best effort unless told otherwise, and a frame sent in many DDS fragments is then lost whole
# when one of them is: most snapshots never arrived. Volatile, so that no photo of an earlier patrol is replayed.
SNAPSHOT_QOS = {"reliability": "reliable", "durability": "volatile", "history": "keep_last", "depth": 1}

# R.F.29: a patrol is a loop, so it needs somewhere to go back from.
MIN_CHECKPOINTS = 2
MAX_CHECKPOINTS = MAX_WAYPOINTS

# Checkpoints the operator can load instead of clicking them on the map (R.F.29).
PATROL_CONFIG_PATH = os.environ.get("PATROL_CONFIG_PATH", "config/patrol.json")

SNAPSHOT_DIR = "data/snapshots"
SNAPSHOT_FORMAT = "JPEG"
SNAPSHOT_EXTENSION = ".jpg"
SNAPSHOT_MIMETYPE = "image/jpeg"
SNAPSHOT_JPEG_QUALITY = 85
