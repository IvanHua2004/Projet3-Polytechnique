"""The photos patrolling robots take at their checkpoints (R.F.29), kept as JPEG files, one folder per mission.

Their details (robot, checkpoint, lap, time) are in the mission's document, see MissionLogger.add_snapshot: a
file is only the picture, named after the snapshot's id in its mission.
"""

import base64
import binascii
import io
import logging
import os

from PIL import Image

from constants.patrol import SNAPSHOT_DIR, SNAPSHOT_EXTENSION, SNAPSHOT_FORMAT, SNAPSHOT_JPEG_QUALITY

logger = logging.getLogger(__name__)

# sensor_msgs/Image encodings Gazebo's cameras use: the Pillow mode to build and how the bytes are laid out.
_MODES = {
    "rgb8": ("RGB", "RGB"),
    "bgr8": ("RGB", "BGR"),
    "rgba8": ("RGBA", "RGBA"),
    "bgra8": ("RGBA", "BGRA"),
    "mono8": ("L", "L"),
}


def to_jpeg(image):
    """Return a sensor_msgs/Image, as rosbridge sends it, as JPEG bytes; None if it cannot be read."""
    modes = _MODES.get(image.get("encoding"))
    if modes is None:
        logger.warning("Snapshot in an unsupported encoding: %s", image.get("encoding"))
        return None
    mode, raw_mode = modes
    data = image.get("data") or ""
    try:
        # rosbridge sends uint8[] as base64.
        raw = base64.b64decode(data) if isinstance(data, str) else bytes(data)
        picture = Image.frombytes(mode, (image["width"], image["height"]), raw, "raw", raw_mode, image["step"])
    except (KeyError, ValueError, TypeError, binascii.Error) as error:
        logger.warning("Unreadable snapshot: %s", error)
        return None
    buffer = io.BytesIO()
    picture.convert("RGB" if mode == "RGBA" else mode).save(
        buffer, format=SNAPSHOT_FORMAT, quality=SNAPSHOT_JPEG_QUALITY)
    return buffer.getvalue()


def image_url(mission_id, snapshot_id):
    return f"/api/missions/{mission_id}/snapshots/{snapshot_id}/image"


def snapshot_view(mission_id, snapshot):
    """A stored snapshot as the dashboard gets it: with its mission, and where to fetch its picture."""
    return {**snapshot, "missionId": mission_id,
            "image": image_url(mission_id, snapshot["id"]) if snapshot["hasImage"] else None}


class SnapshotStore:

    def __init__(self, directory=SNAPSHOT_DIR):
        self._directory = directory

    def save(self, mission_id, snapshot_id, jpeg):
        folder = os.path.join(self._directory, str(mission_id))
        os.makedirs(folder, exist_ok=True)
        with open(self._file(mission_id, snapshot_id), "wb") as file:
            file.write(jpeg)

    def path(self, mission_id, snapshot_id):
        """Return the absolute path of a snapshot's picture, or None when there is none."""
        path = os.path.abspath(self._file(mission_id, snapshot_id))
        return path if os.path.isfile(path) else None

    def _file(self, mission_id, snapshot_id):
        return os.path.join(self._directory, str(int(mission_id)), f"{int(snapshot_id)}{SNAPSHOT_EXTENSION}")
