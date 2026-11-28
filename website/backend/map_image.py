"""Occupancy grid to base64 PNG conversion helpers."""

import base64
import io
from collections.abc import Sequence
from typing import Any

from PIL import Image

from constants.map import FREE_COLOR, OCCUPIED_COLOR, OCCUPIED_THRESHOLD, UNKNOWN_COLOR

UNKNOWN_INDEX = 0
FREE_INDEX = 1
OCCUPIED_INDEX = 2
SIGNED_BYTE_MAX = 127
BYTE_MODULO = 256
BYTE_MASK = 0xFF


def _palette_index(value: int) -> int:
    if value < 0:
        return UNKNOWN_INDEX
    if value >= OCCUPIED_THRESHOLD:
        return OCCUPIED_INDEX
    return FREE_INDEX


PALETTE_INDEX_OF_BYTE: bytes = bytes(
    _palette_index(byte - BYTE_MODULO if byte > SIGNED_BYTE_MAX else byte) for byte in range(BYTE_MODULO)
)


def grid_to_png(width: int, height: int, cells: Sequence[int]) -> bytes:
    """Render an OccupancyGrid cell buffer into an RGBA-paletted PNG.

    Args:
        width: Grid width in cells.
        height: Grid height in cells.
        cells: Flat sequence of signed int8 occupancy values.

    Returns:
        Encoded PNG bytes flipped to match image coordinates.
    """
    indices = bytes(value & BYTE_MASK for value in cells).translate(PALETTE_INDEX_OF_BYTE)
    image = Image.frombytes("P", (width, height), indices)
    image.putpalette(
        [channel for color in (UNKNOWN_COLOR, FREE_COLOR, OCCUPIED_COLOR) for channel in color],
        rawmode="RGBA",
    )
    image = image.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    buffer = io.BytesIO()
    image.save(buffer, format="PNG", optimize=True)
    return buffer.getvalue()


def map_update(grid: dict[str, Any]) -> dict[str, Any]:
    """Convert a ROS OccupancyGrid dict into a dashboard map payload.

    Args:
        grid: Deserialized ROS nav_msgs/OccupancyGrid dictionary.

    Returns:
        Dictionary containing the base64 data URI and map metadata.
    """
    info = grid["info"]
    png = grid_to_png(info["width"], info["height"], grid["data"])
    return {
        "image": "data:image/png;base64," + base64.b64encode(png).decode("ascii"),
        "width": info["width"],
        "height": info["height"],
        "resolution": info["resolution"],
        "origin": {"x": info["origin"]["position"]["x"], "y": info["origin"]["position"]["y"]},
    }


def explored_area_m2(saved_map):
    """Return the area of the cells a map_update knows about, free or occupied."""
    png = base64.b64decode(saved_map["image"].split(",", 1)[1])
    # Through the alpha channel: optimising the PNG may have reordered its palette.
    alpha = Image.open(io.BytesIO(png)).convert("RGBA").getchannel("A")
    known_cells = alpha.width * alpha.height - alpha.histogram()[0]
    return known_cells * saved_map["resolution"] ** 2
