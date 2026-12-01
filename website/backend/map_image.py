import base64
import io
import math

from PIL import Image

from constants.map import FREE_COLOR, OCCUPIED_COLOR, OCCUPIED_THRESHOLD, UNKNOWN_COLOR

UNKNOWN_INDEX = 0
FREE_INDEX = 1
OCCUPIED_INDEX = 2


def _palette_index(value):
    if value < 0:
        return UNKNOWN_INDEX
    if value >= OCCUPIED_THRESHOLD:
        return OCCUPIED_INDEX
    return FREE_INDEX


PALETTE_INDEX_OF_BYTE = bytes(
    _palette_index(byte - 256 if byte > 127 else byte) for byte in range(256))


def grid_to_png(width, height, cells):
    indices = bytes(value & 0xFF for value in cells).translate(PALETTE_INDEX_OF_BYTE)
    image = Image.frombytes("P", (width, height), indices)
    image.putpalette([channel for color in (UNKNOWN_COLOR, FREE_COLOR, OCCUPIED_COLOR)
                      for channel in color], rawmode="RGBA")
    image = image.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    buffer = io.BytesIO()
    image.save(buffer, format="PNG", optimize=True)
    return buffer.getvalue()


def map_update(grid):
    info = grid["info"]
    png = grid_to_png(info["width"], info["height"], grid["data"])
    return {
        "image": "data:image/png;base64," + base64.b64encode(png).decode("ascii"),
        "width": info["width"],
        "height": info["height"],
        "resolution": info["resolution"],
        "origin": {"x": info["origin"]["position"]["x"], "y": info["origin"]["position"]["y"]},
    }


def _known_cells(saved_map):
    """Return the map_update's alpha channel: zero on the cells it knows nothing about."""
    png = base64.b64decode(saved_map["image"].split(",", 1)[1])
    # Through the alpha channel: optimising the PNG may have reordered its palette.
    return Image.open(io.BytesIO(png)).convert("RGBA").getchannel("A")


def explored_area_m2(saved_map):
    """Return the area of the cells a map_update knows about, free or occupied."""
    alpha = _known_cells(saved_map)
    known_cells = alpha.width * alpha.height - alpha.histogram()[0]
    return known_cells * saved_map["resolution"] ** 2


def unexplored_points(saved_map, points):
    """Return the indices of the points, in the map plane, that are off the map or on a cell it knows nothing about."""
    alpha = _known_cells(saved_map)
    resolution, origin = saved_map["resolution"], saved_map["origin"]
    unexplored = []
    for index, point in enumerate(points):
        column = math.floor((point["x"] - origin["x"]) / resolution)
        row = math.floor((point["y"] - origin["y"]) / resolution)
        # The image is upside down from the grid: its first row is the map's last.
        inside = 0 <= column < alpha.width and 0 <= row < alpha.height
        if not inside or alpha.getpixel((column, alpha.height - 1 - row)) == 0:
            unexplored.append(index)
    return unexplored
