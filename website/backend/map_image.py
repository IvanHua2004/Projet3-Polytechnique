import base64
import io
import math

from PIL import Image, ImageDraw

from constants.map import (
    DEFAULT_OBSTACLE_OVERLAY_COLOR,
    DEFAULT_SEMANTIC_COLOR,
    FREE_COLOR,
    JPG_BACKGROUND_COLOR,
    JPG_QUALITY,
    MAX_SEMANTIC_RADIUS_PX,
    MIN_OBSTACLE_HALF_PX,
    MIN_SEMANTIC_RADIUS_PX,
    OCCUPIED_COLOR,
    OCCUPIED_THRESHOLD,
    OVERLAY_OUTLINE_COLOR,
    PGM_FREE,
    PGM_OCCUPIED,
    PGM_UNKNOWN,
    SEMANTIC_CATEGORY_COLORS,
    SEMANTIC_RADIUS_RATIO,
    UNKNOWN_COLOR,
    YAML_FREE_THRESH,
    YAML_OCCUPIED_THRESH,
)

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


def _world_to_pixel(saved_map: dict, x: float, y: float) -> tuple[float, float]:
    origin = saved_map["origin"]
    resolution = saved_map["resolution"]
    px = (x - origin["x"]) / resolution
    py = saved_map["height"] - (y - origin["y"]) / resolution
    return px, py


def _hex_to_rgba(color: str | None) -> tuple[int, int, int, int]:
    if isinstance(color, str) and len(color) == 7 and color.startswith("#"):
        try:
            return (int(color[1:3], 16), int(color[3:5], 16), int(color[5:7], 16), 255)
        except ValueError:
            pass
    return DEFAULT_OBSTACLE_OVERLAY_COLOR


def _draw_overlays(
    image: Image.Image,
    saved_map: dict,
    semantic_objects: list[dict] | None = None,
    obstacles: list[dict] | None = None,
) -> Image.Image:
    if not semantic_objects and not obstacles:
        return image
    canvas = image.copy()
    draw = ImageDraw.Draw(canvas, "RGBA")
    resolution = saved_map["resolution"]

    for obstacle in obstacles or []:
        px, py = _world_to_pixel(saved_map, obstacle["x"], obstacle["y"])
        half = max(MIN_OBSTACLE_HALF_PX, (obstacle.get("size", 0.0) / resolution) / 2.0)
        box = (px - half, py - half, px + half, py + half)
        fill = None if obstacle.get("model") else _hex_to_rgba(obstacle.get("color"))
        if obstacle.get("shape") == "cylinder":
            draw.ellipse(box, fill=fill, outline=OVERLAY_OUTLINE_COLOR, width=1)
        else:
            draw.rectangle(box, fill=fill, outline=OVERLAY_OUTLINE_COLOR, width=1)

    radius = max(
        MIN_SEMANTIC_RADIUS_PX,
        min(MAX_SEMANTIC_RADIUS_PX, min(canvas.width, canvas.height) * SEMANTIC_RADIUS_RATIO),
    )
    for obj in semantic_objects or []:
        px, py = _world_to_pixel(saved_map, obj["x"], obj["y"])
        color = SEMANTIC_CATEGORY_COLORS.get(obj.get("category"), DEFAULT_SEMANTIC_COLOR)
        box = (px - radius, py - radius, px + radius, py + radius)
        draw.ellipse(box, fill=color, outline=OVERLAY_OUTLINE_COLOR, width=1)

    return canvas


def saved_map_to_png(
    saved_map: dict,
    semantic_objects: list[dict] | None = None,
    obstacles: list[dict] | None = None,
) -> bytes:
    """Return PNG bytes for a saved map, with optional obstacle and semantic overlays."""
    raw_png = base64.b64decode(saved_map["image"].split(",", 1)[1])
    if not semantic_objects and not obstacles:
        return raw_png
    image = Image.open(io.BytesIO(raw_png)).convert("RGBA")
    annotated = _draw_overlays(image, saved_map, semantic_objects, obstacles)
    buffer = io.BytesIO()
    annotated.save(buffer, format="PNG", optimize=True)
    return buffer.getvalue()


def saved_map_to_jpg(
    saved_map: dict,
    semantic_objects: list[dict] | None = None,
    obstacles: list[dict] | None = None,
) -> bytes:
    """Convert a saved map into JPEG bytes over a solid dark background, with optional overlays."""
    foreground = Image.open(io.BytesIO(saved_map_to_png(saved_map, semantic_objects, obstacles))).convert("RGBA")
    background = Image.new("RGBA", foreground.size, (*JPG_BACKGROUND_COLOR, 255))
    composited = Image.alpha_composite(background, foreground).convert("RGB")
    buffer = io.BytesIO()
    composited.save(buffer, format="JPEG", quality=JPG_QUALITY)
    return buffer.getvalue()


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


def _pgm_pixel(pixel):
    red, green, blue, alpha = pixel
    if alpha == 0:
        return PGM_UNKNOWN
    if (red, green, blue) == OCCUPIED_COLOR[:3]:
        return PGM_OCCUPIED
    return PGM_FREE


def saved_map_to_pgm(saved_map):
    """Convert a saved map_update dict into binary PGM (P5) bytes."""
    image = Image.open(io.BytesIO(saved_map_to_png(saved_map))).convert("RGBA")
    header = f"P5\n{image.width} {image.height}\n255\n".encode("ascii")
    body = bytes(_pgm_pixel(pixel) for pixel in image.getdata())
    return header + body


def saved_map_to_yaml(saved_map, pgm_filename):
    """Return the ROS2 nav2_map_server YAML metadata matching a saved map."""
    origin = saved_map["origin"]
    return (
        f"image: {pgm_filename}\n"
        f"mode: trinary\n"
        f"resolution: {saved_map['resolution']}\n"
        f"origin: [{origin['x']}, {origin['y']}, 0]\n"
        f"negate: 0\n"
        f"occupied_thresh: {YAML_OCCUPIED_THRESH}\n"
        f"free_thresh: {YAML_FREE_THRESH}\n"
    )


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
