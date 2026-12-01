import base64
import io

from PIL import Image

from constants.map import (
    FREE_COLOR,
    JPG_BACKGROUND_COLOR,
    JPG_QUALITY,
    OCCUPIED_COLOR,
    OCCUPIED_THRESHOLD,
    PGM_FREE,
    PGM_OCCUPIED,
    PGM_UNKNOWN,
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


def saved_map_to_png(saved_map):
    """Return the saved map_update dict's raw PNG bytes."""
    return base64.b64decode(saved_map["image"].split(",", 1)[1])


def saved_map_to_jpg(saved_map):
    """Convert a saved map_update dict into JPEG bytes over a solid dark background."""
    foreground = Image.open(io.BytesIO(saved_map_to_png(saved_map))).convert("RGBA")
    background = Image.new("RGBA", foreground.size, (*JPG_BACKGROUND_COLOR, 255))
    composited = Image.alpha_composite(background, foreground).convert("RGB")
    buffer = io.BytesIO()
    composited.save(buffer, format="JPEG", quality=JPG_QUALITY)
    return buffer.getvalue()


def explored_area_m2(saved_map):
    """Return the area of the cells a map_update knows about, free or occupied."""
    png = saved_map_to_png(saved_map)
    # Through the alpha channel: optimising the PNG may have reordered its palette.
    alpha = Image.open(io.BytesIO(png)).convert("RGBA").getchannel("A")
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
