import base64
import io

from PIL import Image

from constants.map import FREE_COLOR, OCCUPIED_COLOR, PGM_FREE, PGM_OCCUPIED, PGM_UNKNOWN, UNKNOWN_COLOR
from map_image import grid_to_png, map_update, saved_map_to_jpg, saved_map_to_pgm, saved_map_to_png, saved_map_to_yaml

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


def pixels(png):
    image = Image.open(io.BytesIO(png)).convert("RGBA")
    return [[image.getpixel((column, row)) for column in range(image.width)]
            for row in range(image.height)]


def test_each_cell_gets_its_color():
    png = grid_to_png(3, 1, [UNKNOWN, FREE, OCCUPIED])
    assert pixels(png) == [[UNKNOWN_COLOR, FREE_COLOR, OCCUPIED_COLOR]]


def test_the_first_row_of_the_grid_is_the_bottom_of_the_image():
    png = grid_to_png(1, 2, [OCCUPIED, FREE])
    assert pixels(png) == [[FREE_COLOR], [OCCUPIED_COLOR]]


def test_a_likely_wall_is_drawn_as_a_wall_and_a_likely_free_cell_as_free():
    png = grid_to_png(2, 1, [70, 30])
    assert pixels(png) == [[OCCUPIED_COLOR, FREE_COLOR]]


def test_map_update_carries_the_image_and_where_to_place_it():
    grid = {
        "info": {
            "width": 2, "height": 1, "resolution": 0.05,
            "origin": {"position": {"x": -6.1, "y": -5.1, "z": 0.0}},
        },
        "data": [FREE, OCCUPIED],
    }

    update = map_update(grid)

    prefix = "data:image/png;base64,"
    assert update["image"].startswith(prefix)
    png = base64.b64decode(update["image"][len(prefix):])
    assert pixels(png) == [[FREE_COLOR, OCCUPIED_COLOR]]
    assert (update["width"], update["height"], update["resolution"]) == (2, 1, 0.05)
    assert update["origin"] == {"x": -6.1, "y": -5.1}


def test_saved_map_to_pgm_encodes_p5_grayscale_with_ros_trinary_values():
    saved = map_update({
        "info": {"width": 3, "height": 1, "resolution": 0.05, "origin": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}}},
        "data": [UNKNOWN, FREE, OCCUPIED],
    })

    pgm = saved_map_to_pgm(saved)
    header, body = pgm.split(b"\n255\n", 1)
    assert header == b"P5\n3 1"
    assert list(body) == [PGM_UNKNOWN, PGM_FREE, PGM_OCCUPIED]


def test_saved_map_to_yaml_formats_nav2_map_metadata():
    saved = map_update({
        "info": {"width": 2, "height": 1, "resolution": 0.05, "origin": {"position": {"x": -6.1, "y": -5.1, "z": 0.0}}},
        "data": [FREE, OCCUPIED],
    })

    yaml_text = saved_map_to_yaml(saved, "mission_1.pgm")
    assert "image: mission_1.pgm\n" in yaml_text
    assert "mode: trinary\n" in yaml_text
    assert "resolution: 0.05\n" in yaml_text
    assert "origin: [-6.1, -5.1, 0]\n" in yaml_text


def test_saved_map_to_png_decodes_the_stored_png_image():
    saved = map_update({
        "info": {"width": 3, "height": 1, "resolution": 0.05, "origin": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}}},
        "data": [UNKNOWN, FREE, OCCUPIED],
    })

    png = saved_map_to_png(saved)
    assert png.startswith(b"\x89PNG\r\n\x1a\n")
    assert pixels(png) == [[UNKNOWN_COLOR, FREE_COLOR, OCCUPIED_COLOR]]


def test_saved_map_to_jpg_encodes_a_valid_rgb_jpeg():
    saved = map_update({
        "info": {"width": 3, "height": 1, "resolution": 0.05, "origin": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}}},
        "data": [UNKNOWN, FREE, OCCUPIED],
    })

    jpg = saved_map_to_jpg(saved)
    assert jpg.startswith(b"\xff\xd8\xff")
    image = Image.open(io.BytesIO(jpg))
    assert image.format == "JPEG"
    assert image.mode == "RGB"
    assert image.size == (3, 1)
