"""Unit tests for camera-based semantic object detection and map projection."""

import math

from go2_bringup.semantic_detector import (
    SemanticTracker,
    classify_rgb,
    detect_blobs,
    estimate_range_from_scan,
    process_camera_frame,
    project_to_map,
)


def _make_image(width, height, fill=(140, 145, 150), rects=()):
    """Build a synthetic RGB8 image with optional colored rectangles."""
    buf = bytearray(fill * (width * height))
    for x0, y0, x1, y1, color in rects:
        for y in range(max(0, y0), min(height, y1)):
            for x in range(max(0, x0), min(width, x1)):
                idx = (y * width + x) * 3
                buf[idx : idx + 3] = bytes(color)
    return bytes(buf)


def test_classify_rgb_identifies_all_four_categories_and_ignores_walls():
    assert classify_rgb(230, 30, 30) == "hazard"
    assert classify_rgb(230, 140, 38) == "pillar"
    assert classify_rgb(38, 190, 76) == "medkit"
    assert classify_rgb(38, 102, 217) == "crate"
    assert classify_rgb(140, 148, 158) is None
    assert classify_rgb(20, 20, 20) is None


def test_detect_blobs_finds_multiple_objects_and_ignores_noise():
    img = _make_image(
        160,
        120,
        rects=[
            (20, 30, 60, 80, (230, 30, 30)),
            (100, 30, 140, 80, (38, 102, 217)),
            (5, 5, 7, 7, (38, 190, 76)),
        ],
    )
    blobs = detect_blobs(img, 160, 120, stride=4, min_pixels=10)
    categories = {b.category for b in blobs}
    assert categories == {"hazard", "crate"}


def test_estimate_range_and_project_to_map():
    ranges = [6.0] * 100
    for i in range(45, 55):
        ranges[i] = 2.5
    dist = estimate_range_from_scan(
        bearing=0.0,
        half_angle=0.15,
        ranges=ranges,
        angle_min=-math.pi / 2,
        angle_increment=math.pi / 100,
        range_min=0.1,
        range_max=10.0,
    )
    assert dist == 2.5
    mx, my = project_to_map(1.0, 2.0, 0.0, 0.0, dist)
    assert math.isclose(mx, 3.5, abs_tol=1e-6)
    assert math.isclose(my, 2.0, abs_tol=1e-6)


def test_process_camera_frame_confirms_after_min_observations():
    img = _make_image(160, 120, rects=[(60, 40, 100, 90, (38, 190, 76))])
    ranges = [3.0] * 100
    tracker = SemanticTracker("go2_1", merge_radius=1.0, min_observations=2)

    first = process_camera_frame(
        img, 160, 120, "rgb8", 0.0, 0.0, 0.0,
        ranges, -math.pi / 2, math.pi / 100, 0.1, 10.0, tracker,
    )
    assert first == []

    second = process_camera_frame(
        img, 160, 120, "rgb8", 0.0, 0.0, 0.0,
        ranges, -math.pi / 2, math.pi / 100, 0.1, 10.0, tracker,
    )
    assert len(second) == 1
    assert second[0].category == "medkit"
    assert math.isclose(second[0].x, 3.0, abs_tol=0.1)
    assert math.isclose(second[0].y, 0.0, abs_tol=0.2)
