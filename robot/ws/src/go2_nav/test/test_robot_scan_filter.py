import importlib.util
import math
import os

HERE = os.path.dirname(__file__)
_spec = importlib.util.spec_from_file_location(
    "robot_scan_filter",
    os.path.join(HERE, "..", "scripts", "robot_scan_filter.py"))
rsf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rsf)

# Four beams: ahead, left, behind, right.
QUARTER = math.pi / 2


def test_a_beam_ending_on_another_robot_reads_as_no_return():
    masked = rsf.mask_ranges([2.5, 2.0, 1.0, 3.0], 0.0, QUARTER, [(2.6, 0.0)], 0.7)
    assert masked == [math.inf, 2.0, 1.0, 3.0]


def test_a_wall_behind_the_other_robot_is_kept():
    assert rsf.mask_ranges([5.0], 0.0, QUARTER, [(2.5, 0.0)], 0.7) == [5.0]


def test_without_other_robots_the_scan_is_unchanged():
    assert rsf.mask_ranges([1.0, math.inf], 0.0, QUARTER, [], 0.7) == [1.0, math.inf]


def test_a_beam_crossing_another_robot_stops_at_its_safety_disc():
    # Ahead: a wall at 5 m behind a robot at 2 m, disc radius 0.5.
    painted = rsf.paint_ranges([5.0, 2.0], 0.0, QUARTER, [(2.0, 0.0)], 0.5, 0.45)
    assert painted == [1.5, 2.0]


def test_a_beam_with_no_return_still_sees_the_other_robot():
    painted = rsf.paint_ranges([math.inf], 0.0, QUARTER, [(2.0, 0.0)], 0.5, 0.45)
    assert painted == [1.5]


def test_inside_the_disc_the_obstacle_is_as_close_as_the_scan_allows():
    painted = rsf.paint_ranges([5.0], 0.0, QUARTER, [(0.2, 0.0)], 0.5, 0.45)
    assert painted == [0.45]


def test_a_robot_behind_the_beam_is_ignored():
    assert rsf.paint_ranges([5.0], 0.0, QUARTER, [(-2.0, 0.0)], 0.5, 0.45) == [5.0]
