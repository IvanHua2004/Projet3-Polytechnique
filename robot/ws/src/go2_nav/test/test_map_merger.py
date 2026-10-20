import importlib.util
import math
import os

import numpy as np

HERE = os.path.dirname(__file__)
_spec = importlib.util.spec_from_file_location(
    "map_merger", os.path.join(HERE, "..", "scripts", "map_merger.py"))
merger = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(merger)

FREE = 0
OCCUPIED = 100
UNKNOWN = -1


def grid(rows, x=0.0, y=0.0, yaw=0.0):
    return merger.PlacedGrid(np.array(rows, dtype=np.int8), 1.0, x, y, yaw)


def test_a_single_map_comes_out_unchanged():
    merged = merger.merge_grids([grid([[FREE, OCCUPIED], [FREE, FREE]])], 1.0)
    assert merged.cells.tolist() == [[FREE, OCCUPIED], [FREE, FREE]]
    assert (merged.x, merged.y) == (0.0, 0.0)


def test_two_maps_side_by_side_are_joined():
    left = grid([[FREE]])
    right = grid([[OCCUPIED]], x=2.0)
    merged = merger.merge_grids([left, right], 1.0)
    assert merged.cells.tolist() == [[FREE, UNKNOWN, OCCUPIED]]


def test_a_wall_seen_by_one_robot_wins_over_free_space():
    merged = merger.merge_grids([grid([[FREE]]), grid([[OCCUPIED]])], 1.0)
    assert merged.cells.tolist() == [[OCCUPIED]]


def test_free_space_seen_by_one_robot_wins_over_unknown():
    merged = merger.merge_grids([grid([[UNKNOWN, FREE]]), grid([[FREE, UNKNOWN]])], 1.0)
    assert merged.cells.tolist() == [[FREE, FREE]]


def test_a_map_turned_a_quarter_turn_is_rotated():
    merged = merger.merge_grids([grid([[FREE, OCCUPIED]], yaw=math.pi / 2)], 1.0)
    assert merged.cells.tolist() == [[FREE], [OCCUPIED]]


def test_the_merged_map_starts_at_the_lowest_known_cell():
    merged = merger.merge_grids([grid([[FREE]], x=-3.0, y=2.0)], 1.0)
    assert (merged.x, merged.y) == (-3.0, 2.0)


def test_the_same_map_merged_twice_is_recognised():
    first = merger.merge_grids([grid([[FREE, OCCUPIED]])], 1.0)
    second = merger.merge_grids([grid([[FREE, OCCUPIED]])], 1.0)
    assert merger.same_grid(first, second)


def test_a_map_with_a_new_cell_is_different():
    before = merger.merge_grids([grid([[FREE, UNKNOWN]])], 1.0)
    after = merger.merge_grids([grid([[FREE, FREE]])], 1.0)
    assert not merger.same_grid(before, after)


def test_a_map_that_moved_is_different():
    before = merger.merge_grids([grid([[FREE]])], 1.0)
    after = merger.merge_grids([grid([[FREE]], x=1.0)], 1.0)
    assert not merger.same_grid(before, after)
    assert not merger.same_grid(before, None)


def test_nothing_is_published_before_any_cell_is_known():
    assert merger.merge_grids([grid([[UNKNOWN]])], 1.0) is None
    assert merger.merge_grids([], 1.0) is None
