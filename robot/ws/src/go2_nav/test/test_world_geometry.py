"""Unit tests for the world reader go_to.py and map_world.py share.

The point of these is that a goal is refused for the right reason. Nav2 says
only "208" when it cannot plan, so if this module answers "walled off" when it
means "inside a crate" the message is worse than none at all.

Both modules under test are scripts rather than installed packages, so they are
loaded by path, the same way test_generate_world.py does it.
"""

import importlib.util
import os

import pytest

HERE = os.path.dirname(__file__)
ARENA = os.path.join(HERE, "..", "..", "go2_sim_world", "worlds", "arena.sdf")


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


wg = _load("world_geometry",
           os.path.join(HERE, "..", "scripts", "world_geometry.py"))
gw = _load("generate_world",
           os.path.join(HERE, "..", "..", "go2_sim_world", "scripts",
                        "generate_world.py"))

# Rasterising a world costs about a third of a second, so this is deliberately
# a short list. The generator's own suite covers layout variety.
SEEDS = (3, 42, 1234)


@pytest.fixture(scope="module")
def arena():
    """Return the hand-written world, which is still the default everywhere."""
    return wg.Floor(ARENA)


def _generated(tmp_path_factory, seed):
    sdf, _, _ = gw.generate(seed)
    path = tmp_path_factory.mktemp("worlds") / f"seed_{seed}.sdf"
    path.write_text(sdf)
    return wg.Floor(str(path))


@pytest.mark.parametrize("seed", SEEDS)
def test_suggested_points_are_reachable_and_clear(tmp_path_factory, seed):
    """Anything --suggest prints has to be somewhere Nav2 will actually go."""
    floor = _generated(tmp_path_factory, seed)
    points = floor.waypoints()
    assert len(points) >= 3
    for x, y in points:
        ok, reason = floor.status(x, y)
        assert ok, reason
        assert floor.obstructed(x, y, wg.WAYPOINT_CLEARANCE) is None


def test_arena_parses_and_is_fully_connected(arena):
    """arena.sdf is hand-written, so it exercises a different shape of file.

    It predates the generator and names its models differently, so this catches
    a reader that only ever worked on generated worlds.
    """
    assert len(arena.shapes) == 11
    assert arena.obstructed(0.0, 0.0, wg.ROBOT_RADIUS) is None

    seen = arena.reachable_from((0.0, 0.0))
    free = reachable = 0
    for ix in range(arena.nx):
        for iy in range(arena.ny):
            if not arena.grid[ix][iy]:
                free += 1
                reachable += seen[ix][iy]
    assert free > 0
    assert reachable == free


def test_a_point_inside_a_wall_is_named(arena):
    """The message has to identify the obstacle, not just refuse."""
    ok, reason = arena.status(-2.5, -3.0)
    assert not ok
    assert "wall_inner_1" in reason


def test_a_point_inside_a_pillar_is_named(arena):
    """Cylinders take the other branch of the reader, so check one too."""
    ok, reason = arena.status(3.5, -2.5)
    assert not ok
    assert "pillar_south_east" in reason


def test_a_point_outside_the_arena_says_so(arena):
    """Outside and walled off are different failures and read differently."""
    ok, reason = arena.status(50.0, 50.0)
    assert not ok
    assert "outside the world" in reason


def test_a_walled_off_point_says_so(tmp_path):
    """The distinction that matters: clear floor the robot cannot get to.

    Two full-height walls leave three pockets. The spawn is in the middle one,
    so a point in an outer pocket is open floor and still unreachable.
    """
    shapes = gw.exterior_walls() + [
        gw.Box("wall_inner_1", -2.0, 0.0, gw.WALL_THICKNESS,
               2 * gw.HALF_HEIGHT, gw.WALL_HEIGHT),
        gw.Box("wall_inner_2", 2.0, 0.0, gw.WALL_THICKNESS,
               2 * gw.HALF_HEIGHT, gw.WALL_HEIGHT),
    ]
    path = tmp_path / "sealed.sdf"
    path.write_text(gw.render(shapes, 0, 0.0))
    floor = wg.Floor(str(path))

    assert floor.obstructed(-4.0, 0.0, wg.ROBOT_RADIUS) is None
    ok, reason = floor.status(-4.0, 0.0, (0.0, 0.0))
    assert not ok
    assert "walled off" in reason

    # And the middle pocket, where the robot stands, is still fine.
    ok, _ = floor.status(0.0, 3.0, (0.0, 0.0))
    assert ok


def test_standing_close_to_a_wall_still_floods(arena):
    """A start inside the padding must not report the whole world unreachable.

    A robot merely near a wall rasterises as occupied, and flooding from there
    naively returns nothing, so every goal comes back "walled off".
    """
    # wall_north's inner face is at y = 5.0, so this is 0.2 m from it: clear of
    # the wall itself, well inside the padded footprint around it.
    near_wall = (0.0, 4.8)
    assert arena.obstructed(*near_wall) is None
    assert arena.obstructed(*near_wall, wg.ROBOT_RADIUS) is not None

    ok, reason = arena.status(0.0, 0.0, near_wall)
    assert ok, reason


def test_the_same_floor_is_not_reflooded(arena):
    """waypoints() and status() both flood; doing it twice is wasted work."""
    arena.reachable_from((0.0, 0.0))
    before = len(arena._reachable)
    arena.reachable_from((0.02, 0.02))
    assert len(arena._reachable) == before
