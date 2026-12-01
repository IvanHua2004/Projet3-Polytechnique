"""Unit tests for the random world generator.

These are the R.C.3 guarantees, checked without starting Gazebo: at least three
interior walls, every free cell reachable from the spawn, a world that parses,
and two successive generations that actually differ.

The generator is a script rather than an installed module, so it is loaded by
path. That keeps it runnable as `ros2 run go2_sim_world generate_world.py`
without a Python package around it.
"""

import importlib.util
import math
import os
from xml.etree import ElementTree

import pytest

SCRIPT = os.path.join(os.path.dirname(__file__), "..", "scripts",
                      "generate_world.py")
MODELS = os.path.join(os.path.dirname(__file__), "..", "models")


def _load():
    spec = importlib.util.spec_from_file_location("generate_world", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gw = _load()

SEEDS = (1, 2, 3, 7, 11, 42, 99, 1234)


def _shapes_from_sdf(sdf):
    """Rebuild the generator's own shape objects from a rendered world.

    Going through the SDF rather than the in-memory layout is the point: it
    checks what Gazebo will actually be handed, not what the generator meant.
    """
    root = ElementTree.fromstring(sdf)
    shapes = []
    for model in root.find("world").findall("model"):
        if model.get("name") == "ground_plane":
            continue
        pose = [float(v) for v in model.findtext("pose").split()]
        geometry = model.find(".//collision/geometry")
        if geometry.find("box") is not None:
            size = [float(v) for v in geometry.findtext("box/size").split()]
            shapes.append(gw.Box(model.get("name"), pose[0], pose[1],
                                 size[0], size[1], size[2], pose[5]))
        else:
            shapes.append(gw.Cylinder(
                model.get("name"), pose[0], pose[1],
                float(geometry.findtext("cylinder/radius")),
                float(geometry.findtext("cylinder/length"))))
    return shapes


def _occupied_cells(sdf):
    """Rasterise a world at the costmap resolution, returning occupied cells."""
    shapes = _shapes_from_sdf(sdf)
    cells = set()
    nx = int(2 * gw.HALF_WIDTH / gw.GRID_RESOLUTION)
    ny = int(2 * gw.HALF_HEIGHT / gw.GRID_RESOLUTION)
    for ix in range(nx):
        x = -gw.HALF_WIDTH + ix * gw.GRID_RESOLUTION
        for iy in range(ny):
            y = -gw.HALF_HEIGHT + iy * gw.GRID_RESOLUTION
            if any(s.hits(x, y, 0.0) for s in shapes):
                cells.add((ix, iy))
    return cells, nx * ny


@pytest.mark.parametrize("seed", SEEDS)
def test_generates_valid_xml(seed):
    """Every generated world must parse, including its header comment."""
    sdf, _, _ = gw.generate(seed)
    root = ElementTree.fromstring(sdf)
    assert root.tag == "sdf"
    assert root.find("world") is not None


@pytest.mark.parametrize("seed", SEEDS)
def test_has_at_least_three_interior_walls(seed):
    """R.C.3's headline constraint, excluding the four exterior bounds."""
    sdf, _, report = gw.generate(seed)
    root = ElementTree.fromstring(sdf)
    names = [m.get("name") for m in root.find("world").findall("model")]
    interior = [n for n in names if n.startswith("wall_inner_")]
    exterior = [n for n in names
                if n.startswith("wall_") and not n.startswith("wall_inner_")]
    assert len(interior) >= 3
    assert len(exterior) == 4
    assert report["interior_walls"] == len(interior)


@pytest.mark.parametrize("seed", SEEDS)
def test_every_free_cell_is_reachable(seed):
    """A world with a walled-off corner wastes an afternoon of planner debugging."""
    _, _, report = gw.generate(seed)
    assert report["reachable"] == pytest.approx(1.0)
    assert report["free_area"] >= gw.MIN_FREE_AREA


@pytest.mark.parametrize("seed", SEEDS)
def test_spawn_is_clear(seed):
    """The robot spawns at the origin and must not start inside a wall."""
    sdf, _, _ = gw.generate(seed)
    for shape in _shapes_from_sdf(sdf):
        assert not shape.hits(*gw.SPAWN, gw.MIN_SPAWN_CLEARANCE), shape.name


@pytest.mark.parametrize("seed", SEEDS)
def test_everything_is_static(seed):
    """A 15 kg robot pushes anything that is not, which invalidates R.F.5."""
    sdf, _, _ = gw.generate(seed)
    root = ElementTree.fromstring(sdf)
    for model in root.find("world").findall("model"):
        assert model.findtext("static") == "true", model.get("name")


@pytest.mark.parametrize("seed", SEEDS)
def test_obstacles_are_tall_enough_to_be_seen(seed):
    """Below the scan band an obstacle is solid but invisible to the lidar.

    pointcloud_to_laserscan keeps returns between 0.30 m and 0.75 m above
    base_footprint, so anything shorter is a trap rather than an obstacle.
    """
    sdf, _, _ = gw.generate(seed)
    root = ElementTree.fromstring(sdf)
    for model in root.find("world").findall("model"):
        if model.get("name") == "ground_plane":
            continue
        geometry = model.find(".//collision/geometry")
        if geometry.find("box") is not None:
            height = float(geometry.findtext("box/size").split()[2])
        else:
            height = float(geometry.findtext("cylinder/length"))
        assert height >= 0.8, model.get("name")


def test_successive_generations_differ():
    """R.C.3's other half, measured rather than asserted.

    A string comparison would pass on two identical worlds differing only by the
    seed in the header, so rasterise both instead. Measured pairs diverge by
    around 10%; 2% is already far more than a numerical wobble.
    """
    first, seed_a, _ = gw.generate()
    second, seed_b, _ = gw.generate()
    assert seed_a != seed_b

    cells_a, total = _occupied_cells(first)
    cells_b, _ = _occupied_cells(second)
    differing = len(cells_a ^ cells_b)
    assert differing / total > 0.02, (
        f"only {100 * differing / total:.1f}% of the arena differs between "
        f"seeds {seed_a} and {seed_b}")


def test_same_seed_gives_the_same_layout():
    """The reproducibility claim in the header has to hold geometrically."""
    first, _, _ = gw.generate(321)
    second, _, _ = gw.generate(321)
    assert _occupied_cells(first)[0] == _occupied_cells(second)[0]


@pytest.mark.parametrize("seed", SEEDS)
def test_declared_spawns_are_all_kept_clear(seed):
    """Every robot needs room, not just the one at the origin.

    Without declaring the second point, a robot at a fixed offset lands inside
    an obstacle in roughly a third of generated worlds.
    """
    spawns = [(0.0, 0.0), (2.5, 0.0), (-2.5, 1.5)]
    sdf, _, report = gw.generate(seed, spawns=spawns)
    assert report["spawns"] == spawns
    for shape in _shapes_from_sdf(sdf):
        for x, y in spawns:
            assert not shape.hits(x, y, gw.MIN_SPAWN_CLEARANCE), (
                f"{shape.name} crowds the spawn at ({x}, {y})")


@pytest.mark.parametrize("seed", SEEDS)
def test_obstacles_do_not_overlap_walls(seed):
    """A pillar buried in a wall is a wasted obstacle and reads as a bug."""
    sdf, _, _ = gw.generate(seed)
    shapes = _shapes_from_sdf(sdf)
    walls = [s for s in shapes if s.name.startswith("wall_inner_")]
    obstacles = [s for s in shapes if not s.name.startswith("wall_")]
    for obstacle in obstacles:
        for wall in walls:
            assert not gw._overlaps(obstacle, wall), (
                f"{obstacle.name} overlaps {wall.name}")


@pytest.mark.parametrize("seed", SEEDS)
def test_obstacles_stay_a_corridor_apart(seed):
    """Two obstacles must never pinch a gap the planner will refuse.

    evaluate() would accept such a pair, because the flood fill walks around
    the outside; the robot meets it only once Nav2 declines the route.
    """
    sdf, _, _ = gw.generate(seed)
    obstacles = [s for s in _shapes_from_sdf(sdf)
                 if not s.name.startswith("wall_")]
    for index, first in enumerate(obstacles):
        for second in obstacles[index + 1:]:
            # A hair under, because poses are written to three decimals.
            assert not gw._overlaps(first, second, gw.MIN_CORRIDOR - 0.002), (
                f"{first.name} and {second.name} are closer than "
                f"{gw.MIN_CORRIDOR} m apart")


@pytest.mark.parametrize("seed", SEEDS + (793676328,))
def test_walls_never_make_a_corridor_too_narrow_to_leave(seed):
    """Parallel walls stay MIN_WALL_SEPARATION apart, the outer ones included.

    At 0.9 m a robot that walked into a dead end could not plan its way out.
    """
    sdf, _, _ = gw.generate(seed)
    inner = [s for s in _shapes_from_sdf(sdf) if s.name.startswith("wall_inner")]
    gap = gw.MIN_WALL_SEPARATION - 0.002   # poses are written to three decimals
    for wall in inner:
        if wall.size_x > wall.size_y:   # runs east-west, beside north and south
            assert gw.HALF_HEIGHT - (abs(wall.y) + wall.size_y / 2) >= gap, wall.name
        else:
            assert gw.HALF_WIDTH - (abs(wall.x) + wall.size_x / 2) >= gap, wall.name
    for index, first in enumerate(inner):
        for second in inner[index + 1:]:
            assert not gw._overlaps(first, second, gap), (
                f"{first.name} and {second.name} are closer than "
                f"{gw.MIN_WALL_SEPARATION} m")


def test_rejects_fewer_than_three_walls():
    """The command line must not be able to undercut the requirement."""
    with pytest.raises(SystemExit):
        gw.main(["--interior-walls", "2", "--output", "/tmp/should_not_exist.sdf"])


def test_evaluate_rejects_a_sealed_pocket():
    """The validator has to actually catch an unreachable region.

    Walls the full height of the room on both sides of the spawn leave two
    pockets the robot can never cross between.
    """
    shapes = gw.exterior_walls() + [
        gw.Box("wall_inner_1", -2.0, 0.0, gw.WALL_THICKNESS,
               2 * gw.HALF_HEIGHT, gw.WALL_HEIGHT),
        gw.Box("wall_inner_2", 2.0, 0.0, gw.WALL_THICKNESS,
               2 * gw.HALF_HEIGHT, gw.WALL_HEIGHT),
    ]
    ok, reason, _, fraction = gw.evaluate(shapes, [gw.SPAWN])
    assert not ok
    assert fraction < 1.0
    assert "walled off" in reason


def _included_models(sdf):
    includes = ElementTree.fromstring(sdf).find("world").findall("include")
    return [include.findtext("uri").removeprefix("model://") for include in includes]


@pytest.mark.parametrize("seed", SEEDS)
def test_every_world_holds_one_object_of_interest_per_category(seed):
    """The semantic map needs one real Gazebo object of each category to find."""
    models = _included_models(gw.generate(seed)[0])
    for category, variants in gw.ARTIFACTS.items():
        found = [model for model in models if model in dict(variants)]
        assert len(found) == 1, (category, models)


@pytest.mark.parametrize("seed", SEEDS)
def test_every_world_holds_distractors(seed):
    """Look-alikes show whether the detector reads shapes or only colours."""
    models = _included_models(gw.generate(seed)[0])
    distractors = [model for model in models if model in dict(gw.DISTRACTORS)]
    assert len(distractors) == gw.DISTRACTOR_COUNT
    assert len(set(distractors)) == gw.DISTRACTOR_COUNT


def test_the_worlds_use_every_variant():
    """Over enough seeds each kind of cone, box and extinguisher shows up."""
    seen = set()
    for seed in range(40):
        seen.update(_included_models(gw.generate(seed)[0]))
    every = {model for variants in gw.ARTIFACTS.values() for model, _ in variants}
    assert every <= seen


def _collision_reach(model):
    """How far a model's collisions reach from its origin, on the floor."""
    path = os.path.join(MODELS, model, "model.sdf")
    reach = 0.0
    for collision in ElementTree.parse(path).getroot().iter("collision"):
        x, y = (float(value) for value in (collision.findtext("pose") or "0 0").split()[:2])
        geometry = collision.find("geometry")
        if geometry.find("box") is not None:
            size_x, size_y = (float(v) for v in geometry.findtext("box/size").split()[:2])
            reach = max(reach, math.hypot(abs(x) + size_x / 2, abs(y) + size_y / 2))
        elif geometry.find("cylinder") is not None:
            reach = max(reach, math.hypot(x, y) + float(geometry.findtext("cylinder/radius")))
        else:
            pytest.fail(f"{model}: world_geometry only reads box and cylinder collisions")
    return reach


@pytest.mark.parametrize(
    "model, radius",
    [pair for variants in gw.ARTIFACTS.values() for pair in variants] + list(gw.DISTRACTORS))
def test_each_model_is_kept_clear_of_its_whole_footprint(model, radius):
    """A radius smaller than the model would let walls and robots overlap it."""
    assert _collision_reach(model) <= radius + 1e-6


@pytest.mark.parametrize("seed", SEEDS)
def test_objects_of_interest_are_static(seed):
    """A trotting robot must not push the objects it is meant to map."""
    sdf, _, _ = gw.generate(seed)
    for include in ElementTree.fromstring(sdf).find("world").findall("include"):
        assert include.findtext("static") == "true", include.findtext("name")


def test_obstacles_are_grey_so_they_are_not_objects_of_interest():
    """A saturated obstacle would be reported as an object of interest."""
    for colour in gw.OBSTACLE_COLOURS:
        red, green, blue = (float(value) for value in colour.split())
        saturation = (max(red, green, blue) - min(red, green, blue)) / max(red, green, blue)
        assert saturation < 0.2, colour
