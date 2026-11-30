#!/usr/bin/env python3
"""Generate a random bounded Gazebo world for the Go2 simulation."""

import argparse
from collections import deque
import functools
import math
import os
import random
import sys
from xml.etree import ElementTree

HALF_WIDTH = 6.0
HALF_HEIGHT = 5.0

WALL_THICKNESS = 0.3
WALL_HEIGHT = 1.5

ROBOT_RADIUS = 0.35
GRID_RESOLUTION = 0.05

MIN_CORRIDOR = 1.2


MIN_WALL_SEPARATION = 1.1

WALL_MARGIN = MIN_WALL_SEPARATION + WALL_THICKNESS / 2

SPAWN = (0.0, 0.0)
MIN_SPAWN_CLEARANCE = 1.5

MIN_FREE_AREA = 60.0

MAX_ATTEMPTS = 200

WALL_COLOUR = "0.55 0.58 0.62"
OBSTACLE_COLOURS = (
    "0.45 0.47 0.50",
    "0.62 0.60 0.57",
    "0.38 0.40 0.43",
)

# The objects of interest the semantic map has to find, one per category in
# each world, its model drawn at random. Each model's radius is the disc kept
# clear around it, from its collision footprint (test_generate_world checks it).
ARTIFACTS = {
    "hazard": (("fire_extinguisher", 0.15), ("fire_extinguisher_large", 0.2)),
    "pillar": (("construction_cone", 0.36), ("construction_cone_small", 0.26)),
    "crate": (("cardboard_box", 0.65), ("cardboard_box_cube", 0.36),
              ("cardboard_box_tall", 0.4)),
}
# Look-alikes the semantic map must not report: the colours of the objects of
# interest on other shapes, to show the detector reads more than colour.
DISTRACTORS = (
    ("chair_wood", 0.32),
    ("chair_red", 0.32),
    ("traffic_barrel", 0.3),
    ("trash_bin", 0.25),
)
DISTRACTOR_COUNT = 2
ARTIFACT_WALL_GAP = 0.3


class Box:
    """An axis-aligned-in-its-own-frame box, optionally yawed."""

    def __init__(self, name, x, y, size_x, size_y, size_z, yaw=0.0, colour=None):
        self.name = name
        self.x = x
        self.y = y
        self.size_x = size_x
        self.size_y = size_y
        self.size_z = size_z
        self.yaw = yaw
        self.colour = colour or WALL_COLOUR

    def hits(self, px, py, pad):
        """Report whether (px, py) lies within pad metres of this box."""
        dx, dy = px - self.x, py - self.y
        lx = dx * math.cos(-self.yaw) - dy * math.sin(-self.yaw)
        ly = dx * math.sin(-self.yaw) + dy * math.cos(-self.yaw)
        return (abs(lx) <= self.size_x / 2 + pad
                and abs(ly) <= self.size_y / 2 + pad)

    def to_sdf(self):
        """Render this box as an SDF model."""
        size = f"{self.size_x} {self.size_y} {self.size_z}"
        return _model_sdf(self.name, self.x, self.y, self.size_z / 2, self.yaw,
                          f"<box>\n              <size>{size}</size>\n            </box>",
                          self.colour)


class Cylinder:
    """An upright cylinder."""

    def __init__(self, name, x, y, radius, length, colour=None):
        self.name = name
        self.x = x
        self.y = y
        self.radius = radius
        self.length = length
        self.colour = colour or OBSTACLE_COLOURS[0]

    def hits(self, px, py, pad):
        """Report whether (px, py) lies within pad metres of this cylinder."""
        return math.hypot(px - self.x, py - self.y) <= self.radius + pad

    def to_sdf(self):
        """Render this cylinder as an SDF model."""
        geometry = (f"<cylinder>\n"
                    f"              <radius>{self.radius}</radius>\n"
                    f"              <length>{self.length}</length>\n"
                    f"            </cylinder>")
        return _model_sdf(self.name, self.x, self.y, self.length / 2, 0.0,
                          geometry, self.colour)


class Artifact(Cylinder):
    """A Gazebo model of an object of interest, kept clear as a disc."""

    def __init__(self, name, x, y, model, radius, yaw):
        super().__init__(name, x, y, radius, 0.0)
        self.model = model
        self.yaw = yaw

    def to_sdf(self):
        """Render this object as an include of its model."""
        return f"""    <include>
      <uri>model://{self.model}</uri>
      <name>{self.name}</name>
      <pose>{self.x:.3f} {self.y:.3f} 0 0 0 {self.yaw:.4f}</pose>
      <static>true</static>
    </include>
"""


def _model_sdf(name, x, y, z, yaw, geometry, colour):
    """Wrap a geometry block in a static SDF model."""
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            {geometry}
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            {geometry}
          </geometry>
          <material>
            <ambient>{colour} 1</ambient>
            <diffuse>{colour} 1</diffuse>
            <specular>0.2 0.2 0.2 1</specular>
          </material>
        </visual>
      </link>
    </model>
"""


def exterior_walls():
    """Build the four bounding walls, which every layout shares."""
    half = WALL_THICKNESS / 2
    span_x = 2 * HALF_WIDTH + 2 * WALL_THICKNESS
    return [
        Box("wall_north", 0.0, HALF_HEIGHT + half, span_x, WALL_THICKNESS, WALL_HEIGHT),
        Box("wall_south", 0.0, -HALF_HEIGHT - half, span_x, WALL_THICKNESS, WALL_HEIGHT),
        Box("wall_east", HALF_WIDTH + half, 0.0, WALL_THICKNESS, 2 * HALF_HEIGHT,
            WALL_HEIGHT),
        Box("wall_west", -HALF_WIDTH - half, 0.0, WALL_THICKNESS, 2 * HALF_HEIGHT,
            WALL_HEIGHT),
    ]


def _clears_spawns(shape, spawns):
    """Report whether a shape leaves every robot room to stand up."""
    return not any(shape.hits(x, y, MIN_SPAWN_CLEARANCE) for x, y in spawns)


def _draw(make, spawns, keep_clear=()):
    """Draw shapes from make() until one clears the spawns and everything placed.

    keep_clear is a sequence of (shapes, separation) pairs, because the callers
    want different margins against different things: a crate may sit against a
    wall, but not within a corridor width of another crate.

    Checking per shape rather than rejecting the finished layout took the median
    attempt count from 20 to single digits: over 40 seeds, 86% of whole-layout
    rejections were one wall or crate landing on the robot.
    """
    for _ in range(100):
        shape = make()
        if not _clears_spawns(shape, spawns):
            continue
        if any(_overlaps(shape, other, separation)
               for others, separation in keep_clear for other in others):
            continue
        return shape
    return None


def _overlaps(shape, other, pad=0.0):
    """Report whether two shapes intersect, by sampling one of them.

    Exact box-box and box-circle intersection is more code than this needs; the
    shapes are metres across.
    """
    if isinstance(shape, Cylinder):
        points = [(shape.x + shape.radius * math.cos(a),
                   shape.y + shape.radius * math.sin(a))
                  for a in (i * math.pi / 8 for i in range(16))]
        points.append((shape.x, shape.y))
    else:
        points = [(shape.x, shape.y)]
        for sx in (-0.5, 0.0, 0.5):
            for sy in (-0.5, 0.0, 0.5):
                lx, ly = sx * shape.size_x, sy * shape.size_y
                points.append((
                    shape.x + lx * math.cos(shape.yaw) - ly * math.sin(shape.yaw),
                    shape.y + lx * math.sin(shape.yaw) + ly * math.cos(shape.yaw)))
    return any(other.hits(px, py, pad) for px, py in points)


def random_interior_walls(rng, count, spawns):
    """Place count interior walls, each anchored to one of the four sides.

    Anchoring makes a layout read as rooms rather than free-floating slabs. The
    free end stops short of the far side so a way through always exists, but
    connectivity is still checked afterwards: two walls can close a pocket that
    neither closes alone.
    """
    walls = []
    for index in range(count):
        def make(index=index):
            side = rng.choice(("north", "south", "east", "west"))
            if side in ("north", "south"):
                length = rng.uniform(2.5, 2 * HALF_HEIGHT - MIN_CORRIDOR - 0.5)
                x = rng.uniform(-HALF_WIDTH + WALL_MARGIN, HALF_WIDTH - WALL_MARGIN)
                y = (HALF_HEIGHT - length / 2 if side == "north"
                     else -HALF_HEIGHT + length / 2)
                return Box(f"wall_inner_{index + 1}", x, y,
                           WALL_THICKNESS, length, WALL_HEIGHT)
            length = rng.uniform(2.5, 2 * HALF_WIDTH - MIN_CORRIDOR - 0.5)
            y = rng.uniform(-HALF_HEIGHT + WALL_MARGIN, HALF_HEIGHT - WALL_MARGIN)
            x = (HALF_WIDTH - length / 2 if side == "east"
                 else -HALF_WIDTH + length / 2)
            return Box(f"wall_inner_{index + 1}", x, y,
                       length, WALL_THICKNESS, WALL_HEIGHT)

        wall = _draw(make, spawns, keep_clear=[(walls, MIN_WALL_SEPARATION)])
        if wall is None:
            return None
        walls.append(wall)
    return walls


def random_obstacles(rng, count, spawns, walls=()):
    """Scatter free-standing boxes and cylinders, clear of the walls."""
    obstacles = []
    for index in range(count):
        def make(index=index):
            x = rng.uniform(-HALF_WIDTH + 1.0, HALF_WIDTH - 1.0)
            y = rng.uniform(-HALF_HEIGHT + 1.0, HALF_HEIGHT - 1.0)
            colour = OBSTACLE_COLOURS[index % len(OBSTACLE_COLOURS)]
            if rng.random() < 0.5:
                return Cylinder(f"pillar_{index + 1}", x, y,
                                rng.uniform(0.25, 0.45),
                                rng.uniform(1.0, 1.4), colour)
            side = rng.uniform(0.5, 0.9)
            return Box(f"crate_{index + 1}", x, y, side, side,
                       rng.uniform(1.0, 1.3), rng.uniform(0.0, math.pi / 2), colour)

        obstacle = _draw(make, spawns,
                         keep_clear=[(walls, 0.0), (obstacles, MIN_CORRIDOR)])
        if obstacle is None:
            return None
        obstacles.append(obstacle)
    return obstacles


def _random_model(rng, name, model, radius):
    """Place a model anywhere in the arena, turned at random."""
    x = rng.uniform(-HALF_WIDTH + 1.0, HALF_WIDTH - 1.0)
    y = rng.uniform(-HALF_HEIGHT + 1.0, HALF_HEIGHT - 1.0)
    return Artifact(name, x, y, model, radius, rng.uniform(0.0, 2 * math.pi))


def random_artifacts(rng, spawns, walls=(), obstacles=()):
    """Place one object of interest per category and a few distractors.

    Each is kept clear of the walls, the obstacles and the others, so a robot
    can walk around it and the camera sees it whole.
    """
    choices = [rng.choice(models) for models in ARTIFACTS.values()]
    choices += rng.sample(DISTRACTORS, DISTRACTOR_COUNT)
    artifacts = []
    for model, radius in choices:
        make = functools.partial(_random_model, rng, model, model, radius)
        artifact = _draw(make, spawns, keep_clear=[
            (walls, ARTIFACT_WALL_GAP), (obstacles, MIN_CORRIDOR), (artifacts, MIN_CORRIDOR)])
        if artifact is None:
            return None
        artifacts.append(artifact)
    return artifacts


def evaluate(shapes, spawns):
    """Rasterise a layout and report whether a robot could use all of it.

    Returns (ok, reason, free_area_m2, reachable_fraction).
    """
    nx = int(2 * HALF_WIDTH / GRID_RESOLUTION)
    ny = int(2 * HALF_HEIGHT / GRID_RESOLUTION)

    def blocked(ix, iy, pad):
        px = -HALF_WIDTH + ix * GRID_RESOLUTION
        py = -HALF_HEIGHT + iy * GRID_RESOLUTION
        return any(s.hits(px, py, pad) for s in shapes)

    grid = [[blocked(ix, iy, ROBOT_RADIUS) for iy in range(ny)] for ix in range(nx)]

    starts = []
    for sx, sy in spawns:
        ix = int((sx + HALF_WIDTH) / GRID_RESOLUTION)
        iy = int((sy + HALF_HEIGHT) / GRID_RESOLUTION)
        if not (0 <= ix < nx and 0 <= iy < ny) or grid[ix][iy]:
            return False, f"spawn ({sx}, {sy}) is inside an obstacle", 0.0, 0.0
        if any(s.hits(sx, sy, MIN_SPAWN_CLEARANCE) for s in shapes):
            return False, f"spawn ({sx}, {sy}) clearance too small", 0.0, 0.0
        starts.append((ix, iy))

    seen = [[False] * ny for _ in range(nx)]
    queue = deque()
    for ix, iy in starts:
        seen[ix][iy] = True
        queue.append((ix, iy))
    while queue:
        ix, iy = queue.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ax, ay = ix + dx, iy + dy
            if 0 <= ax < nx and 0 <= ay < ny and not seen[ax][ay] and not grid[ax][ay]:
                seen[ax][ay] = True
                queue.append((ax, ay))

    free = sum(1 for ix in range(nx) for iy in range(ny) if not grid[ix][iy])
    reached = sum(1 for ix in range(nx) for iy in range(ny)
                  if not grid[ix][iy] and seen[ix][iy])
    area = free * GRID_RESOLUTION ** 2
    fraction = reached / free if free else 0.0

    if fraction < 1.0:
        return (False, f"{free - reached} of {free} free cells walled off",
                area, fraction)
    if area < MIN_FREE_AREA:
        return False, f"free area {area:.1f} m2 below {MIN_FREE_AREA}", area, fraction
    return True, "ok", area, fraction


def build(rng, wall_count, obstacle_count, spawns):
    """Draw one candidate layout, or None if the spawn could not be kept clear."""
    walls = random_interior_walls(rng, wall_count, spawns)
    if walls is None:
        return None
    obstacles = random_obstacles(rng, obstacle_count, spawns, walls)
    if obstacles is None:
        return None
    artifacts = random_artifacts(rng, spawns, walls, obstacles)
    if artifacts is None:
        return None
    return exterior_walls() + walls + obstacles + artifacts


def render(shapes, seed, area):
    """Render a whole world file, with a preamble copied from arena.sdf."""
    interior = sum(1 for s in shapes if s.name.startswith("wall_inner_"))
    models = "".join(s.to_sdf() for s in shapes)
    return f"""<?xml version="1.0" ?>
<!--
  Generated by go2_sim_world/scripts/generate_world.py for R.C.3. Do not edit:
  regenerate instead, and do not commit. The hand-written reference world is
  go2_sim_world/worlds/arena.sdf.

  seed            {seed}
  interior walls  {interior}
  free area       {area:.1f} m2, fully reachable from the spawn at 0.35 m robot radius

  Reproduce this exact world by passing seed {seed} to the generator.
  An XML comment may not contain a double hyphen, so the flag is not spelled
  out here.
-->
<sdf version="1.8">
  <world name="generated">
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>45.5048</latitude_deg>
      <longitude_deg>-73.6134</longitude_deg>
      <elevation>50.0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <physics name="1ms" type="bullet-featherstone">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system"
      name="gz::sim::systems::Physics"></plugin>
    <plugin filename="gz-sim-sensors-system"
      name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system"
      name="gz::sim::systems::UserCommands"></plugin>
    <plugin filename="gz-sim-scene-broadcaster-system"
      name="gz::sim::systems::SceneBroadcaster"></plugin>
    <plugin filename="gz-sim-navsat-system"
      name="gz::sim::systems::NavSat"></plugin>
    <plugin filename="gz-sim-contact-system"
      name="gz::sim::systems::Contact"></plugin>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
            <specular>0.8 0.8 0.8 1</specular>
          </material>
        </visual>
      </link>
    </model>

{models}  </world>
</sdf>
"""


def generate(seed=None, wall_count=None, obstacle_count=None, spawns=None):
    """Draw layouts until one is navigable, or give up loudly.

    Returns (sdf_text, seed, report). Raises RuntimeError past MAX_ATTEMPTS
    rather than returning a world whose far corner cannot be reached.
    """
    if seed is None:
        seed = random.randrange(1, 10 ** 9)
    if not spawns:
        spawns = [SPAWN]
    rng = random.Random(seed)

    last_reason = "no attempt made"
    for attempt in range(MAX_ATTEMPTS):
        walls = wall_count if wall_count else rng.randint(3, 5)
        obstacles = obstacle_count if obstacle_count is not None else rng.randint(2, 4)
        shapes = build(rng, walls, obstacles, spawns)
        if shapes is None:
            last_reason = "could not keep the spawn clear"
            continue
        ok, reason, area, fraction = evaluate(shapes, spawns)
        if ok:
            sdf = render(shapes, seed, area)
            try:
                ElementTree.fromstring(sdf)
            except ElementTree.ParseError as error:
                raise RuntimeError(f"generated invalid XML: {error}") from error
            report = {
                "seed": seed,
                "attempts": attempt + 1,
                "interior_walls": walls,
                "obstacles": obstacles,
                "free_area": area,
                "reachable": fraction,
                "spawns": list(spawns),
            }
            return sdf, seed, report
        last_reason = reason

    raise RuntimeError(
        f"no navigable layout after {MAX_ATTEMPTS} attempts; last rejection: "
        f"{last_reason}. Loosen the constraints at the top of this file.")


def main(argv=None):
    """Parse arguments, generate a world, and write it out."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, default=None,
                        help="reproduce a previous world; omit for a new one")
    parser.add_argument("--output", default="/home/ws/worlds_generated/generated.sdf",
                        help="where to write the .sdf")
    parser.add_argument("--interior-walls", type=int, default=None,
                        help="fix the interior wall count; default is 3 to 5")
    parser.add_argument("--obstacles", type=int, default=None,
                        help="fix the free-standing obstacle count; default is 2 to 4")
    parser.add_argument("--spawn", action="append", default=None, metavar="X,Y",
                        help="keep this point clear for a robot; repeatable. "
                             "Defaults to the origin alone. Give one per robot: "
                             "a second robot at a fixed offset lands inside an "
                             "obstacle in about a third of worlds otherwise")
    args = parser.parse_args(argv)

    spawns = [SPAWN]
    if args.spawn:
        spawns = []
        for item in args.spawn:
            try:
                x, y = (float(v) for v in item.split(","))
            except ValueError:
                parser.error(f"--spawn expects X,Y, got {item!r}")
            spawns.append((x, y))

    if args.interior_walls is not None and args.interior_walls < 3:
        parser.error("R.C.3 requires at least three interior walls")

    try:
        sdf, seed, report = generate(args.seed, args.interior_walls,
                                     args.obstacles, spawns)
    except RuntimeError as error:
        print(f"generate_world: {error}", file=sys.stderr)
        return 1

    directory = os.path.dirname(os.path.abspath(args.output))
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(args.output, "w") as handle:
        handle.write(sdf)

    print(f"generate_world: wrote {args.output}")
    print(f"  seed             {report['seed']}   (reproduce with --seed {report['seed']})")
    print(f"  interior walls   {report['interior_walls']}")
    print(f"  obstacles        {report['obstacles']}")
    print(f"  free area        {report['free_area']:.1f} m2")
    print(f"  reachable        {100 * report['reachable']:.1f}%")
    print(f"  attempts         {report['attempts']}")
    print(f"  spawns kept clear {report['spawns']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
