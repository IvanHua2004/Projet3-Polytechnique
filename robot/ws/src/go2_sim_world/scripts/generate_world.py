#!/usr/bin/env python3
"""Generate a random bounded Gazebo world for the Go2 simulation.

R.C.3 asks that the test environment be generatable at random, with at least
three interior walls beyond the four exterior bounds, and that two successive
generations differ visibly.

The geometry follows go2_sim_world/worlds/arena.sdf, so the sensor and Nav2
tuning done against that world carries over: a 12 x 10 m room, 0.3 m walls
standing 1.5 m tall, everything static, and only boxes and cylinders.

Every candidate layout is rasterised and flood filled before it is written. A
world with an unreachable corner costs an afternoon of debugging the planner, so
this fails loudly instead of emitting one.

See "Random test environments" in robot/README.md for why the shapes and the
wall height are what they are.

    generate_world.py --output /home/ws/worlds_generated/generated.sdf
    generate_world.py --seed 7 --output /tmp/seven.sdf
"""

import argparse
from collections import deque
import math
import os
import random
import sys
from xml.etree import ElementTree

# Interior extent, matching arena.sdf.
HALF_WIDTH = 6.0
HALF_HEIGHT = 5.0

WALL_THICKNESS = 0.3
WALL_HEIGHT = 1.5

# Nav2 uses these; the validator has to agree with them or it will bless a world
# the planner then refuses to cross. See go2_nav/config/nav2_params.yaml.
ROBOT_RADIUS = 0.35
GRID_RESOLUTION = 0.05

# A 0.7 m robot inflated by 0.55 m needs a real gap, not a technically open one.
# Used twice: interior walls stop short of the far side by at least this, and no
# two free-standing obstacles come this close to each other. Without the second
# use, two crates can leave a gap the flood fill walks around and Nav2 will not.
MIN_CORRIDOR = 1.2
# Walls closer than this read as one thick wall rather than as separate ones.
MIN_WALL_SEPARATION = 0.8
# Where robots appear. Each one needs room to stand up, so nothing is placed
# within MIN_SPAWN_CLEARANCE of any of them. One robot starts at the origin;
# pass --spawn per extra robot, or a second robot lands inside a wall in about
# a third of generated worlds.
SPAWN = (0.0, 0.0)
MIN_SPAWN_CLEARANCE = 1.5
# arena.sdf has 83.6 m2 free. Much less than this means the room got carved into
# slivers and there is nothing interesting left to explore.
MIN_FREE_AREA = 60.0

MAX_ATTEMPTS = 200

WALL_COLOUR = "0.55 0.58 0.62"
OBSTACLE_COLOURS = (
    "0.85 0.55 0.2",
    "0.3 0.45 0.75",
    "0.7 0.35 0.45",
    "0.4 0.6 0.45",
)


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
                x = rng.uniform(-HALF_WIDTH + 1.0, HALF_WIDTH - 1.0)
                y = (HALF_HEIGHT - length / 2 if side == "north"
                     else -HALF_HEIGHT + length / 2)
                return Box(f"wall_inner_{index + 1}", x, y,
                           WALL_THICKNESS, length, WALL_HEIGHT)
            length = rng.uniform(2.5, 2 * HALF_WIDTH - MIN_CORRIDOR - 0.5)
            y = rng.uniform(-HALF_HEIGHT + 1.0, HALF_HEIGHT - 1.0)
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

        # Zero margin against walls, because a crate against a wall is realistic
        # and worth testing. A corridor width between obstacles, so a pair can
        # never pinch a gap the planner then refuses to cross.
        obstacle = _draw(make, spawns,
                         keep_clear=[(walls, 0.0), (obstacles, MIN_CORRIDOR)])
        if obstacle is None:
            return None
        obstacles.append(obstacle)
    return obstacles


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
        # Report cells, not a percentage: a single walled-off cell rounds to
        # "100.0% reachable", which reads as a passing layout being rejected.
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
    return exterior_walls() + walls + obstacles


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
            # Gazebo's parse error for a malformed world is unhelpful, and an
            # XML comment may not contain a double hyphen, which is easy to
            # reintroduce in the header above. Fail here instead.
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
